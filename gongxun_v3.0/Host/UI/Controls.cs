using System;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Controls.Primitives;

namespace Gongxun.Host
{
    internal static class UI
    {
        internal static SolidColorBrush Color(string color)
        {
            var b = (SolidColorBrush)new BrushConverter().ConvertFromString(color);
            b.Freeze();
            return b;
        }
        public static readonly Brush Mint = Color("#53E0C0"), Muted = Color("#93A5BA"),
            Light = Color("#E4EEF8"), Accent = Color("#82B9FF"), Gold = Color("#F5BC70"),
            Red = Color("#FF8B8B"), Border = Color("#2A3646"), Panel = Color("#161F2C"),
            Current = Color("#183A3B"), Subtle = Color("#1D2939");
        public static readonly FontFamily Mono = new FontFamily("Consolas,Microsoft YaHei UI");

        public static TextBlock Text(string text, double size=13, Brush color=null)
        {
            return new TextBlock {Text=text, FontSize=size, Foreground=color ?? Light,
                                  VerticalAlignment=VerticalAlignment.Center};
        }

        public static StackPanel Row(params UIElement[] controls)
        {
            var row = new StackPanel {Orientation=Orientation.Horizontal, VerticalAlignment=VerticalAlignment.Center};
            foreach (var elem in controls) row.Children.Add(elem);
            return row;
        }

        // Preserve the original tooltip when the guard is lifted.
        private static readonly DependencyProperty OriginalTip = DependencyProperty.RegisterAttached(
            "OriginalTip",typeof(object),typeof(UI));
        internal static void DisabledReason(Button button,string reason)
        {
            if (button==null) return;
            object previous=button.ReadLocalValue(OriginalTip);
            if (!button.IsEnabled && !String.IsNullOrEmpty(reason)) {
                if (previous==DependencyProperty.UnsetValue) button.SetValue(OriginalTip,button.ReadLocalValue(FrameworkElement.ToolTipProperty)==DependencyProperty.UnsetValue ? null : button.ToolTip);
                button.ToolTip=reason;
            } else if (previous!=DependencyProperty.UnsetValue) {
                if (previous==null) button.ClearValue(FrameworkElement.ToolTipProperty);
                else button.ToolTip=previous;
                button.ClearValue(OriginalTip);
            }
        }

        public static Button Button(string text, Action action, bool primary=false)
        {
            var b = new Button { Content=text, Margin=new Thickness(0,0,8,0), MinHeight=32 };
            if (primary) b.SetResourceReference(FrameworkElement.StyleProperty, "Primary");
            b.Click += delegate { action(); };
            return b;
        }

        public static ComboBox Select(double width, params string[] values)
        {
            return new ComboBox { ItemsSource=values, SelectedIndex=0, Width=width,
                                  Margin=new Thickness(0,0,9,0) };
        }

        public static TextBox Entry(string value, double width)
        {
            return new TextBox { Text=value, Width=width, FontFamily=Mono, FontSize=15,
                                 Margin=new Thickness(0,0,9,0) };
        }

        public static TextBlock Label(string text)
        {
            var label=Text(text,13,Muted);
            label.Margin=new Thickness(0,0,10,0);
            return label;
        }

        public static Border Box(UIElement content)
        {
            return new Border { Background=Panel, BorderBrush=Border, BorderThickness=new Thickness(1),
                CornerRadius=new CornerRadius(9), Child=content, Padding=new Thickness(16,10,16,10) };
        }
    }

    internal sealed class Metrics
    {
        public readonly UniformGrid Grid;
        private readonly TextBlock[] cells;
        public Metrics(params string[] labels)
        {
            cells=new TextBlock[labels.Length];
            Grid=new UniformGrid {Rows=1, Columns=labels.Length,Margin=new Thickness(0,0,0,10)};
            for (int i=0;i<labels.Length;i++)
            {
                var stack = new StackPanel();
                stack.Children.Add(UI.Text(labels[i],12,UI.Muted));
                cells[i]=UI.Text("—",23,i==0?UI.Mint:UI.Light);
                cells[i].FontFamily=UI.Mono;
                cells[i].FontWeight=FontWeights.SemiBold;
                cells[i].Margin=new Thickness(0,6,0,0);
                stack.Children.Add(cells[i]);
                var box=UI.Box(stack);
                box.Margin=new Thickness(i==0?0:5,0,i==labels.Length-1?0:5,0);
                Grid.Children.Add(box);
            }
        }
        public string this[int index]
        {
            get { return cells[index].Text; }
            set { cells[index].Text=value; cells[index].ToolTip=value; }
        }
        public void Reset() { for(int i=0;i<cells.Length;i++) this[i]="—"; }
    }

    // Each page owns its controls, local snapshot and optional read-only timer.
    // Only Desk has a link; changing a page never opens a serial port.
    internal abstract class Module
    {
        public readonly StackPanel View=new StackPanel();
        public readonly string Title, Icon;
        public virtual string Group { get { return "设备联调"; } }
        public readonly int Height;
        protected readonly TextBlock Note=UI.Text("",12,UI.Muted);
        protected readonly Func<string,bool> Send;
        protected readonly WrapPanel Actions = new WrapPanel();
        protected Metrics Values;
        protected CheckBox Poll;
        private readonly string initial;
        private string query;
        private int interval;
        private long due, lastSample=-1;
        private readonly TextBlock age = UI.Text("",12,UI.Muted);

        protected Module(Func<string,bool> send,string title,string icon,int height,string note)
        {
            Send=send; Title=title; Icon=icon; Height=height; initial=note;
            var bar=new DockPanel { Margin=new Thickness(0,16,0,13) };
            var name=UI.Text(title,20);
            name.FontWeight=FontWeights.Bold;
            DockPanel.SetDock(name,Dock.Left);
            bar.Children.Add(name);
            age.Margin=new Thickness(14,0,4,0);
            bar.Children.Add(age);
            View.Children.Add(bar);
            Actions.Margin=new Thickness(0,0,0,10);
            View.Children.Add(Actions);
        }

        protected void Add(params UIElement[] elements)
        {
            foreach(var v in elements) Actions.Children.Add(v);
        }

        protected void Cards(params string[] labels)
        {
            Values=new Metrics(labels);
            View.Children.Add(Values.Grid);
        }

        protected void Footer()
        {
            Note.Text=initial;
            Note.TextWrapping=TextWrapping.Wrap;
            View.Children.Add(Note);
        }

        internal void AddShortcut(string label, Action action)
        {
            Actions.Children.Add(UI.Button(label,action));
        }

        protected Button Cmd(string name,string cmd)
        {
            var b=UI.Button(name,()=>Send(cmd));
            b.ToolTip=cmd;
            return b;
        }

        protected void Polling(string command,int period)
        {
            query=command;
            interval=period;
            Poll=new CheckBox {Content="自动读取  "+period+" ms",Margin=new Thickness(6,0,0,0)};
            Add(Poll);
        }

        protected void Sample(long now)
        {
            lastSample=now;
            age.Foreground=UI.Muted;
            age.Text="刚刚更新";
        }

        public virtual void Reset()
        {
            lastSample=-1;
            age.Text="";
            if (Values!=null) Values.Reset();
            if (Poll!=null) Poll.IsChecked=false;
            Note.Text=initial;
            Note.ToolTip=null;
            due=0;
        }

        public virtual void Tick(long now)
        {
            if (lastSample>=0)
            {
                var seconds=(now-lastSample)/1000;
                age.Text=seconds<1?"刚刚更新":seconds+" 秒前的回包";
                age.Foreground=seconds>5?UI.Gold:UI.Muted;
            }
            if (Poll!=null && Poll.IsChecked==true && now>=due)
            {
                due=now+interval;
                if (!Send(query)) Poll.IsChecked=false;
            }
        }
        public abstract void Receive(Frame f,long now);
    }
}
