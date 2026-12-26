using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using Microsoft.Win32;

namespace Gongxun.Host
{
    internal sealed class Entry
    {
        public string Text { get; private set; }
        public string Kind { get; private set; }
        public string Tag { get { return source=="演示" ? "SIM "+Kind : Kind; } }
        public Brush Accent { get; private set; }
        public Brush Ink { get; private set; }
        public string Time { get { return When.ToString("HH:mm:ss.fff"); } }
        private readonly DateTime When;
        private readonly string source;
        public Entry(DateTime when,string origin,string kind,string text)
        {
            When=when; source=origin; Kind=kind; Text=text;
            bool error=kind=="ERR"||text.StartsWith("ERR ");
            Accent=error?UI.Red:kind=="RX"?UI.Mint:kind=="TX"?UI.Accent:UI.Gold;
            Ink=error?UI.Red:kind=="TX"?UI.Accent:kind=="SYS"?UI.Gold:UI.Light;
        }
        public override string ToString()
        {
            return When.ToString("yyyy-MM-dd HH:mm:ss.fff")+"\t"+source+"\t"+Kind+"\t"+Text;
        }
    }

    internal sealed class Terminal
    {
        private const int Limit=10000;
        private readonly Desk desk;
        private readonly List<Entry> records=new List<Entry>();
        private readonly ObservableCollection<Entry> showing=new ObservableCollection<Entry>();
        private readonly List<string> history=new List<string>();
        private int pos;
        private long rx,tx;
        private readonly ListBox log;
        private readonly TextBox filter,input;
        private readonly CheckBox hide,follow;
        private readonly Button pause;
        private bool paused,dirty;
        private string draft="";
        public Terminal(Desk owner)
        {
            desk=owner;
            log=desk.Find<ListBox>("Log");
            filter=desk.Find<TextBox>("Filter");
            input=desk.Find<TextBox>("Command");
            hide=desk.Find<CheckBox>("HideAlive");
            follow=desk.Find<CheckBox>("Follow");
            pause=desk.Find<Button>("Pause");
            log.ItemsSource=showing;
            filter.TextChanged+=delegate {
                desk.Find<TextBlock>("FilterHint").Visibility=filter.Text.Length==0?Visibility.Visible:Visibility.Hidden;
                Rebuild();
            };
            hide.Click+=delegate {Rebuild();};
            follow.Click+=delegate {dirty=true;};
            log.PreviewMouseWheel+=delegate(object sender,MouseWheelEventArgs e) {if (e.Delta>0) follow.IsChecked=false;};
            pause.Click+=delegate {
                paused=!paused;
                pause.Content=paused?"恢复显示":"暂停显示";
                pause.Foreground=paused?UI.Gold:UI.Light;
                if(!paused) Rebuild();
                else dirty=true;
            };
            desk.Find<Button>("Clear").Click+=delegate {
                records.Clear(); showing.Clear(); rx=tx=0; dirty=true;
            };
            desk.Find<Button>("Export").Click+=delegate {Export();};
            log.PreviewKeyDown+=delegate(object s,KeyEventArgs e) {
                if(e.Key!=Key.C || Keyboard.Modifiers!=ModifierKeys.Control || log.SelectedItems.Count==0) return;
                e.Handled=true;
                try {
                    var entries=log.SelectedItems.Cast<Entry>().OrderBy(v=>showing.IndexOf(v));
                    Clipboard.SetText(String.Join(Environment.NewLine,entries.Select(v=>v.ToString())));
                    desk.Notify("已复制选中行");
                } catch(Exception ex) {desk.Notify("复制失败  "+ex.Message,true);}
            };
            input.TextChanged+=delegate {
                desk.Find<TextBlock>("CommandHint").Visibility=input.Text.Length==0?Visibility.Visible:Visibility.Hidden;
            };
            input.PreviewKeyDown+=delegate(object s,KeyEventArgs e) {
                if(e.Key==Key.Enter) {e.Handled=true; Submit();return;}
                if(e.Key!=Key.Up && e.Key!=Key.Down) return;
                e.Handled=true;
                if(pos==history.Count) draft=input.Text;
                pos=Math.Min(history.Count,Math.Max(0,pos+(e.Key==Key.Up?-1:1)));
                input.Text=pos==history.Count?draft:history[pos];
                input.CaretIndex=input.Text.Length;
            };
            desk.Find<Button>("Send").Click+=delegate {Submit();};
            dirty=true;
        }

        private void Submit()
        {
            var line=input.Text;
            if (!desk.Send(line)) return;
            if(history.Count==0 || history[history.Count-1]!=line) history.Add(line);
            if(history.Count>100) history.RemoveAt(0);
            pos=history.Count; draft="";
            input.Clear(); input.Focus();
        }

        private bool Matches(Entry e)
        {
            if(hide.IsChecked==true && e.Kind=="RX" && e.Text.StartsWith("ALIVE ")) return false;
            return String.IsNullOrWhiteSpace(filter.Text) ||
                (e.Kind+" "+e.Text).IndexOf(filter.Text,StringComparison.OrdinalIgnoreCase)>=0;
        }

        public void Add(DateTime when,string source,string kind,string text)
        {
            var entry=new Entry(when,source,kind,text);
            if(kind=="RX") rx++;
            if(kind=="TX") tx++;
            if(records.Count>=Limit)
            {
                records.RemoveRange(0,500);
                Rebuild();
            }
            records.Add(entry);
            if(!paused && Matches(entry)) showing.Add(entry);
            dirty=true;
        }

        private void Rebuild()
        {
            if(paused) return;
            showing.Clear();
            foreach(var entry in records) if(Matches(entry)) showing.Add(entry);
            dirty=true;
        }

        public void Update(bool force=false)
        {
            if(!dirty && !force) return;
            dirty=false;
            desk.Find<TextBlock>("Counts").Text=String.Format("{0}RX {1}    TX {2}    |    {3} / {4} 行",
                paused?"显示已暂停    ":"",rx,tx,showing.Count,records.Count);
            desk.Find<StackPanel>("EmptyLog").Visibility=showing.Count==0?Visibility.Visible:Visibility.Collapsed;
            if(showing.Count==0)
            {
                desk.Find<TextBlock>("EmptyTitle").Text=paused?"已暂停显示":records.Count>0?"没有匹配的消息":"等待串口数据";
                desk.Find<TextBlock>("EmptyHint").Text=paused?"恢复显示后可查看期间的记录":records.Count>0?
                    "可清空筛选条件或显示心跳":desk.Connected?"发送 ping 测试主控，也可以等待开机消息":
                    "接入无线 DAP 后选择串口，或使用左下角的离线演示";
            }
            else if(follow.IsChecked==true && !paused) log.ScrollIntoView(showing[showing.Count-1]);
        }

        public void Save(string path)
        {
            using(var writer=new StreamWriter(path,false,new UTF8Encoding(true)))
            {
                writer.WriteLine("时间\t来源\t方向\t内容");
                foreach(var e in records) writer.WriteLine(e);
            }
        }

        private void Export()
        {
            var dialog=new SaveFileDialog { Filter="UTF-8 日志 (*.txt)|*.txt",
                FileName="Gongxun-"+DateTime.Now.ToString("yyyyMMdd-HHmmss")+".txt" };
            if(dialog.ShowDialog(desk.Window)!=true) return;
            try {Save(dialog.FileName);desk.Notify("已保存当前缓存的 "+records.Count+" 行，包含筛选隐藏的消息");}
            catch(Exception ex) {desk.Notify("保存失败  "+ex.Message,true);}
        }
    }
}
