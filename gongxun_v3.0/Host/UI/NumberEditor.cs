using System;
using System.Globalization;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace Gongxun.Host
{
    // 所有微调只改文本框，沿用手输校验。单击或上下键调一格，Shift 调十格。
    internal static class NumberEditor
    {
        public static StackPanel For(TextBox box, decimal min, decimal max, decimal step, params int[] choices)
        {
            Action<int> adjust = direction => {
                decimal value;
                if (!decimal.TryParse(box.Text, NumberStyles.AllowLeadingSign | NumberStyles.AllowDecimalPoint,
                                     CultureInfo.InvariantCulture, out value)) return;
                if (choices.Length > 0) {
                    int selected = direction > 0 ? Array.FindIndex(choices, v => v > value) :
                                                   Array.FindLastIndex(choices, v => v < value);
                    if (selected < 0) return;
                    value = choices[selected];
                } else {
                    if (value < min || value > max) return;
                    int count = (Keyboard.Modifiers & ModifierKeys.Shift) != 0 ? 10 : 1;
                    value = Math.Max(min, Math.Min(max, value + direction * count * step));
                }
                box.Text = value.ToString("0.###", CultureInfo.InvariantCulture);
                box.SelectAll();
            };
            string hint = choices.Length > 0 ? "可按顺序选择 " + string.Join(" / ", choices) :
                "每格 " + step.ToString("0.###", CultureInfo.InvariantCulture) + "，按住 Shift 调十格";
            box.PreviewKeyDown += delegate(object sender, KeyEventArgs e) {
                if (e.Key != Key.Up && e.Key != Key.Down) return;
                e.Handled = true;
                adjust(e.Key == Key.Up ? 1 : -1);
            };
            box.GotKeyboardFocus += delegate { box.SelectAll(); };
            var decrease = UI.Button("−", () => adjust(-1));
            var increase = UI.Button("+", () => adjust(1));
            foreach (var b in new[] { decrease, increase }) {
                b.Width = 25;
                b.Padding = new Thickness(0);
                b.Margin = new Thickness(0,0,3,0);
                b.ToolTip = hint + "。只改输入值，不发送指令。";
                b.IsTabStop = false;
            }
            box.Margin = new Thickness(0,0,3,0);
            var row = UI.Row(decrease,box,increase);
            row.Margin = new Thickness(0,0,6,0);
            return row;
        }

        public static StackPanel Field(RaceField field, TextBox editor)
        {
            int[] choices = new int[0];
            if (field.Unit == "±1") choices = new[] { -1, 1 };
            if (field.Key.EndsWith("].ppr", StringComparison.Ordinal)) choices = new[] { 3200, 6400 };
            if (field.Key == "screen_port") choices = new[] { 0, 2, 4 };
            if (field.Unit == "bps") choices = Array.FindAll(new[] {4800,9600,19200,38400,57600,115200,230400,460800},
                n => n >= field.Min && n <= field.Max);
            decimal factor = RaceProfile.Factor(field);
            decimal step = field.Unit.Contains("25 的倍数") ? 25m : field.Unit == "µm" ? 0.1m :
                field.Key == "ratio_milli" ? 0.01m : 1m / factor;
            return For(editor,field.Min / factor,field.Max / factor,step,choices);
        }
    }
}
