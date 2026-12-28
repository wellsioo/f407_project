using System;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;

namespace Gongxun.Host
{
    // 显示偏好与控制许可独立。引导只读取当前页面和回包，不发送指令。
    internal sealed partial class Desk
    {
        private CheckBox guided;
        private StackPanel currentLab;
        private long guideDue, problemUntil;
        private string lastProblem;
        private string preferencePath;

        private void ConfigureGuidance()
        {
            guided=Find<CheckBox>("Guided");
            guided.Checked+=delegate { ChangePreference(); };
            guided.Unchecked+=delegate { ChangePreference(); };
        }

        private void LoadPreference()
        {
            string path=Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                "Gongxun","v3","guidance.txt");
            try { guided.IsChecked=!File.Exists(path) || File.ReadAllText(path).Trim()!="compact"; }
            catch (IOException) { Notify("引导偏好读取失败，本次使用默认设置。"); }
            catch (UnauthorizedAccessException) { Notify("无法读取引导偏好。"); }
            preferencePath=path;
        }

        private void ChangePreference()
        {
            RefreshGuide();
            if (preferencePath==null) return;
            try {
                Directory.CreateDirectory(Path.GetDirectoryName(preferencePath));
                File.WriteAllText(preferencePath,guided.IsChecked==true ? "guided" : "compact");
            } catch (IOException) { Notify("无法保存显示偏好，本次切换仍有效。"); }
              catch (UnauthorizedAccessException) { Notify("没有保存显示偏好的权限。"); }
        }

        private void OpenFieldTask(string name)
        {
            switch (name) {
                case "radar": OpenLab(radarLab); break;
                case "camera": OpenLab(cameraLab); break;
                case "link": OpenLab(fieldLink); break;
                case "ports": ShowPage(1); break;
                case "pick": OpenTransfer(2); break;
                case "drop": OpenTransfer(0); break;
                case "tools": toolsExpanded=true; CollapseTools(); buttons[0].BringIntoView(); break;
                case "empty":
                case "survey":
                    OpenModule(race);
                    if (Pages[active]==race) race.ChooseJob(name=="survey"?RacePage.Job.Survey:RacePage.Job.Empty);
                    break;
            }
            RefreshGuide();
        }

        private string NextAction(Module page)
        {
            if (busy) return "正在连接串口，等待主控回应。";
            if (currentLab==fieldLink) return "核对地址与设备。已有现场服务可仅建隧道，读取状态后再查看视频。";
            if (currentLab==radarLab) return radarLab.GuideText;
            if (currentLab==cameraLab) return cameraLab.GuideText;
            if (page==home) return simulator!=null ? "演示只使用模拟数据。退出演示后才能连接实车。" :
                Connected ? "按任务进入相应页面。先核对参数和设备状态，再准备实车。" :
                "选择无线 DAP 串口并连接，或点左下角离线演示。仅切换页面不会发车。";
            if (page==calibration) return profile.Busy ? "正在传输，请等待主控确认。取消后读回核对。" :
                profile.WiringMismatch ? "档案接线与实车不同，请核实插座。" :
                profile.Synced ? "当前整表与主控 RAM 一致。断电前请另查主控存档。" :
                profile.BenchSynced ? "示教范围已同步，比赛前须应用完整实测整表。" :
                "先载入电脑档案或从主控读回。只做标定可临时应用示教参数，保存到电脑不会写主控。";
            if (page==race) return race.GuideText;
            if (page==processDrop) return processDrop.GuideText;
            if (page==chassis && simulator!=null) return "模拟数据仅供熟悉界面。实测标定需退出演示并连接实车。";
            if (page==chassis) return chassis.GuideText;
            if (!Connected && !Find<StackPanel>("PageHost").IsEnabled) return "当前页面需要连接串口。可先用离线演示熟悉操作。";
            if (page==arm) return "选择轴并读取状态，核实参考位置和行程。将光标移到灰色按钮可查看限制。";
            if (page==servo) return "先核实插座与安全脉宽。加减只编辑数值，单路测试才输出 PWM。";
            if (page==stepper) return "先做只读巡检。单轮测试前架空四轮并确认，再按住方向键。";
            if (page==fp) return "先只读监听，核对收发计数和回报时效。FP 与 Q/R 分开使用。";
            if (page==pi) return "使用 Q/R 现场服务，先检查心跳，再分别检查雷达和视觉。";
            if (page==scoreboard) return "先本地预览，连接实车并同步屏幕参数后再写屏读回。";
            if (page==survey) return "先在对应调试页将机构停稳，再选采点类型和标签。";
            return "";
        }

        private void RefreshGuide()
        {
            long now=clock.ElapsedMilliseconds;
            guideDue=now+200;
            var page=Pages[active];
            bool error=now<problemUntil && !String.IsNullOrEmpty(lastProblem);
            string message=error ? lastProblem : guided.IsChecked==true ? NextAction(page) : "";
            var text=Find<TextBlock>("GuideText");
            var label=Find<TextBlock>("GuideLabel");
            Find<Border>("GuideBar").Visibility=String.IsNullOrWhiteSpace(message)?Visibility.Collapsed:Visibility.Visible;
            label.Text=error?"最近异常":"下一步";
            text.Text=message;
            text.Foreground=label.Foreground=error?UI.Red:UI.Mint;
            Find<Button>("FoldLog").Foreground=error?UI.Red:UI.Light;
            string selected=currentLab==fieldLink?"设备连接与视频":currentLab==cameraLab?"相机标定与对准":
                currentLab==radarLab?"雷达标定与复扫":page==home?"工作台":page==race?race.NavigationTitle:
                page==processDrop?(processDrop.Category=="抓取"?"原料抓取":"视觉放置与回取"):
                page==chassis?"底盘定距与标定":page.Title;
            foreach (var item in shortcuts.Children.OfType<Button>()) {
                bool on=(string)item.Content==selected;
                item.Background=on?UI.Current:Brushes.Transparent;
                item.Foreground=on?UI.Mint:UI.Light;
                item.BorderBrush=on?UI.Mint:Brushes.Transparent;
            }
        }
    }
}
