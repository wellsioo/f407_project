using System;
using System.Windows;
using System.Windows.Controls;
using System.Linq;

namespace Gongxun.Host
{
    internal sealed partial class Desk
    {
        private TrialBook book;
        private RadarLab radarLab;
        private CameraLab cameraLab;
        private FieldLink fieldLink;
        private bool logFolded, toolsExpanded;
        private Button toolsButton;
        private FrameworkElement radarControls;
        private readonly StackPanel shortcuts=new StackPanel();
        private readonly TextBlock radarState=UI.Text("",13,UI.Gold);

        private string FieldInterlock()
        {
            if (simulator!=null) return "先退出离线演示。";
            if (busy || profile.Busy || race.BusyOnField || fp.BusyOnField || pi.Active ||
                processDrop.Active || stepper.Spinning || stepper.Scanning) return "请先停止当前作业并核实机构静止。";
            return null;
        }

        private void Shortcut(string title,Action go)
        {
            var b=UI.Button(title,go);
            b.HorizontalContentAlignment=HorizontalAlignment.Left;
            b.Margin=new Thickness(0,2,0,2);
            b.MinHeight=36;
            shortcuts.Children.Add(b);
        }

        private void ConfigureFieldDesk()
        {
            book=new TrialBook(profile,()=>clock.ElapsedMilliseconds);
            radarLab=new RadarLab { Interlock=FieldInterlock };
            cameraLab=new CameraLab(FieldInterlock);
            fieldLink=new FieldLink(FieldInterlock);
            radarLab.TrialEvidence+=f=>book.Receive(f,clock.ElapsedMilliseconds);
            race.StageSettingsChanged+=delegate {
                if (Pages[active]==race) book.Choose("底盘",race.Strategy);
            };
            processDrop.TaskCode=()=>race.TaskEditor.Text.Trim();
            processDrop.Selection+=delegate {book.Choose(processDrop.Category,processDrop.Strategy);};
            var nav=Find<StackPanel>("Navigation");
            nav.Children.Add(shortcuts);
            shortcuts.Children.Add(UI.Text("现场联调    /    V3",12,UI.Mint));
            Shortcut("工作台",()=>OpenModule(home));
            Shortcut("设备连接与视频",()=>OpenLab(fieldLink));
            Shortcut("①  雷达标定与复扫",()=>OpenLab(radarLab));
            Shortcut("②  带柱巡航与地图",()=>OpenTrial(0));
            Shortcut("③  底盘定距与标定",()=>OpenModule(chassis));
            Shortcut("④  视觉放置与回取",()=>OpenTransfer(0));
            Shortcut("⑤  原料抓取",()=>OpenTransfer(2));
            Shortcut("相机标定与对准",()=>OpenLab(cameraLab));
            Shortcut("参数与示教",()=>OpenModule(calibration));
            Shortcut("机械臂调试",()=>OpenModule(arm));
            Shortcut("舵机测试",()=>OpenModule(servo));
            toolsButton=UI.Button("展开全部工具",()=>{toolsExpanded=!toolsExpanded;CollapseTools();});
            toolsButton.Margin=new Thickness(0,10,0,4);
            shortcuts.Children.Add(toolsButton);
            Find<Button>("FoldLog").Click+=delegate {logFolded=!logFolded; FitPanel();ArrangeLog();};
        }

        private void CollapseTools()
        {
            foreach(UIElement e in Find<StackPanel>("Navigation").Children)
                if (e!=shortcuts) e.Visibility=toolsExpanded?Visibility.Visible:Visibility.Collapsed;
            toolsButton.Content=toolsExpanded?"收起全部工具":"展开全部工具";
        }

        private void ArrangeLog()
        {
            var logs=Find<RowDefinition>("LogRow");
            logs.MinHeight=logFolded ? 0 : 198;
            logs.Height=logFolded ? new GridLength(0) : new GridLength(1,GridUnitType.Star);
            Find<Button>("FoldLog").Content=logFolded?"展开日志":"收起日志";
            Find<Border>("LogPanel").Visibility=Find<GridSplitter>("LogDivider").Visibility=
                logFolded?Visibility.Collapsed:Visibility.Visible;
            row.Height=logFolded ? new GridLength(1,GridUnitType.Star) :
                new GridLength(Math.Min(row.MaxHeight,Pages[active].Height));
        }

        private void OpenTransfer(int mode)
        {
            if (processDrop.Active) {Notify("请先停止当前抓放，再切换工序。",true);return;}
            processDrop.SelectMethod(mode);
            OpenModule(processDrop);
        }

        private void SetWorkspace(Module page)
        {
            var top=Find<StackPanel>("FieldTop");
            var bottom=Find<StackPanel>("FieldBottom");
            top.Children.Clear();
            bottom.Children.Clear();
            fieldLink.DetachPreview();
            Find<StackPanel>("PageHost").Visibility=Visibility.Visible;
            logFolded=page==home || page==race || page==processDrop || page==calibration || page==chassis;
            if (page==race || page==chassis || page==processDrop) {
                if (page==processDrop) book.Choose(processDrop.Category,processDrop.Strategy);
                else book.Choose("底盘",page==race ? race.Strategy : "定距");
                top.Children.Add(book);
                if (page==processDrop) fieldLink.AttachPreview(bottom);
            }
        }

        private void RadarMove(bool extend)
        {
            string block=FieldInterlock();
            if (block!=null) {radarState.Text=block;return;}
            radarState.Text=race.RadarHold(extend) ? "已请求"+(extend?"伸出":"收回")+"，请目视核实。":
                "未发出。请先连接实车、下发示教范围并核对 PB4。";
        }

        private void OpenLab(StackPanel lab)
        {
            if (radarLab.Pending || cameraLab.Pending || processDrop.Active || race.BusyOnField || fp.BusyOnField) {
                Notify("请先停止实车作业。",true);return;
            }
            OpenModule(home);
            Find<StackPanel>("PageHost").Visibility=Visibility.Collapsed;
            var top=Find<StackPanel>("FieldTop");
            var title=UI.Text(lab==fieldLink?"树莓派连接与视频":lab==cameraLab?"相机标定与对准":"雷达标定与复扫",20,UI.Mint);
            title.Margin=new Thickness(0,14,0,12);
            top.Children.Add(title);
            if (lab==radarLab) {
                book.Choose("雷达","实测外参");
                top.Children.Add(book);
                if (radarControls==null) radarControls=UI.Row(UI.Button("伸出并保持",()=>RadarMove(true)),UI.Button("收回并保持",()=>RadarMove(false)),
                    UI.Button("雷达参数",()=>{OpenModule(calibration); if(Pages[active]==calibration) calibration.SelectRadar();}),radarState);
                radarControls.Margin=new Thickness(0,6,0,10);
                top.Children.Add(radarControls);
            }
            top.Children.Add(lab);
            if (lab==fieldLink) fieldLink.AttachPreview(Find<StackPanel>("FieldBottom"));
        }
    }
}
