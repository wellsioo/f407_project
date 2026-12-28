using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;
using System.Windows.Media;
using System.Xml;

namespace Gongxun.Host
{
    // Recording and exporting observations never requests device actions.
    internal sealed class TrialBook : StackPanel
    {
        private readonly RaceProfile profile;
        private readonly Func<long> clock;
        private readonly TrialStore store;
        private readonly Dictionary<string,string> conditions = new Dictionary<string,string>();
        private readonly TextBox condition=UI.Entry("",190), strategy=UI.Entry("",170), firmwareBuild=UI.Entry("",105);
        private readonly TextBox errorMm=UI.Entry("",80), notes=UI.Entry("",220);
        private readonly TextBox[] measurement={UI.Entry("",70),UI.Entry("",70),UI.Entry("",70)};
        private readonly TextBlock[] labels={UI.Label(""),UI.Label(""),UI.Label("")};
        private readonly TextBlock heading=UI.Text("现场对比",15,UI.Mint),
            status=UI.Text("",12,UI.Muted), feedback=UI.Text("",12,UI.Accent),
            historyDetail=UI.Text("",12,UI.Muted), outcomeHint=UI.Text("",12,UI.Muted);
        private readonly ComboBox verdict=UI.Select(116,"待核实","实物成功","失败或中止");
        private readonly ComboBox history=new ComboBox { Width=290, Margin=new Thickness(0,0,9,0) };
        private readonly Button toggle, begin, save, cancel, export, reuseTape;
        private readonly DataGrid comparison;
        private readonly WrapPanel setup, entry, historyTools;
        private List<TrialRecord> rows;
        private TrialRecord[] shown = new TrialRecord[0];
        private TrialCapture active;
        private Frame distanceCompletion;
        private string savedDistanceTape;
        private string distancePageStrategy;
        private string pageStrategy="雷达复扫";
        private string section="雷达", nextStrategy="雷达复扫", firmware;
        private uint lastDropId, lastRaceTicket;
        private bool painting, expanded, distanceCapturePending;

        internal TrialBook(RaceProfile profile, Func<long> clock=null) : this(profile, clock, TrialStore.Local()) { }

        internal TrialBook(RaceProfile profile, Func<long> clock, TrialStore store)
        {
            this.profile=profile;
            var fallback=Stopwatch.StartNew();
            this.clock=clock ?? (()=>fallback.ElapsedMilliseconds);
            this.store=store;
            Margin=new Thickness(0,6,0,0);
            var box=new StackPanel();
            toggle=UI.Button("展开记录",Toggle);
            toggle.Margin=new Thickness(0);
            toggle.MinHeight=25;
            toggle.Padding=new Thickness(10,2,10,2);
            var title=new DockPanel();
            DockPanel.SetDock(toggle,Dock.Right);
            title.Children.Add(toggle);
            heading.TextTrimming=TextTrimming.CharacterEllipsis;
            title.Children.Add(heading);
            box.Children.Add(title);
            condition.MaxLength=strategy.MaxLength=80;
            firmwareBuild.MaxLength=48;
            notes.MaxLength=400;
            foreach (TextBlock note in new[]{ status,feedback,historyDetail,outcomeHint }) note.TextWrapping=TextWrapping.Wrap;

            condition.ToolTip="同一停车点、场地、布置和批次用相同组名。试验条件变化后换组。";
            strategy.ToolTip="填写本趟策略。版本和主控参数不同的试验分行展示。";
            firmwareBuild.ToolTip="填烧录固件所对应的 Git 提交，同一现场不用重复填写。";
            begin=UI.Button("开始对比实验",Begin,true);
            cancel=UI.Button("放弃本趟",Abandon);
            save=UI.Button("保存这一趟",Save,true);
            reuseTape=UI.Button("复用定距卷尺行程",ReuseDistanceTape);
            export=UI.Button("导出全部 CSV",ExportCsv);
            setup=Wrap(UI.Label("同条件组"),condition,UI.Label("方案"),strategy,UI.Label("固件提交"),firmwareBuild,begin);
            entry=Wrap(UI.Label("结果"),verdict,UI.Label("实测误差 mm"),errorMm,
                Pair(0),reuseTape,Pair(1),Pair(2),UI.Label("备注或失败原因"),notes,save,cancel);
            historyTools=Wrap(UI.Label("本类记录"),history,export,UI.Button("重新读取",Reload));
            historyTools.ToolTip="每次试验的原始回包随档保存，导出 CSV 可查看全文。";
            comparison=new DataGrid { AutoGenerateColumns=false, IsReadOnly=true, CanUserAddRows=false, CanUserDeleteRows=false,
                HeadersVisibility=DataGridHeadersVisibility.Column, MaxHeight=185, Background=UI.Panel, Foreground=UI.Light,
                RowBackground=UI.Panel, AlternatingRowBackground=UI.Subtle, GridLinesVisibility=DataGridGridLinesVisibility.None,
                BorderBrush=UI.Border, BorderThickness=new Thickness(1), HorizontalGridLinesBrush=UI.Border };
            comparison.ColumnHeaderStyle=new Style(typeof(System.Windows.Controls.Primitives.DataGridColumnHeader)) {
                Setters = {new Setter(Control.ForegroundProperty,UI.Light),new Setter(Control.BackgroundProperty,UI.Subtle),
                    new Setter(Control.PaddingProperty,new Thickness(6,4,6,4))}
            };
            Column("条件组", "Condition", 124);
            Column("方案 / 执行", "Strategy", 150);
            Column("样本", "Samples", 120);
            Column("实物成功率", "Rate", 120);
            Column("|误差| 中位 / 最坏 mm", "Error", 160);
            Column("实测指标中位数（样本数）", "Metrics", 186);
            Column("执行设定", "Setup", 235);
            Column("固件 / 主控哈希 / 上位机", "Builds", 230);
            ScrollViewer.SetHorizontalScrollBarVisibility(comparison,ScrollBarVisibility.Auto);
            comparison.ToolTip="成功率分母仅含人工确认的成功或失败。误差统计只含有现场数值的样本。";
            history.SelectionChanged+=delegate { PaintHistory(); };
            box.Children.Add(setup);
            box.Children.Add(status);
            box.Children.Add(feedback);
            box.Children.Add(entry);
            box.Children.Add(outcomeHint);
            box.Children.Add(historyTools);
            box.Children.Add(historyDetail);
            box.Children.Add(comparison);
            var frame=UI.Box(box);
            frame.Padding=new Thickness(12,4,12,4);
            Children.Add(frame);
            rows=new List<TrialRecord>();
            Reload();
            Choose(section,nextStrategy);
            Paint();
        }

        internal string LastSaved
        {
            get {
                var last=rows.OrderByDescending(r=>r.Started).FirstOrDefault();
                return last==null ? "" : "最近保存    "+last.Started.ToLocalTime().ToString("MM-dd HH:mm")+
                    "    "+last.Section+" · "+last.Strategy+"    "+TrialStore.OutcomeText(last.Outcome);
            }
        }

        private void Toggle()
        {
            expanded=!expanded;
            Paint();
        }

        private static WrapPanel Wrap(params UIElement[] controls)
        {
            var panel=new WrapPanel {Margin=new Thickness(0,5,0,3)};
            foreach (UIElement control in controls) panel.Children.Add(control);
            return panel;
        }

        private UIElement Pair(int i) { return UI.Row(labels[i],measurement[i]); }

        private void Column(string name,string property,int width)
        {
            comparison.Columns.Add(new DataGridTextColumn {
                Header=name, Binding=new Binding(property), Width=new DataGridLength(width)
            });
        }

        internal void Choose(string newSection,string newStrategy)
        {
            if (!TrialRecord.KnownSection(newSection)) throw new ArgumentException("未知的现场记录类别", "newSection");
            if (active==null) conditions[section]=condition.Text;
            section=newSection;
            pageStrategy=nextStrategy=newStrategy ?? "";
            if (active==null) ApplyNext();
            Paint();
        }

        private void ApplyNext()
        {
            string remembered;
            conditions.TryGetValue(section,out remembered);
            condition.Text=remembered ?? "";
            strategy.Text=nextStrategy;
            string[] names=TrialRecord.MeasureLabels(section);
            for (int i=0;i<names.Length;++i) labels[i].Text=names[i];
            PaintComparison();
        }

        private void Begin()
        {
            if (active!=null) return;
            if (String.IsNullOrWhiteSpace(condition.Text) || String.IsNullOrWhiteSpace(strategy.Text)) {
                SetStatus("填写现场条件组和方案，再开始记录。",true);
                return;
            }
            conditions[section]=condition.Text;
            nextStrategy=strategy.Text;
            var row = new TrialRecord {
                Section=section, Strategy=strategy.Text.Trim(), Condition=condition.Text.Trim(), Firmware=firmware,
                FirmwareBuild=Trim(firmwareBuild.Text), DraftHash=profile.Hash.ToString(CultureInfo.InvariantCulture),
                BoardHash=CurrentBoardHash(), HostBuild="v3.0 " + typeof(TrialBook).Module.ModuleVersionId.ToString("N").Substring(0,8)
            };
            active=new TrialCapture(row,clock(),lastDropId,lastRaceTicket);
            InvalidateDistanceTape();
            distancePageStrategy=pageStrategy;
            verdict.SelectedIndex=0;
            notes.Text=errorMm.Text="";
            foreach (TextBox input in measurement) input.Text="";
            SetStatus("已开始记录。可收起记录并操作下方控件，结束后展开填写结果。",false);
            Paint();
        }

        private string CurrentBoardHash()
        {
            uint? hash=profile.BenchHash ?? profile.BoardHash;
            return !hash.HasValue ? null : hash.Value.ToString(CultureInfo.InvariantCulture);
        }

        internal void Sent(Frame f,long now)
        {
            bool fixedDistance=f.Type=="move" || f.Type=="locmove";
            if (fixedDistance || f.Type=="manual" || f.Type=="locmanual" || f.Type=="turn" ||
                f.Type=="step" || f.Type=="drive" || f.Type=="race" && f.Word(1)=="go") {
                ++DistanceMotionVersion;
                InvalidateDistanceTape();
            }
            if (active!=null && active.Sent(f,now)) {
                if (fixedDistance) distanceCapturePending=true;
                PaintEvidence();
            }
        }

        internal void Receive(Frame f,long now)
        {
            if (f.Type=="GONGXUN") firmware=f.Word(1);
            if (active!=null && !painting && active.Receive(f,now)) {
                if (distanceCapturePending && active.Ended && active.Row.DeviceOutcome=="done" && f.Type=="MOVE" && f.Word(1)=="done")
                    distanceCompletion=f;
                if (f.Type=="LABRADAR" && f.Get("state")=="ok") {
                    if (String.IsNullOrWhiteSpace(errorMm.Text)) errorMm.Text=TrialStore.Format(active.Row.ErrorMm);
                    if (String.IsNullOrWhiteSpace(measurement[0].Text)) measurement[0].Text=TrialStore.Format(active.Row.Measurement1);
                    if (String.IsNullOrWhiteSpace(measurement[1].Text)) measurement[1].Text=TrialStore.Format(active.Row.Measurement2);
                }
                PaintEvidence();
            }
            uint id;
            if (f.Type=="DROP" && uint.TryParse(f.Get("id"),out id) && unchecked((int)(id-lastDropId))>0)
                lastDropId=id;
            if (f.Type=="RACE" && f.Get("state")=="armed" && uint.TryParse(f.Get("ticket"),out id) &&
                unchecked((int)(id-lastRaceTicket))>0) lastRaceTicket=id;
        }

        internal void ResetSession()
        {
            InvalidateDistanceTape();
            firmware=null;
            lastDropId=lastRaceTicket=0;
            if (active==null || active.Ended || active.IsRadarScan) return;
            active.Interrupt(clock());
            SetStatus("本趟没有继续采样。可保存中断证据，再开始新一趟。",true);
            PaintEvidence();
        }

        private void Save()
        {
            if (active==null) return;
            var result=(TrialOutcome)verdict.SelectedIndex;
            var row=active.Row;
            if (result==TrialOutcome.Success && (active.Failed || row.DeviceOutcome=="review" ||
                row.Approach!="人工观察" && !active.Ended ||
                (row.Approach.StartsWith("只观察",StringComparison.Ordinal) && (row.Section=="抓取" || row.Section=="放置")))) {
                SetStatus("本趟仅观察、设备还未完成或需复核，请记为待核实或失败。",true);
                return;
            }
            if (result==TrialOutcome.Success && row.Section=="放置" && String.IsNullOrWhiteSpace(measurement[2].Text)) {
                SetStatus("放置成功需填写现场实际放置件数。",true);
                return;
            }
            if (result==TrialOutcome.Success && row.Section=="抓取" && String.IsNullOrWhiteSpace(measurement[1].Text)) {
                SetStatus("抓取成功需填写实际抓入车槽件数。",true);
                return;
            }
            string detail=Trim(notes.Text);
            if (result==TrialOutcome.Failure && detail==null && String.IsNullOrWhiteSpace(row.DeviceReason)) {
                SetStatus("填写失败原因或观察到的现象。",true);
                return;
            }
            double? error, one, two, three;
            if (!Parse(errorMm.Text,-2400,2400,false,out error) ||
                !Parse(measurement[0].Text,0,12000,row.Section=="雷达" || row.Section=="放置",out one) ||
                !Parse(measurement[1].Text,row.Section=="底盘" ? -2400 : 0,2400,row.Section!="底盘",out two) ||
                !Parse(measurement[2].Text,row.Section=="底盘" ? -360 : 0,row.Section=="底盘" ? 360 : 2400,row.Section!="底盘",out three)) {
                SetStatus("请核对现场测量数值和单位。数量填非负整数，偏差可带正负号。",true);
                return;
            }
            if (result==TrialOutcome.Success && (row.Section=="放置" && three==0 || row.Section=="抓取" && two==0)) {
                SetStatus("请核对实物件数。零件数不能标为成功。",true);
                return;
            }
            if (row.Section=="放置" && three.HasValue && (one.GetValueOrDefault()+two.GetValueOrDefault()>three.Value)) {
                SetStatus("一环与二环件数的合计超过实放件数。请按互斥的落环结果填写。",true);
                return;
            }
            if (result==TrialOutcome.Success && (row.Section=="雷达" && (!one.HasValue || !two.HasValue || !three.HasValue) ||
                row.Section=="底盘" && !one.HasValue && !two.HasValue && !three.HasValue && !error.HasValue)) {
                SetStatus("请填入可核实的现场数值，再记录实物成功。",true);
                return;
            }
            row.Outcome=result;
            row.Notes=detail;
            row.ErrorMm=error;
            row.Measurement1=one;
            row.Measurement2=two;
            row.Measurement3=three;
            active.DeriveMoveError();
            row.ElapsedMs=active.Elapsed(clock());
            if (row.BoardHash!=CurrentBoardHash() && !active.Ended) row.BoardHash="试验中参数状态变化";
            if (row.DeviceOutcome==null) row.DeviceOutcome="unsampled";
            try {
                rows=store.Append(row);
            } catch (Exception ex) {
                if (!ReadWriteFailure(ex)) throw;
                SetStatus("保存未完成，当前趟仍保留。"+ex.Message,true);
                return;
            }
            savedDistanceTape=distanceCompletion!=null ? measurement[0].Text : null;
            active=null;
            ApplyNext();
            SetStatus("已保存现场试验。",false);
            Paint();
        }

        private void Abandon()
        {
            if (active==null || MessageBox.Show("丢弃本趟未保存的测量和回包？", "放弃现场记录", MessageBoxButton.YesNo)!=MessageBoxResult.Yes)
                return;
            active=null;
            InvalidateDistanceTape();
            ApplyNext();
            SetStatus("已放弃本趟记录。",false);
            Paint();
        }

        private static string Trim(string value) { return String.IsNullOrWhiteSpace(value) ? null : value.Trim(); }

        private static bool Parse(string text,double low,double high,bool integer,out double? number)
        {
            number=null;
            if (String.IsNullOrWhiteSpace(text)) return true;
            double parsed;
            if (!Double.TryParse(text,NumberStyles.AllowLeadingSign|NumberStyles.AllowDecimalPoint|NumberStyles.AllowLeadingWhite|
                NumberStyles.AllowTrailingWhite,CultureInfo.InvariantCulture,out parsed) ||
                Double.IsNaN(parsed) || parsed<low || parsed>high || (integer && Math.Truncate(parsed)!=parsed)) return false;
            number=parsed;
            return true;
        }

        private static bool ReadWriteFailure(Exception ex)
        {
            return ex is IOException || ex is UnauthorizedAccessException || ex is FormatException ||
                ex is XmlException || ex is ArgumentException || ex is InvalidOperationException || ex is OverflowException;
        }

        private void Reload()
        {
            try {
                rows=store.Read();
                SetStatus("现场记录保存在本机，可在下次打开时接着测。",false);
            } catch (Exception ex) {
                if (!ReadWriteFailure(ex)) throw;
                SetStatus("现场档案读取失败。"+ex.Message,true);
            }
            PaintComparison();
        }

        private void ExportCsv()
        {
            var dialog=new Microsoft.Win32.SaveFileDialog {
                Filter="现场记录 (*.csv)|*.csv", FileName="搬运车现场记录-"+DateTime.Now.ToString("yyyyMMdd-HHmm")+".csv"
            };
            if (dialog.ShowDialog()!=true) return;
            try {
                TrialStore.Export(dialog.FileName,rows);
                SetStatus("已导出 " + rows.Count + " 条现场记录。",false);
            } catch (Exception ex) {
                if (!ReadWriteFailure(ex)) throw;
                SetStatus("导出未完成。"+ex.Message,true);
            }
        }

        private void SetStatus(string message,bool problem)
        {
            status.Text=message;
            status.Foreground=problem ? UI.Gold : UI.Muted;
        }

        private void Paint()
        {
            string currentSection=active==null ? section : active.Row.Section;
            heading.Text="现场对比 · "+currentSection;
            toggle.Content=expanded ? "收起记录" : active==null ? "展开记录" : "展开填写结果";
            Visibility details=expanded ? Visibility.Visible : Visibility.Collapsed;
            Visibility input=active!=null ? details : Visibility.Collapsed;
            setup.Visibility=active==null ? details : Visibility.Collapsed;
            historyTools.Visibility=historyDetail.Visibility=comparison.Visibility=details;
            status.Visibility=details;
            feedback.Visibility=entry.Visibility=outcomeHint.Visibility=input;
            if (active==null && !expanded)
                heading.Text+=" · "+(Trim(strategy.Text) ?? "待选方案")+" · 待开始";
            PaintEvidence();
        }

        private void PaintEvidence()
        {
            if (active==null) return;
            var row=active.Row;
            if (!expanded)
                heading.Text="现场对比 · "+row.Section+" · "+row.Strategy+
                    (active.Ended ? " · 待填结果" : " · 记录中");
            reuseTape.Visibility=HasDistanceCompletion(distanceCompletion) && DistanceTapeSource!=null ?
                Visibility.Visible : Visibility.Collapsed;
            string result=row.DeviceOutcome==null ? "等本次设备回包" : "设备 " + DescribeDevice(row.DeviceOutcome);
            feedback.Text=row.Section+" / "+row.Strategy+" · "+result+" · 主控哈希 "+(row.BoardHash ?? "待读")+
                (row.Target==null ? "" : "\n目标   "+row.Target)+
                (row.Estimate==null ? "" : "\n回读   "+row.Estimate)+
                (row.LastObservation==null ? "" : "\n观测   "+row.LastObservation)+
                (row.DeviceReason==null ? "" : "\n原因   "+RaceMessages.Text(row.DeviceReason));
            outcomeHint.Text="选实物成功前请按现场结果复核。未量的数值留空，设备回读不填到尺测栏。";
            if (row.Section=="底盘") outcomeHint.Text += " 定距试验只填尺测行程时，误差按尺测减目标计算。";
            if (row.Section=="放置") outcomeHint.Text += " 落入一环的件数只记在一环栏。";
        }

        internal Func<Frame,string> DistanceTapeSource { private get; set; }
        internal long DistanceMotionVersion { get; private set; }

        internal void InvalidateDistanceTape()
        {
            distanceCompletion=null;
            savedDistanceTape=null;
            distanceCapturePending=false;
            reuseTape.Visibility=Visibility.Collapsed;
        }

        private bool HasDistanceCompletion(Frame completion)
        {
            return completion!=null && ReferenceEquals(completion,distanceCompletion) &&
                section=="底盘" && pageStrategy==distancePageStrategy;
        }

        internal string ReadDistanceTape(Frame completion)
        {
            return HasDistanceCompletion(completion) ? active==null ? savedDistanceTape : measurement[0].Text : null;
        }

        private void ReuseDistanceTape()
        {
            if (!String.IsNullOrWhiteSpace(measurement[0].Text)) {
                SetStatus("尺测行程已有内容，请清空后再复用。",true);
                return;
            }
            string value=HasDistanceCompletion(distanceCompletion) && DistanceTapeSource!=null ?
                DistanceTapeSource(distanceCompletion) : null;
            if (value==null) {
                SetStatus("请先在本次定距的标定区或三模式表填入有效卷尺行程。",true);
                return;
            }
            measurement[0].Text=value;
            SetStatus("已把本次定距的卷尺行程填入。请核对并保存本趟结果。",false);
        }

        private static string DescribeDevice(string value)
        {
            switch (value) {
                case "done": return "报告流程结束";
                case "fault": return "报告失败或中止";
                case "review": return "待复核";
                case "interrupted": return "采样中断";
                default: return "未记录结束状态";
            }
        }

        private void PaintComparison()
        {
            painting=true;
            try {
                string current=active==null ? section : active.Row.Section;
                shown=rows.Where(r=>r.Section==current).OrderByDescending(r=>r.Started).ToArray();
                history.ItemsSource=shown.Select(r=>r.Started.ToLocalTime().ToString("MM-dd HH:mm:ss")+" · "+r.Strategy+
                    " · "+TrialStore.OutcomeText(r.Outcome)).ToArray();
                history.SelectedIndex=shown.Length==0 ? -1 : 0;
                comparison.ItemsSource=TrialComparison.Summarize(rows,current).Select(r=>new ComparisonLine(r,current)).ToArray();
                export.IsEnabled=rows.Count!=0;
                UI.DisabledReason(export,"还没有保存的实验记录。");
            } finally { painting=false; }
            PaintHistory();
        }

        private void PaintHistory()
        {
            if (painting) return;
            int i=history.SelectedIndex;
            if (i<0 || i>=shown.Length) {
                historyDetail.Text="本类还没有已保存的记录。";
                return;
            }
            var r=shown[i];
            string[] names=TrialRecord.MeasureLabels(r.Section);
            var measured=new[] { r.Measurement1,r.Measurement2,r.Measurement3 }.Select((val,n)=>
                val.HasValue ? names[n]+" "+TrialStore.Format(val) : null).Where(value=>value!=null);
            string measurements=String.Join(" · ",measured);
            historyDetail.Text=r.Condition+" · "+r.Approach+" · "+(r.ElapsedMs/1000.0).ToString("0.0",CultureInfo.InvariantCulture)+" s"+
                " · "+DescribeDevice(r.DeviceOutcome)+(r.ErrorMm.HasValue ? " · 实测误差 "+TrialStore.Format(r.ErrorMm)+" mm" : "")+
                (measurements.Length==0 ? "" : " · "+measurements)+
                (r.Target==null ? "" : "\n目标   "+r.Target)+
                (r.Estimate==null ? "" : "\n回读   "+r.Estimate)+
                (r.LastObservation==null ? "" : "\n观测   "+r.LastObservation)+
                (String.IsNullOrEmpty(r.Notes) ? "" : "\n"+r.Notes)+
                (String.IsNullOrEmpty(r.DeviceReason) ? "" : "\n"+RaceMessages.Text(r.DeviceReason));
        }

        private sealed class ComparisonLine
        {
            public string Condition { get; private set; }
            public string Strategy { get; private set; }
            public string Samples { get; private set; }
            public string Rate { get; private set; }
            public string Error { get; private set; }
            public string Metrics { get; private set; }
            public string Setup { get; private set; }
            public string Builds { get; private set; }

            internal ComparisonLine(TrialComparison group,string section)
            {
                Condition=group.Condition;
                Strategy=group.Strategy+" / "+group.Approach;
                Samples=group.Total+" 趟 · "+(group.Total-group.Success-group.Failure)+" 待核实";
                int confirmed=group.Success+group.Failure;
                Rate=confirmed==0 ? "待核实" : group.Success+"/"+confirmed+" · "+
                    (100.0*group.Success/confirmed).ToString("0.#",CultureInfo.InvariantCulture)+"%";
                Error=group.Measured==0 ? "未量" : TrialStore.Format(group.Median)+" / "+TrialStore.Format(group.Worst)+" · "+group.Measured+" 趟";
                var names=TrialRecord.MeasureLabels(section);
                Metrics=String.Join(" · ",group.MetricMedians.Select((value,i)=>value.HasValue ?
                    names[i]+" "+TrialStore.Format(value)+"（"+group.MetricCounts[i]+"）" : null).Where(value=>value!=null));
                Setup=group.Setup;
                Builds=group.Builds;
            }
        }
    }
}
