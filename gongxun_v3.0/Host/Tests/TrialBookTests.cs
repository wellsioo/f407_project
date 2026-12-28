using System;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal static class TrialBookTests
    {
        private static void Check(bool condition,string scenario)
        {
            if (!condition) throw new InvalidOperationException("Trial book: " + scenario);
        }

        private static Frame F(string line) { return new Frame(line); }

        private static TrialRecord Record(string section)
        {
            return new TrialRecord { Section=section, Condition="同一场地", Strategy="方案 A", BoardHash="123",
                Firmware="v3.0", FirmwareBuild="test", HostBuild="test host", DraftHash="321" };
        }

        private static void MoveCapture()
        {
            var row=Record("底盘");
            var capture=new TrialCapture(row,100,0,0);
            var done=F("MOVE done dir=l goal=1000 delta=992 cross=3 peak=411");
            Check(!capture.Receive(done,101) && row.Estimate==null,"stale completion before command");
            Check(capture.Sent(F("locmove l 1000 60 kf 1"),110),"capture fixed-distance command");
            Check(!capture.Receive(done,109),"late-dequeued reply keeps original timestamp");
            Check(!capture.Receive(F("MOVE done dir=r goal=1000 delta=998"),120),"different move direction");
            Check(capture.Receive(done,250),"capture selected move completion");
            Check(capture.Elapsed(500)==140 && row.DeviceOutcome=="done" && row.Outcome==TrialOutcome.Unverified &&
                row.Estimate.Contains("992 mm") && row.Trace.Count==2,"firmware end, independent physical verdict");
            row.Measurement1=988;
            capture.DeriveMoveError();
            Check(row.ErrorMm==-12,"calculate tape-minus-target, independent of encoder error");
        }

        private static void RunCapture()
        {
            var row=Record("底盘");
            var capture=new TrialCapture(row,100,0,17);
            Check(capture.Sent(F("race survey 123 pc 60 2 1 pose 30"),120),"capture survey prepare");
            Check(!capture.Receive(F("RACE mode=chassis state=armed hash=123 ticket=17"),130),"reject old ready ticket");
            Check(!capture.Receive(F("RACE mode=chassis state=armed hash=456 ticket=18"),130),"reject other profile");
            Check(capture.Receive(F("RACE mode=chassis state=armed hash=123 ticket=18 survey=review posts=3"),140) &&
                row.LastObservation.Contains("3"),"accept current ticket and surveyed post count");
            Check(!capture.Sent(F("race go 123 17"),145),"do not bind stale host start");
            Check(capture.Sent(F("race go 123 18"),150),"bind current host start");
            Check(!capture.Receive(F("RACE mode=chassis state=done ms=70"),160),"reject terminal without start edge");
            Check(capture.Receive(F("RACE mode=chassis state=running ms=90 ex=61 ey=30 gx=86 gy=30"),290),"observe running state");
            Check(!capture.Receive(F("RACE mode=chassis state=done ms=80"),300),"reject older board progress");
            Check(capture.Receive(F("RACE mode=chassis state=fault ms=100 error=wheel_feedback"),310),"capture fault and reason");
            Check(capture.Failed && row.DeviceReason=="wheel_feedback","machine fault remains visible");
            capture=new TrialCapture(Record("底盘"),400,0,18);
            Check(capture.Sent(F("race survey 123 pc 60 2 1 pose 30"),405),"next survey prepare");
            Check(capture.Receive(F("RACE mode=chassis state=fault stage=survey error=map_empty survey=failed"),600) &&
                capture.Failed,"record preflight failure without elapsed field");
        }

        private static void DropAndRadar()
        {
            var row=Record("放置");
            var capture=new TrialCapture(row,0,20,0);
            Check(capture.Sent(F("drop begin 123 1 2 3 20 50 -1000 3662 5014 -11300 1140"),10),"capture tray/ring selection");
            Check(!capture.Receive(F("DROP state=ready id=20 step=0"),20),"reject stale drop session");
            Check(capture.Receive(F("DROP state=ready id=21 step=0"),30),"accept newly prepared drop session");
            Check(!capture.Receive(F("DROP state=done id=21 step=6"),40),"drop serial ACK is not completion");
            Check(capture.Sent(F("drop step 21 1"),45),"bind next step");
            Check(!capture.Sent(F("drop step 21 4"),47),"refuse incorrectly ordered requests");
            Check(capture.Receive(F("DROP state=working id=21 step=1 t5=5014 t6=0 t7=1140 p5=4821 p6=0 p7=1140 mask=7"),
                50) && row.Estimate.Contains("4821"),"keep current target and estimates");
            capture.Interrupt(60);
            Check(capture.Failed && !capture.Receive(F("DROP state=done id=21 step=6"),80),"disconnect freezes old capture");

            row=Record("雷达");
            capture=new TrialCapture(row,0,0,0);
            Check(!capture.Receive(F("LABRADAR state=ok op=verify zone=2 id=old count=3"),20),"late network reply ignored");
            Check(capture.Receive(F("LABRADAR state=begin op=verify zone=2 id=new"),22),"bind new scan");
            Check(!capture.Receive(F("LABRADAR state=ok op=verify zone=1 id=new count=3"),30),"wrong survey zone");
            Check(capture.Receive(F("LABRADAR state=ok op=verify zone=2 id=new count=3 miss=1 extra=0 err_mm=14.5"),114),"scan result");
            Check(row.ErrorMm==14.5 && row.Measurement1==1 && row.Outcome==TrialOutcome.Unverified,"paired measurement and no inferred success");
        }

        private static void StepModes()
        {
            foreach (string mode in new[] {"pick","fixed","store","back","stack"}) {
                string section=mode=="pick" ? "抓取" : "放置";
                var row=Record(section);
                var capture=new TrialCapture(row,0,40,0);
                Check(capture.Sent(F("drop "+mode+" 123 1 2 3 20 50 -1000 3662 5014 -11300 1140"),10),"track "+mode);
                Check(capture.Receive(F("DROP state=working id=41 step=0"),12),"track initial axes and wheels check");
                Check(capture.Receive(F("DROP state=ready id=41 step=0"),15),"ready "+mode);
                for (int step=1;step<=6;++step) {
                    string id=" id=41 step="+step;
                    long now=20+step*10;
                    Check(capture.Sent(F("drop step 41 "+step),now),"capture next step");
                    Check(capture.Receive(F("DROP state=working"+id),now+1),"observe working step");
                    string terminal=step==6 ? "done" : "ready";
                    Check(capture.Receive(F("DROP state="+terminal+id),now+2),"capture step result");
                }
                Check(capture.Ended && row.Outcome==TrialOutcome.Unverified && row.Setup.Contains("车槽 1"),"verified physical result must be separate");
            }
        }

        private static void CompareAndSave()
        {
            var a=Record("底盘"); a.ErrorMm=-6; a.Measurement2=3; a.Outcome=TrialOutcome.Success;
            var b=Record("底盘"); b.ErrorMm=2; b.Measurement2=-1; b.Outcome=TrialOutcome.Failure; b.Notes="  =cmd\n说明";
            var unknown=Record("底盘");
            var changed=Record("底盘"); changed.BoardHash="44";
            var other=Record("雷达");
            var all=new[]{a,b,unknown,changed,other};
            var comparisons=TrialComparison.Summarize(all,"底盘");
            var group=comparisons.Single(g=>g.Total==3);
            Check(comparisons.Length==2 && group.Success==1 && group.Failure==1 && group.Measured==2 &&
                group.Median==4 && group.Worst==6 && group.MetricMedians[1]==1 && group.MetricCounts[1]==2,
                "grouping, absolute errors and unknown outcomes");
            Check(TrialStore.CsvCell("\t=1+2").StartsWith("\"'",StringComparison.Ordinal) &&
                TrialStore.CsvCell("   @SUM(A1)").StartsWith("\"'",StringComparison.Ordinal) &&
                TrialStore.CsvCell("-6") == "\"-6\"","spreadsheet formula guard and signed numerical measurements");
            string directory=Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"gongxun-trials-test-"+Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(directory);
            try {
                string archive=Path.Combine(directory,"archive.xml"), export=Path.Combine(directory,"export.csv");
                var store=new TrialStore(archive);
                a.Trace.Add("+12 ms RX " + "<中文>&");
                foreach (var row in all) store.Append(row);
                store.Append(all[0]);
                var reloaded=new TrialStore(archive).Read();
                Check(reloaded.Count==5 && reloaded[0].Id==a.Id && reloaded[0].ErrorMm==-6 && reloaded[0].Trace.SequenceEqual(a.Trace) &&
                    reloaded[1].Notes==b.Notes && reloaded[2].Outcome==TrialOutcome.Unverified,"restart and duplicate save");
                TrialStore.Export(export,reloaded);
                Check(File.ReadAllText(export).Contains("'  =cmd"),"export original notes with formula protection");
                File.WriteAllText(archive,"<damaged/>");
                try {
                    store.Append(a);
                    throw new InvalidOperationException("corrupt saved archive unexpectedly accepted");
                } catch (FormatException) { }
                Check(File.ReadAllText(archive)=="<damaged/>","damaged archive is preserved");
                SessionUi(new TrialStore(Path.Combine(directory,"ui.xml")));
                DistanceTapeUi(new TrialStore(Path.Combine(directory,"distance.xml")));
            } finally {
                // All filenames are created by this test under a fresh, private directory.
                foreach (string path in Directory.EnumerateFiles(directory)) File.Delete(path);
                Directory.Delete(directory);
            }
        }

        private static T Child<T>(DependencyObject root, Func<T,bool> where) where T : DependencyObject
        {
            var candidate=root as T;
            if (candidate!=null && where(candidate)) return candidate;
            foreach (DependencyObject child in LogicalTreeHelper.GetChildren(root).OfType<DependencyObject>()) {
                candidate=Child(child,where);
                if (candidate!=null) return candidate;
            }
            return null;
        }

        private static void Click(TrialBook book,string title)
        {
            var button=Child<Button>(book,b=>Equals(b.Content,title));
            Check(button!=null && button.IsEnabled,"trial book button "+title);
            button.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        }

        private static void SessionUi(TrialStore store)
        {
            var profile=new RaceProfile { BoardHash=123 };
            long now=100;
            var book=new TrialBook(profile,()=>now,store);
            book.Choose("底盘","编码器");
            Click(book,"展开记录");
            var conditions=Child<TextBox>(book,b=>b.Width==190);
            Check(conditions!=null,"conditions editor exists");
            conditions.Text="场地甲";
            Click(book,"开始对比实验");
            Click(book,"收起记录");
            Check(Child<DataGrid>(book,b=>true).Visibility==Visibility.Collapsed,"collapse comparison grid while recording");
            Check(Child<Button>(book,b=>Equals(b.Content,"保存这一趟")).Parent is WrapPanel &&
                ((WrapPanel)Child<Button>(book,b=>Equals(b.Content,"保存这一趟")).Parent).Visibility==Visibility.Collapsed,
                "collapse result editors while recording");
            book.Sent(F("move l 1000 60"),now=200);
            book.Receive(F("MOVE done dir=l goal=1000 delta=993 cross=2"),now=450);
            Check(Child<TextBlock>(book,t=>t.Text=="现场对比 · 底盘 · 编码器 · 待填结果")!=null,
                "collapsed trial keeps strategy and completion status");
            Click(book,"展开填写结果");
            book.Choose("放置","逐环纠偏");
            Check(Child<TextBlock>(book,t=>t.Text.Contains("993 mm"))!=null,"display machine estimate during page switch");
            var verdict=Child<ComboBox>(book,b=>b.Items.Contains("实物成功"));
            Check(verdict!=null && verdict.SelectedIndex==0,"default physical verdict unverified");
            verdict.SelectedIndex=1;
            Click(book,"保存这一趟");
            Check(store.Read().Count==0,"measurement missing, no success record");
            verdict.SelectedIndex=0;
            Click(book,"保存这一趟");
            var row=store.Read().Single();
            Check(row.Section=="底盘" && row.Strategy=="编码器" && row.Condition=="场地甲" &&
                row.Outcome==TrialOutcome.Unverified && row.DeviceOutcome=="done","page switch keeps the original trial group");
            Check(Child<TextBlock>(book,t=>t.Text=="现场对比 · 放置")!=null,"new page shown after commit");
        }

        private static void DistanceTapeUi(TrialStore store)
        {
            long now=100;
            var book=new TrialBook(new RaceProfile(),()=>now,store);
            var request=F("locmove l 1000 60 kf 1");
            const string line="MOVE done dir=l goal=1000 rpm=60 loc=kf mount=1 line=1 auto=0 delta=993 cross=2";
            var done=F(line);
            Check(ChassisPage.MatchesDistanceCompletion(request,done),"same direction, target, speed, source and mount");
            foreach (Frame other in new[] { F(line.Replace("rpm=60","rpm=55")), F(line.Replace("loc=kf","loc=enc")),
                F(line.Replace("mount=1","mount=2")), F(line.Replace("line=1","line=0")), F(line.Replace("auto=0","auto=1")) })
                Check(!ChassisPage.MatchesDistanceCompletion(request,other),"reject another distance strategy or automatic run");
            Check(ChassisPage.MatchesDistanceCompletion(F("move f 1000 60 live"),
                F("MOVE done dir=f goal=1000 rpm=60 loc=enc mount=0 line=0 auto=0")),"plain encoder move without mount");
            book.DistanceTapeSource=frame=>ReferenceEquals(frame,done) ? "989.5" : null;
            book.Choose("底盘","定距");
            Click(book,"展开记录");
            Child<TextBox>(book,b=>b.Width==190).Text="场地甲";
            Click(book,"开始对比实验");
            book.Sent(request,now=200);
            book.Receive(done,now=450);
            Check(book.ReadDistanceTape(done)=="" && book.ReadDistanceTape(F(line))==null,
                "no automatic tape adoption, even an identical frame instance cannot authorize copying");
            Click(book,"复用定距卷尺行程");
            Check(book.ReadDistanceTape(done)=="989.5","explicit copy targets only the same active distance run");
            var tape=Child<TextBox>(book,b=>b.Text=="989.5");
            tape.Text="990";
            Click(book,"复用定距卷尺行程");
            Check(tape.Text=="990" && store.Read().Count==0,"copy neither overwrites nor saves");
            book.Choose("底盘","另一项底盘策略");
            Check(book.ReadDistanceTape(done)==null,"wrong foreground strategy blocks reuse");
            book.Choose("底盘","定距");
            Click(book,"收起记录");
            Click(book,"展开填写结果");
            Check(book.ReadDistanceTape(done)=="990","folding preserves the draft tape value");
            Click(book,"保存这一趟");
            Check(book.ReadDistanceTape(done)=="990","same completed run can share its saved tape value");
            book.Sent(request,now=500);
            Check(book.ReadDistanceTape(done)==null,"a repeat command invalidates the previous tape transfer");
            book.Receive(done,now=600);
            Check(book.ReadDistanceTape(done)==null,"a second completion cannot reopen the first trial");
            Click(book,"开始对比实验");
            book.Sent(request,now=700);
            book.Receive(done,now=820);
            Check(book.ReadDistanceTape(done)=="","the next trial starts with an empty tape editor");
            book.Sent(F("manual f 20 live"),now=830);
            Check(book.ReadDistanceTape(done)==null,"a different movement makes the tape ineligible for reuse");
            Click(book,"保存这一趟");
            Click(book,"开始对比实验");
            book.Sent(request,now=900);
            book.Receive(done,now=960);
            Check(book.ReadDistanceTape(done)=="","fresh completion establishes new eligibility");
            book.ResetSession();
            Check(book.ReadDistanceTape(done)==null,"disconnect invalidates even a completed trial's tape transfer");
        }

        internal static void Run()
        {
            MoveCapture();
            RunCapture();
            DropAndRadar();
            StepModes();
            CompareAndSave();
            Console.WriteLine("PASS field trial records: scoped telemetry, physical verdicts, group comparison, persisted samples and CSV");
        }
    }
}
