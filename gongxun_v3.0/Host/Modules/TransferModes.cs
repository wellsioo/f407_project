using System;
using System.IO;
using System.Linq;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal sealed partial class ProcessDropPage
    {
        private static readonly string[] Commands={"begin","fixed","pick","back","store","stack"};
        private readonly ComboBox method=UI.Select(195,"加工放置 · 逐环纠偏","加工放置 · 固定示教","原料抓取 · 停稳再抓","加工回取","暂存下层","同色码垛");
        private readonly ComboBox batch=UI.Select(95,"第 1 批","第 2 批");
        private readonly ComboBox candidate=UI.Select(132,"A 中央固定点","B 左候选点","B 右候选点");
        private readonly WrapPanel methodBar=new WrapPanel();
        private readonly TextBlock[] poseTitle={UI.Label("车槽取料"),UI.Label("加工放料")};
        private readonly TextBlock methodHelp=UI.Text("",13,UI.Gold);
        private Button remember,observe;
        private bool watching, seenFrame, applyingTask;
        private long windowSince=-1, longest, lastAt;
        private int windows;
        private uint lastFrame;
        private string observedPlace;
        internal Func<string> TaskCode;
        internal event Action Selection;
        internal string Category { get { return method.SelectedIndex==2?"抓取":"放置"; } }
        internal string Strategy { get { return PcMode?"电脑视觉 · 固定车槽 2":method.SelectedIndex==2?(string)candidate.SelectedItem:(string)method.SelectedItem; } }
        private int TargetIndex { get {
            int k=method.SelectedIndex;
            return k==2 ? 0 : (k==4?7:k==5?10:4)+ring.SelectedIndex;
        } }

        private void SetupModes()
        {
            method.Tag="transferMode";
            method.SelectedIndex=candidate.SelectedIndex=batch.SelectedIndex=0;
            observe=UI.Button("只看目标 15 s",Observe);
            remember=UI.Button("保存候选点",SaveCandidate);
            foreach (var item in new UIElement[]{method,candidate,batch,
                UI.Button("按任务码带入本槽",()=>LoadTask(false)),UI.Button("下一槽",()=>LoadTask(true))})
                methodBar.Children.Add(item);
            View.Children.Add(methodBar);
            methodHelp.TextWrapping=TextWrapping.Wrap;
            methodHelp.Margin=new Thickness(0,4,0,4);
            View.Children.Add(methodHelp);
            method.SelectionChanged+=delegate { RefreshMode(); };
            candidate.SelectionChanged+=delegate { RefreshMode(); };
            color.SelectionChanged+=delegate {ready.IsChecked=false;};
            batch.SelectionChanged+=delegate {ready.IsChecked=false;};
        }

        internal void SelectMethod(int index)
        {
            if (!Active) method.SelectedIndex=index;
        }

        private void LoadTask(bool advance)
        {
            if (Active) return;
            if (PcMode && advance) { Show("本机视觉固定使用车槽 2，不能自动换槽。",true); return; }
            string text=(TaskCode==null ? null : TaskCode()) ?? "";
            if (!RaceReplay.Valid(text)) { Show("先到工作台核对四段任务码。",true); return; }
            int k=method.SelectedIndex;
            if ((k==4 && batch.SelectedIndex!=0) || (k==5 && batch.SelectedIndex!=1)) {
                Show("暂存下层选第 1 批，同色码垛选第 2 批。",true); return;
            }
            string[] g=text.Split('+');
            int b=2*batch.SelectedIndex, i=advance ? (slot.SelectedIndex+1)%3 : slot.SelectedIndex;
            char c=g[b][i];
            int destination=k==2 ? 0 : (k>=4 ? g[1][g[0].IndexOf(c)] : g[b+1][i])-'1';
            applyingTask=true;
            try {
                slot.SelectedIndex=i;
                color.SelectedIndex=c-'1';
                ring.SelectedIndex=destination;
            } finally { applyingTask=false; }
            LoadPoses();
            Show(text+"    "+RacePage.TrialHint(text,6*b+3*(k==2?0:k==3?2:k>=4?3:1)+i+1)+"    只带入参数，未动作。");
        }

        private void RefreshMode()
        {
            int k=method.SelectedIndex;
            pcMode.Visibility=k==0 ? Visibility.Visible : Visibility.Collapsed;
            if (k!=0) pcMode.IsChecked=false;
            bool pick=k==2 || k==3;
            candidate.Visibility=k==2?Visibility.Visible:Visibility.Collapsed;
            remember.Visibility=k==2 && candidate.SelectedIndex!=0?Visibility.Visible:Visibility.Collapsed;
            ring.Visibility=k==2?Visibility.Collapsed:Visibility.Visible;
            if (k==2) ring.SelectedIndex=0;
            if (k==4 || k==5) batch.SelectedIndex=k-4;
            int selected=ring.SelectedIndex;
            ring.ItemsSource=Enumerable.Range(1,3).Select(i=>(k>=4?"暂存位 ":"加工环 ")+i).ToArray();
            ring.SelectedIndex=Math.Max(0,selected);
            poseTitle[0].Text=pick?"车槽放料":"车槽取料";
            poseTitle[1].Text=k==2?"原料取料":k==3?"加工回取":k>=4?"暂存放料":"加工放料";
            StepNames=pick ? new[]{"空爪到料上方","看料纠偏","复查抓取","转槽到位","入槽松爪","验料收臂"} :
                k==1 ? new[]{"空爪到环上方","核对固定点","转槽取料","返回示教点","下降松爪","直接收臂"} :
                k==5 ? new[]{"空爪到下层","核对同色纠偏","转槽取料","返回纠偏点","下降松爪","复核收臂"} : OriginalSteps;
            for (int i=0;i<6;++i) stages[i].Content=(i+1)+" "+StepNames[i];
            methodHelp.Text=pick?"确认车槽空闲。第 3 步重看物料，目标移动或错色时禁止下探。请先测停留窗口，连续转动时只观察。":
                k==1?"固定示教请人工确认车槽物料与目标空环。":"先确认源槽物料，再用空爪对准目标。对准后保持车、工位和物料不动，发生变化立即停止。";
            LoadPoses();
            ClearReadbacks();
            Show("只切换工序。先核对槽位、颜色、目标及行程。");
            if (Selection!=null) Selection();
        }

        // 只观察复用现有单件视图。临时代码只用于描述当前槽、颜色和目标，
        // 不写比赛任务码。选取料、加工回取时看来源，其他工序看目的地。
        private void Observe()
        {
            if (Active || !live() || !profile.BenchSynced) return;
            int k=method.SelectedIndex, i=slot.SelectedIndex;
            char[] colors="123456".ToCharArray(), rings="123".ToCharArray();
            Exchange(colors,i,color.SelectedIndex);
            Exchange(rings,i,ring.SelectedIndex);
            string pair=new string(colors,0,3)+"+"+new string(rings);
            string code=pair+"+"+pair;
            int n=(k==2?1:k==3?7:k==4?10:k==5?22:4)+i;
            string view=k==2 || k==3 ? "src" : "dst";
            if (!Send("sight "+n+" "+view+" "+code+" "+profile.Hash)) return;
            observedPlace=k==2 ? "raw1" : (k==4?"store":k==5?"stack":"process")+(ring.SelectedIndex+1);
            watching=true; seenFrame=false;
            deadline=longest=0; windowSince=-1; windows=0;
            ClearReadbacks();
            Show("只读观察 "+observedPlace+"，不驱动底盘和机械臂。合格窗口按主控连续新帧估算。");
            Update();
        }

        private static void Exchange(char[] a,int i,int j)
        {
            char c=a[i]; a[i]=a[j]; a[j]=c;
        }

        private void ObserveResult(Frame f,long now)
        {
            if (f.Type=="ERR" && f.Word(1)=="RACE" || f.Type=="RACE" && f.Get("mode")=="look" &&
                (f.Get("state")=="done" || f.Get("state")=="fault")) {
                ResetSession();
                if (f.Get("state")=="done") Show("观察结束。用最长连续合格窗口对照实测下探和夹紧用时，未执行抓放。");
                else Show("观察失败，请检查示教同步和 Q/R 连接。"+f.Get("error"),true);
                return;
            }
            uint frame;
            if (f.Type!="SIGHT" || f.Get("place")!=observedPlace || !uint.TryParse(f.Get("frame"),out frame) ||
                seenFrame && unchecked((int)(frame-lastFrame))<=0) return;
            lastFrame=frame; seenFrame=true;
            int good,need;
            if (now-lastAt>profile["age_ms"].Value) windowSince=-1;
            lastAt=now;
            if (f.Get("reason")=="ok" && int.TryParse(f.Get("good"),out good) &&
                int.TryParse(f.Get("need"),out need) && need>0 && good>=need) {
                if (windowSince<0) {windowSince=now;windows++;}
                longest=Math.Max(longest,now-windowSince);
            } else windowSince=-1;
            vision.Text="帧 "+frame+" · "+f.Get("age")+" ms   色号 "+f.Get("got")+"   dx/dy "+f.Get("dx")+" / "+f.Get("dy")+
                " px   "+f.Get("reason")+"   连续合格 "+windows+" 段   最长 "+longest+" ms";
        }

        // 候选点隔离于中央点与板端档案。档案哈希变化后必须重新核对。
        private string CandidateFile {
            get { return Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                "Gongxun","v3","pick-"+profile.Hash+"-"+candidate.SelectedIndex+".txt"); }
        }
        private string[] CandidateValues() { return Enumerable.Range(0,3).Select(i=>poses[1,i].Text.Trim()).ToArray(); }
        private bool SavedCandidateMatches()
        {
            try { return File.Exists(CandidateFile) && File.ReadAllLines(CandidateFile).SequenceEqual(CandidateValues()); }
            catch (Exception) { return false; }
        }
        private void SaveCandidate()
        {
            if (Active || candidate.SelectedIndex==0) return;
            string[] data=CandidateValues();
            for (int i=0;i<3;++i) {
                int n;
                if (!int.TryParse(data[i],out n) || n<profile["axis["+i+"].min"].Value ||
                    n>profile["axis["+i+"].max"].Value) { Show("请填写限位内实测的三个脉冲。",true); return; }
            }
            try {
                Directory.CreateDirectory(Path.GetDirectoryName(CandidateFile));
                File.WriteAllLines(CandidateFile,data);
                ready.IsChecked=false;
                Show("已按本档案保存至电脑，未移动。");
            } catch(Exception e) { Show(e.Message,true); }
        }
        private void RestoreCandidate()
        {
            if (method.SelectedIndex!=2 || candidate.SelectedIndex==0) return;
            string[] data={};
            try { if (File.Exists(CandidateFile)) data=File.ReadAllLines(CandidateFile); }
            catch(Exception e) { Show(e.Message,true); }
            for(int i=0;i<3;++i) poses[1,i].Text=data.Length==3 ? data[i] : "";
        }
    }
}
