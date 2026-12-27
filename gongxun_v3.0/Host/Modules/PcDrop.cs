using System;
using System.Diagnostics;
using System.IO;
using System.Text.RegularExpressions;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media.Imaging;

namespace Gongxun.Host
{
    internal sealed partial class ProcessDropPage
    {
        private readonly CheckBox pcMode=new CheckBox { Content="电脑视觉 · 固定车槽 2（转盘不输出）" };
        private readonly CheckBox jointMode=new CheckBox { Content="三环联合纠偏 · 加工 2 绿料", IsEnabled=false };
        private readonly TextBlock jointInfo=UI.Text("",13,UI.Mint);
        internal Action<uint,string,int> OfferBase;
        private bool jointSession;
        private string watchTicket;
        private readonly Image pcPicture=new Image { Width=320, Height=240, Visibility=Visibility.Collapsed };
        private bool PcMode { get { return pcMode.IsChecked==true; } }
        private Process pcWorker;
        private string pcStart;
        private long pcDeadline;

        private void SetupPcDrop(Panel controls)
        {
            selectors.Children.Add(pcMode);
            selectors.Children.Add(jointMode);
            jointInfo.TextWrapping=TextWrapping.Wrap;
            controls.Children.Add(jointInfo);
            jointMode.Checked+=delegate {
                ring.SelectedIndex=1;
                color.SelectedIndex=3;
                ready.IsChecked=false;
                jointInfo.Text="本机取图只比较画面。实车第 2 步先核对观察位，再分配底盘或机械臂纠偏。";
            };
            jointMode.Unchecked+=delegate { jointInfo.Text=""; ready.IsChecked=false; };
            selectors.Children.Add(UI.Button("本机取图 · 只读",()=> {
                if (!Active && pcWorker==null && method.SelectedIndex==0) StartPc(null);
                else Show("请在加工放置逐环纠偏页，结束作业后取图。",true);
            }));
            controls.Children.Add(pcPicture);
            pcMode.Checked+=delegate {
                jointMode.IsEnabled=true;
                slot.SelectedIndex=1;
                slot.IsEnabled=false;
                ready.IsChecked=false;
                CancelRunAll();
                StepNames=(string[])OriginalSteps.Clone();
                StepNames[2]="固定槽 2 取料";
                stages[2].Content="3 固定槽 2 取料";
                methodHelp.Text="仅单件分步。确认槽 2 固定在取料点，人员已离开。不会换槽，实际环号与颜色需单独核对。";
                Update();
            };
            pcMode.Unchecked+=delegate {
                jointMode.IsChecked=false;
                jointMode.IsEnabled=false;
                slot.IsEnabled=true;
                ready.IsChecked=false;
                if (method.SelectedIndex==0) RefreshMode();
                Update();
            };
        }

        private void StartPc(string request)
        {
            jointSession=jointMode.IsChecked==true;
            watchTicket=null;
            jointInfo.Text="";
            if (jointSession && (ring.SelectedIndex!=1 || color.SelectedIndex!=3)) {
                Show("联合纠偏只标定了加工 2 号环单件绿料。",true); return;
            }
            if (jointSession && request!=null && !JointSettings()) {
                Show("请导入并同步本轮联合标定档，重新载入加工 2 示教值。",true); return;
            }
            string script=Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"Pi","pc_drop.py");
            if (!File.Exists(script)) { Show("缺少 Pi/pc_drop.py，请从工程目录启动上位机。",true);return; }
            pcPicture.Visibility=Visibility.Collapsed;
            var p=new Process();
            p.StartInfo=new ProcessStartInfo("python","-B -u \""+script+"\" --ring "+(ring.SelectedIndex+1)+
                " --color "+(color.SelectedIndex+1)+(request==null?" --look":"")+(jointSession?" --joint":"")) {
                UseShellExecute=false,CreateNoWindow=true,RedirectStandardInput=true,RedirectStandardOutput=true
            };
            pcWorker=p;
            pcStart=request;
            pcDeadline=DateTime.UtcNow.AddSeconds(10).Ticks;
            p.OutputDataReceived+=(sender,args)=> {
                string line=args.Data;
                pcMode.Dispatcher.BeginInvoke(new Action(()=> {
                    if (pcWorker==p) PcReply(line);
                }));
            };
            try {
                p.Start();
                p.BeginOutputReadLine();
                if (request!=null) { preparing=pending=true; Update(); }
                Show("正在读取本机 USB Camera…");
            } catch (Exception ex) {
                ClosePc(); Show("电脑相机启动失败 · "+ex.Message,true);
            }
        }

        private void PcReply(string line)
        {
            if (jointSession && line!=null && line.StartsWith("RINGS ") && !Active) {
                string[] data=line.Split(' ');
                jointInfo.Text=data.Length==12 ?
                    "相对基准画面右移 "+data[1]+" px，下移 "+data[2]+" px，顺时针 "+data[3]+
                    "°，比例 "+data[4]+"，残差 "+data[5]+" px。只读，未核对轴。环心 "+String.Join(" ",data,6,6) :
                    "三环不全或不稳定，不能判断底盘。";
                return;
            }
            if (jointSession && line!=null && line.StartsWith("BASE ")) {
                string[] data=line.Split(' ');
                int amount;
                uint session=id;
                bool valid=PcMode && pending && nextStep==2 && session!=0 && data.Length==4 &&
                    data[1]==watchTicket && JointSettings() && profile.BenchSynced && live();
                Stop();
                if (valid && int.TryParse(data[3],out amount) && DockStep.Valid(data[2],amount) && OfferBase!=null) {
                    OfferBase(session,data[2],amount);
                    jointInfo.Text="已中止取料。待主控确认取消后，到机械臂调试收车，再到底盘控制按住联合纠偏。移动后须重新观察。";
                } else jointInfo.Text="底盘建议失效，需重新观察。";
                return;
            }
            if (line==null || line.StartsWith("FAIL ")) {
                Stop();
                if (jointSession && line!=null && line!="FAIL calibration") {
                    jointInfo.Text=line=="FAIL base_unmeasured" ? "超出精调范围，尚缺底盘实测响应。已停止，不能挪用机械臂系数。" :
                        "联合纠偏停止，请核对三轴观察位、环号和测量范围。原因 "+line.Substring(5);
                    return;
                }
                Show(line=="FAIL calibration" ? "本机相机尚未完成标定。先只读取图，核对空环、物料平面和纠偏矩阵。" :
                    "电脑视觉中断，检查 USB Camera、Python、PyAV 与 OpenCV。",true);
                return;
            }
            if (line.StartsWith("LOOK ") && !Active) {
                ClosePc();
                int at=line.LastIndexOf(' ');
                try {
                    var image=new BitmapImage();
                    using (var stream=new MemoryStream(Convert.FromBase64String(line.Substring(at+1)))) {
                        image.BeginInit(); image.CacheOption=BitmapCacheOption.OnLoad;
                        image.StreamSource=stream; image.EndInit(); image.Freeze();
                    }
                    pcPicture.Source=image;
                    pcPicture.Visibility=Visibility.Visible;
                    Show("本机快照 · "+(line.StartsWith("LOOK NA ")?"未稳定识别指定空环":
                        "水平、垂直偏差（px）及置信度（%） "+line.Substring(5,at-5)));
                } catch (Exception) { Show("相机快照无法解码。",true); }
                return;
            }
            if (line=="LIVE" && Active && pcStart==null) {
                pcDeadline=DateTime.UtcNow.AddMilliseconds(800).Ticks;
                return;
            }
            if (line=="READY" && pcStart!=null) {
                string request=pcStart;
                pcStart=null; pcDeadline=DateTime.UtcNow.AddMilliseconds(800).Ticks;
                if (!live() || !PcMode || !profile.BenchSynced || !Command(request)) { ResetSession(); return; }
                deadline=0; nextStep=0;
                Show("本机相机已就绪，主控核对起始姿态。");
                return;
            }
            if (PcMode && pending && id!=0 && Regex.IsMatch(line,
                @"^R [0-9]+ OBS [0-9]+ [0-9]+ [0-9]+ [0-6] [0-3] -?[0-9]+ -?[0-9]+ [01]\*[A-F0-9]{4}$")) {
                if (!Command(line)) Stop();
            }
        }

        private void ForwardWatch(Frame f)
        {
            if (pcWorker==null || f.Words.Length!=8) return;
            string query=String.Join(" ",f.Words);
            if (!Regex.IsMatch(query,@"^Q [0-9]{1,10} WATCH (aim|verify) process [1-3] [0-6] 1\*[A-F0-9]{4}$")) return;
            if (jointSession) {
                int value;
                if (!JointSettings() || !profile.BenchSynced ||
                    !Array.TrueForAll(actual,x=>int.TryParse(x,out value))) {
                    Stop(); jointInfo.Text="缺少三轴回读或标定已变化。"; return;
                }
                watchTicket=f.Word(1);
                query="POSE "+String.Join(" ",actual)+" "+query;
            }
            try { pcWorker.StandardInput.WriteLine(query); }
            catch (IOException) { Stop(); }
            catch (InvalidOperationException) { Stop(); }
        }

        private bool JointSettings()
        {
            return poses[1,0].Text=="4903" && poses[1,2].Text=="1364" &&
                profile["safe_lift"].Value==0 && profile["pixel_tol"].Value==1 &&
                profile["rotate_x100"].Value==619 && profile["rotate_y100"].Value==100 &&
                profile["reach_x100"].Value==-607 && profile["reach_y100"].Value==-4685 &&
                profile["adjust_limit"].Value==300;
        }

        private void ClosePc()
        {
            var p=pcWorker;
            pcWorker=null; pcStart=null; pcDeadline=0;
            if (p==null) return;
            try { if (!p.HasExited) p.Kill(); }
            catch (InvalidOperationException) { }
            catch (System.ComponentModel.Win32Exception) { }
            finally { p.Dispose(); }
        }
    }
}
