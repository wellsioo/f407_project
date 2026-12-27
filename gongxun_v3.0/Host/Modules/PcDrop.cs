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
        private readonly Image pcPicture=new Image { Width=320, Height=240, Visibility=Visibility.Collapsed };
        private bool PcMode { get { return pcMode.IsChecked==true; } }
        private Process pcWorker;
        private string pcStart;
        private long pcDeadline;

        private void SetupPcDrop(Panel controls)
        {
            selectors.Children.Add(pcMode);
            selectors.Children.Add(UI.Button("本机取图 · 只读",()=> {
                if (!Active && pcWorker==null && method.SelectedIndex==0) StartPc(null);
                else Show("请在加工放置逐环纠偏页，结束作业后取图。",true);
            }));
            controls.Children.Add(pcPicture);
            pcMode.Checked+=delegate {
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
                slot.IsEnabled=true;
                ready.IsChecked=false;
                if (method.SelectedIndex==0) RefreshMode();
                Update();
            };
        }

        private void StartPc(string request)
        {
            string script=Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"Pi","pc_drop.py");
            if (!File.Exists(script)) { Show("缺少 Pi/pc_drop.py，请从工程目录启动上位机。",true);return; }
            pcPicture.Visibility=Visibility.Collapsed;
            var p=new Process();
            p.StartInfo=new ProcessStartInfo("python","-B -u \""+script+"\" --ring "+(ring.SelectedIndex+1)+
                " --color "+(color.SelectedIndex+1)+(request==null?" --look":"")) {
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
            if (line==null || line.StartsWith("FAIL ")) {
                Stop();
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
            try { pcWorker.StandardInput.WriteLine(query); }
            catch (IOException) { Stop(); }
            catch (InvalidOperationException) { Stop(); }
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
