using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal static class TransferGuideTests
    {
        internal static void Run()
        {
            var profile=new RaceProfile();
            var commands=new List<string>();
            bool online=false;
            var page=new ProcessDropPage(command=>{commands.Add(command);return true;},()=>online,profile);
            var next=Button(page,"下一槽");
            var bring=Button(page,"按任务码带入本槽");
            var slot=Find<ComboBox>(page.View,box=>(string)box.Tag=="dropSlot");
            var ring=Find<ComboBox>(page.View,box=>(string)box.Tag=="dropRing");
            var pulse=Find<TextBox>(page.View,box=>(string)box.Tag=="dropPose01");
            string code="invalid";
            page.TaskCode=()=>code;
            pulse.Text="-987";
            Click(next);
            Check(slot.SelectedIndex==0 && ring.SelectedIndex==1 && pulse.Text=="-987",
                "invalid code preserves current slot, ring and edited pose");
            code=null;
            Click(next);
            Check(slot.SelectedIndex==0 && pulse.Text=="-987","unavailable code also preserves selection and pose");
            code="156+123+516+231";
            Click(next);
            Check(slot.SelectedIndex==1 && ring.SelectedIndex==1 && commands.Count==0,
                "valid code advances one slot and only loads targets");

            page.SelectMethod(5);
            var batch=Find<ComboBox>(page.View,box=>(string)box.SelectedItem=="第 2 批");
            batch.SelectedIndex=0;
            pulse.Text="-986";
            Click(next);
            Click(bring);
            Check(slot.SelectedIndex==1 && pulse.Text=="-986","wrong batch preserves selection and pose");

            page.SelectMethod(0);
            page.Tick(0);
            var begin=Button(page,"核对起始姿态");
            var observe=Button(page,"只看目标 15 s");
            Check(!begin.IsEnabled && !observe.IsEnabled && page.GuideText.Contains("串口"),"disconnected guide");
            online=true;
            page.Tick(10);
            Check(!observe.IsEnabled && page.GuideText.Contains("临时应用示教"),"unsynchronized guide");
            profile.BenchHash=profile.Hash;
            page.Tick(20);
            Check(!begin.IsEnabled && observe.IsEnabled && page.GuideText.Contains("勾选"),"operator check guide");
            Click(observe);
            Check(commands.Single().StartsWith("sight ") && !begin.IsEnabled &&
                page.GuideText.Contains("只读观察中"),"read-only observation is distinct from execution");
            page.Stop();
            Check(commands.Last()=="stop" && !page.Active,"observation uses its existing stop route");
            Console.WriteLine("PASS transfer guide: atomic task selection, readiness and read-only observation");
        }

        private static Button Button(ProcessDropPage page,string name)
        {
            return Find<Button>(page.View,button=>(string)button.Content==name);
        }

        private static T Find<T>(DependencyObject parent,Func<T,bool> match) where T:DependencyObject
        {
            var current=parent as T;
            if (current!=null && match(current)) return current;
            foreach (var child in LogicalTreeHelper.GetChildren(parent).OfType<DependencyObject>()) {
                var found=Find(child,match);
                if (found!=null) return found;
            }
            return null;
        }

        private static void Click(Button button)
        {
            Check(button.IsEnabled,"button enabled: "+button.Content);
            button.RaiseEvent(new RoutedEventArgs(System.Windows.Controls.Button.ClickEvent));
        }

        private static void Check(bool condition,string message)
        {
            if (!condition) throw new InvalidOperationException("Transfer guide: "+message);
        }
    }
}
