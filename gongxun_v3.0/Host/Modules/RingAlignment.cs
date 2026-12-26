using System;
using System.Windows;
using System.Windows.Controls;

namespace Gongxun.Host
{
    // 同一观察姿态的像面相似变换。只显示相对参考画面的变化，不把像素直接当成毫米。
    internal sealed class RingAlignment
    {
        internal readonly Point[] Points=new Point[3];
        internal int Count;
        private Point[] reference;
        private string calibration;
        private uint previous;
        private bool comparing;
        private readonly TextBlock hint=UI.Text("保持同一相机姿态，按环号 1、2、3 点中心。",13,UI.Accent);
        internal readonly WrapPanel Tools=new WrapPanel {Margin=new Thickness(0,2,0,6)};
        internal bool Collecting { get; private set; }

        internal RingAlignment(Func<bool> valid,Action paint)
        {
            Tools.Children.Add(UI.Button("取三环基准",()=>Begin(false,valid(),paint)));
            Tools.Children.Add(UI.Button("与基准比较",()=>Begin(true,valid(),paint)));
            hint.TextWrapping=TextWrapping.Wrap;
            Tools.Children.Add(hint);
        }

        private void Begin(bool compare,bool valid,Action paint)
        {
            if (!valid) {hint.Text="请先取夹爪画面。";return;}
            if (compare && reference==null) {hint.Text="先在尺量停车位记录基准。";return;}
            comparing=compare;
            Count=0;
            Collecting=true;
            hint.Text="请依次点 1、2、3 号环中心。重新取图取消本组。";
            paint();
        }

        internal void NewFrame()
        {
            Count=0;
            Collecting=false;
            hint.Text=reference==null?"同一画面可见三个环时，按环号 1、2、3 取基准。":"已有参考画面，保持相同三轴姿态再比较。";
        }

        internal void Add(Point p,string tag,uint frame)
        {
            if (!Collecting) return;
            if (comparing && (tag!=calibration || frame==previous)) {
                Collecting=false;
                hint.Text="需要同一相机配置的新帧。重启或改参后请重取基准。";
                return;
            }
            for(int i=0;i<Count;++i) if ((p-Points[i]).Length<10) {hint.Text="与已点位置太近，请重选。";return;}
            Points[Count++]=p;
            if (Count!=3) {hint.Text="请点 "+(Count+1)+" 号环中心。";return;}
            Collecting=false;
            if (!comparing) {
                reference=(Point[])Points.Clone();
                calibration=tag; previous=frame;
                hint.Text="基准帧 "+frame+" 已记录。重新取图后比较。";
                return;
            }
            double[] delta=Compare(reference,Points);
            hint.Text=String.Format("画面右移 {0:F1} / 下移 {1:F1} px   顺时针 {2:F2}°   尺度 {3:F3}   拟合残差 {4:F1} px。仅对照，不驱动车。",delta[0],delta[1],delta[2],delta[3],delta[4]);
        }

        internal static double[] Compare(Point[] a,Point[] b)
        {
            Vector ca=new Vector(), cb=new Vector();
            for (int i=0;i<3;++i) {ca+=(Vector)a[i]/3;cb+=(Vector)b[i]/3;}
            double length=0, dot=0, cross=0, sum=0;
            for (int i=0;i<3;++i) {
                Vector u=(Vector)a[i]-ca,v=(Vector)b[i]-cb;
                length+=u.LengthSquared; dot+=u*v; cross+=Vector.CrossProduct(u,v);
            }
            if (length<=0) throw new ArgumentException("基准环重合");
            double c=dot/length,s=cross/length;
            for (int i=0;i<3;++i) {
                Vector u=(Vector)a[i]-ca,v=(Vector)b[i]-cb;
                sum+=(new Vector(c*u.X-s*u.Y,s*u.X+c*u.Y)-v).LengthSquared;
            }
            return new[]{cb.X-ca.X,cb.Y-ca.Y,Math.Atan2(s,c)*180/Math.PI,Math.Sqrt(c*c+s*s),Math.Sqrt(sum/3)};
        }
    }
}
