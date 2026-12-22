using System;
using System.Collections.Generic;
using System.Drawing;
using System.Windows.Forms;

namespace CarRemote
{
    sealed class YawPanel : Panel
    {
        static readonly Color Ink=Color.FromArgb(21,43,60),Muted=Color.FromArgb(77,100,119),
            Wheel=Color.FromArgb(189,96,16),Gyro=Color.FromArgb(68,93,200),Fusion=Remote.Teal;
        readonly List<YawPoint> trail=new List<YawPoint>();
        YawPoint p;
        bool stale;
        int rejects;
        public YawPanel() {DoubleBuffered=true;BackColor=Color.White;}
        public void ShowPoint(YawPoint next,bool expired)
        {
            if(p==next && stale==expired) return;
            if(p==null || next==null || p.Segment!=next.Segment || p.Raw!=next.Raw) {trail.Clear();rejects=0;}
            if(next!=null && next!=p && next.Segment>0){
                if(next.State=="REJECT") rejects++;
                trail.Add(next);
                if(trail.Count>100) trail.RemoveAt(0);
            }
            p=next; stale=expired; Invalidate();
        }
        static void TextAt(Graphics g,string s,int x,int y,int w,int size,Color color,bool bold=false,bool right=false)
        {
            using(var f=new Font("Microsoft YaHei UI",size,bold?FontStyle.Bold:FontStyle.Regular,GraphicsUnit.Pixel))
                TextRenderer.DrawText(g,s,f,new Rectangle(x,y,w,size+12),color,
                    TextFormatFlags.SingleLine|TextFormatFlags.VerticalCenter|TextFormatFlags.NoPadding|
                    TextFormatFlags.EndEllipsis|(right?TextFormatFlags.Right:TextFormatFlags.Left));
        }
        static string Num(double n,string unit,int digits=3)
        {
            return Double.IsNaN(n)?"—":n.ToString("F"+digits)+unit;
        }
        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g=e.Graphics;
            bool ready=p!=null && p.Segment>0 && !stale;
            bool step=ready && p.Dt>0;
            string state=stale?"信号中断":p==null?"等待回传":p.State=="REJECT"?"差异过大 · 仅预测":
                p.State=="IMU_INVALID"?"IMU 无效":p.State=="CALIBRATING"?"等待初始校准":
                p.State=="ORIGIN"?"建立相对零点":p.State=="TURN"?"转弯 · 冻结零偏":
                p.State=="NO_COUNTS"?"两轮无增量":"融合更新";
            TextAt(g,state,17,15,215,16,stale||state.Contains("差异")?Color.Firebrick:Ink,true);
            TextAt(g,"融合航向",17,66,140,14,Muted);
            TextAt(g,ready?Num(p.Yaw,"°",2):"—",15,91,185,27,Fusion,true);
            TextAt(g,p!=null&&!p.Raw?"剩余零偏":"估计零偏",190,66,155,14,Muted);
            TextAt(g,ready?Num(p.Bias," °/s"):"—",188,94,166,20,Ink,true);
            TextAt(g,ready?Num(p.Wheel,"°",2):"—",16,138,158,18,Wheel,true);
            TextAt(g,ready?Num(p.Gyro,"°",2):"—",189,138,160,18,Gyro,true);
            TextAt(g,"轮式",17,170,65,13,Wheel,true);
            TextAt(g,"融合",100,170,60,13,Fusion,true);
            TextAt(g,p!=null&&!p.Raw?"车端 Yaw":"陀螺积分",190,170,134,13,Gyro,true);
            var box=new Rectangle(17,202,330,153);
            using(var brush=new SolidBrush(Color.FromArgb(244,248,250)))g.FillRectangle(brush,box);
            for(int i=1;i<4;i++)g.DrawLine(Pens.Gainsboro,17,202+i*38,347,202+i*38);
            if(trail.Count>1 && ready){
                double lo=Double.MaxValue,hi=Double.MinValue;
                foreach(var a in trail){
                    hi=Math.Max(hi,Math.Max(a.Yaw,Math.Max(a.Wheel,a.Gyro)));
                    lo=Math.Min(lo,Math.Min(a.Yaw,Math.Min(a.Wheel,a.Gyro)));
                }
                double range=Math.Max(.1,hi-lo);
                g.SmoothingMode=System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
                foreach(var col in new[]{Wheel,Gyro,Fusion}){
                    PointF[] line=new PointF[trail.Count];
                    for(int i=0;i<line.Length;i++){
                        var a=trail[i];
                        double y=col==Wheel?a.Wheel:col==Gyro?a.Gyro:a.Yaw;
                        line[i]=new PointF(84+260f*i/(line.Length-1),345-(float)((y-lo)/range*133));
                    }
                    using(var pen=new Pen(col,2)) g.DrawLines(pen,line);
                }
                TextAt(g,Num(lo+range,"",2),20,201,62,11,Muted);
                TextAt(g,Num(lo,"",2),20,331,62,11,Muted);
            }else TextAt(g,"完整 2 Hz 或航向 25 Hz 可用",68,262,270,14,Muted);
            TextAt(g,"最近 100 帧（°）    ·    本段拒绝轮式更新 "+rejects+" 次",18,359,330,12,Muted);
            string[] names={"轮式角速度","区间陀螺角速度","轮式 − 预测","卡尔曼增益  角度 / 零偏","估计角度标准差","采样间隔"};
            string[] values=step?new[]{Num(p.WheelRate," °/s"),Num(p.Rate," °/s"),Num(p.Innovation,"°"),
                Num(p.K,"")+"  /  "+Num(p.Kb,""),Num(Math.Sqrt(p.P),"°"),Num(p.Dt*1000," ms",0)}:null;
            for(int i=0;i<names.Length;i++){
                TextAt(g,names[i],17,389+29*i,167,13,Muted);
                TextAt(g,step?values[i]:"—",181,389+29*i,166,14,Ink,true,true);
            }
            TextAt(g,"轮距 160 mm    ·    轮半径 32 mm",17,570,330,13,Ink,true);
            TextAt(g,"仅监测，不改变电机控制    /    Logs  ·  yaw_*.csv",17,593,340,12,Muted);
        }
    }
}
