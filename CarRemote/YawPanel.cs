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
            string state=stale?L.T("信号中断","Signal lost"):p==null?L.T("等待回传","Waiting"):p.State=="REJECT"?L.T("差异过大 · 仅预测","Mismatch · predict only"):
                p.State=="IMU_INVALID"?L.T("IMU 无效","IMU invalid"):p.State=="CALIBRATING"?L.T("等待初始校准","Calibrating"):
                p.State=="ORIGIN"?L.T("建立相对零点","Setting zero"):p.State=="TURN"?L.T("转弯 · 冻结零偏","Turning · bias frozen"):
                p.State=="NO_COUNTS"?L.T("两轮无增量","Wheels still"):L.T("融合更新","Fusing");
            TextAt(g,state,17,15,215,16,stale||(p!=null && p.State=="REJECT")?Color.Firebrick:Ink,true);
            TextAt(g,L.T("融合航向","Fused heading"),17,66,140,14,Muted);
            TextAt(g,ready?Num(p.Yaw,"°",2):"—",15,91,185,27,Fusion,true);
            TextAt(g,p!=null&&!p.Raw?L.T("剩余零偏","Remaining bias"):L.T("估计零偏","Estimated bias"),190,66,155,14,Muted);
            TextAt(g,ready?Num(p.Bias," °/s"):"—",188,94,166,20,Ink,true);
            TextAt(g,ready?Num(p.Wheel,"°",2):"—",16,138,158,18,Wheel,true);
            TextAt(g,ready?Num(p.Gyro,"°",2):"—",189,138,160,18,Gyro,true);
            TextAt(g,L.T("轮式","Wheels"),17,170,65,13,Wheel,true);
            TextAt(g,L.T("融合","Fused"),100,170,60,13,Fusion,true);
            TextAt(g,p!=null&&!p.Raw?L.T("车端 Yaw","Car yaw"):L.T("陀螺积分","Gyro integral"),190,170,134,13,Gyro,true);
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
            }else TextAt(g,L.T("完整 2 Hz 或航向 25 Hz 可用","Needs Full 2 Hz or Heading 25 Hz"),68,262,270,14,Muted);
            TextAt(g,L.T("最近 100 帧（°）    ·    本段拒绝轮式更新 ","Last 100 frames (°)  ·  wheel updates rejected: ")+rejects+L.T(" 次",""),18,359,330,12,Muted);
            string[] names=L.En?new[]{"Wheel rate","Gyro rate","Wheel − predicted","Kalman gain  angle / bias","Angle std. deviation","Sample interval"}:
                new[]{"轮式角速度","区间陀螺角速度","轮式 − 预测","卡尔曼增益  角度 / 零偏","估计角度标准差","采样间隔"};
            string[] values=step?new[]{Num(p.WheelRate," °/s"),Num(p.Rate," °/s"),Num(p.Innovation,"°"),
                Num(p.K,"")+"  /  "+Num(p.Kb,""),Num(Math.Sqrt(p.P),"°"),Num(p.Dt*1000," ms",0)}:null;
            for(int i=0;i<names.Length;i++){
                TextAt(g,names[i],17,389+29*i,167,13,Muted);
                TextAt(g,step?values[i]:"—",181,389+29*i,166,14,Ink,true,true);
            }
            TextAt(g,L.T("轮距 160 mm    ·    轮半径 32 mm","Track 160 mm  ·  wheel radius 32 mm"),17,570,330,13,Ink,true);
            TextAt(g,L.T("仅监测，不改变电机控制    /    Logs  ·  yaw_*.csv","Monitor only  /  Logs · yaw_*.csv"),17,593,340,12,Muted);
        }
    }
}
