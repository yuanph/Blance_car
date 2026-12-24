using System;
using System.Drawing;
using System.Collections.Generic;
using System.Windows.Forms;
using System.Globalization;

namespace CarRemote {
    sealed class PitchPoint {
        public const string Header="utc,seq,board_ms,flags,motor_enabled,imu_valid,ready,selected,adaptive_high_R,compensating,limit,target_deg,A_deg,B_deg,C_deg,D_deg,B_minus_A,C_minus_A,D_minus_A,feedback_deg,target_minus_feedback,missing,crc_bad";
        public readonly int Seq,Flags,Active;
        public readonly uint Ms;
        public readonly double[] Angles=new double[4];
        public readonly double Target;
        public bool On {get{return (Flags&1)!=0;}}
        public bool Valid {get{return (Flags&2)!=0;}}
        public bool Ready {get{return (Flags&16)!=0;}}
        public char Name {get{return (char)('A'+Active);}}
        public PitchPoint(byte[] bytes,uint ms,int seq,int flags){
            Seq=seq;Ms=ms;Flags=flags;Active=(flags>>2)&3;
            for(int i=0;i<4;i++)Angles[i]=Angle(bytes,8+i*2);
            Target=On?Angle(bytes,16):Double.NaN;
        }
        static double Angle(byte[] bytes,int at){
            short n=BitConverter.ToInt16(bytes,at);
            return n==short.MinValue?Double.NaN:n/100.0;
        }
        public string Status(){
            return L.T("俯仰对比    ","Pitch compare    ")+(On?L.T("电机运行","motors on"):L.T("电机关闭","motors off"))+L.T("    反馈源 ","    source ")+Name+
                (!Valid?L.T("    IMU 无效","    IMU invalid"):!Ready?L.T("    预热中","    warming up"):(Flags&128)!=0?L.T("    控制限幅","    output limited"):L.T("    正常","    OK"));
        }
        public string Csv(int missing,int bad){
            double a=Angles[0],v=Angles[Active];
            object[] values={DateTime.UtcNow.ToString("O"),Seq,Ms,Flags,Flags&1,(Flags>>1)&1,(Flags>>4)&1,Name,
                (Flags>>5)&1,(Flags>>6)&1,(Flags>>7)&1,Target,a,Angles[1],Angles[2],Angles[3],
                Angles[1]-a,Angles[2]-a,Angles[3]-a,v,Target-v,missing,bad};
            return String.Join(",",Array.ConvertAll(values,x=>x is double?((double)x).ToString("0.00",CultureInfo.InvariantCulture):x.ToString()));
        }
    }
    sealed class PitchPanel:Panel {
        static readonly Color Ink=Color.FromArgb(21,43,60),Muted=Color.FromArgb(73,98,117);
        static readonly Color[] Colors={Color.FromArgb(44,90,180),Color.FromArgb(184,83,6),Remote.Teal,Color.FromArgb(145,63,180)};
        static readonly string[] Names={"A   互补滤波","B   卡尔曼","C   自适应卡尔曼","D   轮速补偿 + 自适应"};
        static readonly string[] EnglishNames={"A   Complementary","B   Kalman","C   Adaptive Kalman","D   Wheel comp. + adaptive"};
        readonly List<PitchPoint> points=new List<PitchPoint>();
        public readonly Face[] Choices=new Face[4];
        public PitchPoint Last;
        public bool Stale;
        public int Pending=-1;
        public string Notice="";
        public PitchPanel(Action<int> select){
            DoubleBuffered=true;BackColor=Color.White;
            for(int i=0;i<4;i++){
                int n=i;
                var b=Choices[i]=new Face{Text=((char)('A'+i)).ToString(),BackColor=Color.FromArgb(232,241,248),
                  ForeColor=Colors[i],Bounds=new Rectangle(16+i*84,517,78,38),Enabled=false,
                  Font=new Font("Microsoft YaHei UI",16,FontStyle.Bold,GraphicsUnit.Pixel)};
                b.Click+=(s,e)=>select(n);Controls.Add(b);
            }
        }
        public void UpdatePoints(PitchPoint[] data,bool stale){
            Stale=stale;
            foreach(var x in data){
                if(Last!=null && (unchecked(x.Ms-Last.Ms)>200 || x.Active!=Last.Active))points.Clear();
                points.Add(x); Last=x;
                if(points.Count>125)points.RemoveAt(0);
                if(Pending==x.Active){Notice=L.T("车端已确认反馈源 ","Car confirmed source ")+x.Name;Pending=-1;}
            }
            Invalidate();
        }
        public void ClearData(){
            points.Clear();Last=null;Pending=-1;Notice="";Stale=false;Invalidate();
        }
        public void EnableSelect(bool unlocked){
            for(int i=0;i<4;i++){
                bool active=Last!=null && Last.Active==i && !Stale;
                Choices[i].Enabled=unlocked && !Stale && Last!=null && Last.Valid && !Last.On &&
                    (i==0||Last.Ready) && !active && Pending<0;
                if(Choices[i].Lit!=active){Choices[i].Lit=active; Choices[i].Invalidate();}
            }
        }
        static void Put(Graphics g,string text,int x,int y,int w,int size,Color color,bool bold=false,bool right=false){
            using(var f=new Font("Microsoft YaHei UI",size,bold?FontStyle.Bold:FontStyle.Regular,GraphicsUnit.Pixel))
                TextRenderer.DrawText(g,text,f,new Rectangle(x,y,w,size+11),color,
                  TextFormatFlags.NoPadding|TextFormatFlags.SingleLine|TextFormatFlags.VerticalCenter|
                  TextFormatFlags.EndEllipsis|(right?TextFormatFlags.Right:TextFormatFlags.Left));
        }
        static string Deg(double x){return Double.IsNaN(x)?"—":x.ToString("0.00")+"°";}
        protected override void OnPaint(PaintEventArgs e){
            base.OnPaint(e);var g=e.Graphics;
            var v=Stale?null:Last;
            bool ok=v!=null && v.Valid;
            Put(g,L.T("Pitch   /   俯仰角","Pitch angle"),16,12,190,19,Ink,true);
            Put(g,Stale?L.T("数据中断","No data"):v==null?L.T("等待回传","Waiting"):!ok?L.T("IMU 无效","IMU invalid"):v.On?L.T("控制中 · ","Driving · ")+v.Name:L.T("待机 · ","Standby · ")+v.Name,190,14,157,15,ok?Remote.Teal:Color.Firebrick,true,true);
            Put(g,L.T("估计方法","Method"),16,58,147,13,Muted);
            Put(g,L.T("角度","Angle"),170,58,83,13,Muted,false,true);
            Put(g,L.T("相对 A","vs A"),256,58,90,13,Muted,false,true);
            for(int i=0;i<4;i++){
                int y=87+i*37;
                Put(g,L.T(Names[i],EnglishNames[i]),16,y,172,14,Colors[i],true);
                Put(g,ok?Deg(v.Angles[i]):"—",170,y,83,15,Ink,true,true);
                Put(g,i==0||!ok?"—":Deg(v.Angles[i]-v.Angles[0]),256,y,90,14,Muted,false,true);
            }
            Put(g,L.T("最近 5 秒  /  °","Last 5 s  /  °"),16,239,150,13,Muted);
            Put(g,L.T("目标  ","Target  ")+(ok?Deg(v.Target):"—"),172,239,175,14,Ink,true,true);
            using(var b=new SolidBrush(Color.FromArgb(244,248,251)))g.FillRectangle(b,16,273,332,144);
            if(points.Count>=2 && v!=null){
                double lo=180,hi=-180;
                foreach(var p in points)if(p.Valid)foreach(double a in p.Angles)
                    if(!Double.IsNaN(a)){lo=Math.Min(lo,a);hi=Math.Max(hi,a);}
                if(hi>=lo){
                    double span=Math.Max(.2,hi-lo);
                    Func<double,float> y=a=>(float)(404-(a-lo)*118/span);
                    Func<uint,float> x=t=>343-unchecked(v.Ms-t)*.054f;
                    Put(g,(lo+span).ToString("F1"),18,274,52,11,Muted);
                    Put(g,lo.ToString("F1"),18,390,52,11,Muted);
                    g.SmoothingMode=System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
                    for(int k=0;k<4;k++)using(var pen=new Pen(Colors[k],1.8f))
                        for(int j=1;j<points.Count;j++){
                            var u=points[j-1];var t=points[j];
                            if(!u.Valid||!t.Valid||unchecked(t.Ms-u.Ms)>70 || x(u.Ms)<69 ||
                              Double.IsNaN(u.Angles[k]+t.Angles[k]))continue;
                            g.DrawLine(pen,x(u.Ms),y(u.Angles[k]),x(t.Ms),y(t.Angles[k]));
                        }
                }
            }
            Put(g,ok?((v.Flags&32)!=0?L.T("C / D  降低观测权重","C / D  low weight"):L.T("C / D  常规权重","C / D  normal weight"))+"     "+((v.Flags&64)!=0?L.T("D  补偿中","D  compensating"):L.T("D  未补偿","D  not compensating")):L.T("四路同步记录到 Logs / pitch_*.csv","All four are saved to Logs / pitch_*.csv"),16,425,334,13,Muted);
            Put(g,L.T("选择平衡反馈源","Balance source"),16,474,223,16,Ink,true);
            Put(g,L.T("车端确认生效","Car must confirm"),197,475,149,12,Muted,false,true);
            Put(g,Stale?L.T("等待新数据","Waiting for data"):v!=null&&v.On?L.T("请先用车身按键关闭电机","Turn the motors off with the car key"):Pending>=0?L.T("等待车端确认…","Waiting for the car…"):Notice!=""?Notice:L.T("停机并锁定遥控后可切换","Switch with motors off and remote locked"),16,563,336,13,Ink,true);
            Put(g,L.T("上电默认 C  ·  启用遥控不会开启电机","Power-on default C · remote does not start motors"),16,590,330,12,Muted);
        }
    }
}
