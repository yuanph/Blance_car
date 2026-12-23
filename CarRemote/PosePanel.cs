using System;
using System.IO;
using System.Text;
using System.Globalization;
using System.Drawing;
using System.Windows.Forms;
using System.Collections.Generic;
namespace CarRemote {
    sealed class Position {
        public const double Tile=.8;
        public const string Header="utc,seq,board_ms,origin,flags,motor,ready,reject,gap,x_m,y_m,x_tile,y_tile,yaw_deg,missing,crc_bad";
        public const string MarkHeader="utc,board_ms,origin,x_m,y_m,x_tile,y_tile,yaw_deg,true_x_m,true_y_m,true_x_tile,true_y_tile,dx_m,dy_m,error_m,dx_tile,dy_tile,error_tile";
        public const string LineHeader=",state,distance_m,distance_tile,heading_deg,cruise_m_s,target_x_m,target_y_m,remaining_m,cross_m";
        public const string Extra=",control_m,total_m,control_tile,total_tile";
        public readonly bool Trial,Slow;
        // 圆弧模式由 LinePanel 在开始时设置。车端回传帧不区分模式，此时 Mm 是半径。
        public static volatile bool ArcMode;
        public readonly bool Arc;
        public readonly Route Route; // 走手画路线时非空，此时 Mm 是点数
        readonly double pathLeft,pathCross;
        double Side {get{return Mm>0?1:-1;}}
        double R {get{return Math.Abs(Mm)*.001;}}
        public readonly int State,Config,Mm;
        public int Heading {get{return (Config&511)-180;}}
        public double U {get{return Math.Cos(Heading*Math.PI/180);}}
        public double V {get{return Math.Sin(Heading*Math.PI/180);}}
        // 圆弧：按起始航向换算成“向前、向圆心”两个量。
        double Ahead {get{return X*U+Y*V;}}
        double Inward {get{return (Y*U-X*V)*Side;}}
        public double TargetX {get{return Route!=null?Route.EndX:Arc?R*U-R*Side*V:Mm*.001*U;}}
        public double TargetY {get{return Route!=null?Route.EndY:Arc?R*V+R*Side*U:Mm*.001*V;}}
        public double Remaining {get{return Route!=null?pathLeft:Arc?R*(Math.PI/2-Math.Atan2(Ahead,R-Inward)):Mm*.001-X*U-Y*V;}}
        public double Cross {get{return Route!=null?pathCross:Arc?Side*(R-Math.Sqrt(Ahead*Ahead+(Inward-R)*(Inward-R))):Y*U-X*V;}}
        // 计划路线上的点，k 从 0 到 1。
        public void Plan(double k,out double x,out double y){
            if(Route!=null){Route.At(k*Route.Length,out x,out y);return;}
            if(!Arc){x=TargetX*k;y=TargetY*k;return;}
            double a=k*Math.PI/2,f=R*Math.Sin(a),s=R*Side*(1-Math.Cos(a));
            x=f*U-s*V;y=f*V+s*U;
        }
        public bool Running {get{return State>=1 && State<=4;}}
        public readonly double X,Y,Yaw;
        string Target(){
            if(!Trial)return "";
            if(Mm==0)return ","+State+",,,,,,,,";
            double length=Route!=null?Route.Length:Mm*.001;
            return ","+Row(State,length,length/Tile,Heading,((Config>>9)+1)*.05,TargetX,TargetY,Remaining,Cross);
        }
        public readonly uint Ms;
        public readonly int Flags,Seq;
        public readonly string Time=DateTime.UtcNow.ToString("O");
        public int Origin {get{return Flags>>4;}}
        public bool Ready {get{return (Flags&2)!=0;}}
        public bool Gap {get{return (Flags&8)!=0;}}
        public Position(byte[] data,uint ms,int seq,int flags){
            Ms=ms;Flags=flags;Seq=seq;
            Trial=data[1]==0x61;
            Arc=Trial && ArcMode;
            if(Trial){
                X=Ready?BitConverter.ToInt16(data,8)*.001:double.NaN;
                Y=Ready?BitConverter.ToInt16(data,10)*.001:double.NaN;
                Mm=BitConverter.ToInt16(data,12);
                int packed=BitConverter.ToUInt16(data,14);
                Slow=(packed&2048)!=0;Config=packed&2047;State=packed>>12;
            }else{
            X=Ready?BitConverter.ToSingle(data,8):double.NaN;
            Y=Ready?BitConverter.ToSingle(data,12):double.NaN;
            }
            Yaw=Ready?BitConverter.ToInt16(data,16)*.01:double.NaN;
            var following=Trial?DrawnPath.Following:null;
            if(following!=null && following.Count==Mm && Ready){
                Route=following;Arc=false;
                if(Running || State==5)Route.Measure(X,Y,out pathLeft,out pathCross);
                else pathLeft=Route.Length;
            }
        }
        static string Row(params object[] values){
            return String.Join(",",Array.ConvertAll(values,x=>Convert.ToString(x,CultureInfo.InvariantCulture)));
        }
        public string Csv(int missing,int bad){
            return Row(Time,Seq,Ms,Origin,Flags,Flags&1,(Flags>>1)&1,(Flags>>2)&1,(Flags>>3)&1,
                X,Y,X/Tile,Y/Tile,Yaw,missing,bad)+Target();
        }
        // 实测点必须独立读自地面。记录估计减实测，保留正负号。
        public string Mark(double x,double y,out double distance){
            double dx=X-x,dy=Y-y;
            distance=Math.Sqrt(dx*dx+dy*dy);
            // 控制偏差为解算点到目标，综合偏差为实测点到目标，定位偏差仍为解算减实测。
            double a=TargetX,b=TargetY;
            double control=Math.Sqrt((X-a)*(X-a)+(Y-b)*(Y-b));
            double total=Math.Sqrt((x-a)*(x-a)+(y-b)*(y-b));
            return Row(Time,Ms,Origin,X,Y,X/Tile,Y/Tile,Yaw,x,y,x/Tile,y/Tile,
                dx,dy,distance,dx/Tile,dy/Tile,distance/Tile)+Target()+(Trial?","+Row(control,total,control/Tile,total/Tile):"");
        }
    }
    sealed class PosePanel:Panel {
        readonly List<Position> path=new List<Position>();
        readonly NumericUpDown tx=new NumericUpDown(),ty=new NumericUpDown();
        readonly Face zero=new Face(),freeze=new Face(),save=new Face();
        readonly ComboBox units=new ComboBox();
        Position last,held;
        const int Ox=182,Oy=202,Half=158; // 图上原点和半宽，像素
        List<double> strokeX,strokeY;      // 正在画的线，单位米
        Route saved;
        int cells=3;                       // 图的半宽是几格
        public bool Available {get{return held==null && until==DateTime.MinValue;}}
        string file,note="";
        bool stale=true,locked;
        DateTime until;
        public PosePanel(Action reset){
            BackColor=Color.White;DoubleBuffered=true;
            zero.Text="车端设原点";freeze.Text="锁存测点";save.Text="保存偏差";
            zero.SetBounds(14,435,156,34);freeze.SetBounds(180,435,168,34);
            save.SetBounds(228,512,120,33);
            foreach(Face f in new[]{zero,freeze,save}){
                f.ForeColor=Color.White;f.BackColor=Remote.Teal;Controls.Add(f);
            }
            units.DropDownStyle=ComboBoxStyle.DropDownList;units.Items.AddRange(new[]{"格","m"});
            units.SelectedIndex=0;units.SetBounds(14,515,75,30);Controls.Add(units);
            tx.SetBounds(46,478,123,26);ty.SetBounds(212,478,136,26);
            foreach(var t in new[]{tx,ty}){
                t.Minimum=-9999;t.Maximum=9999;t.DecimalPlaces=4;t.Increment=.01M;Controls.Add(t);
            }
            zero.Click+=(s,e)=>{until=DateTime.UtcNow.AddSeconds(3);note="等待车端确认原点";reset();Sync();};
            freeze.Click+=(s,e)=>{
                held=held==null?last:null;
                note=held==null?"已取消锁存":String.Format("锁存 ({0:F3}, {1:F3}) m  ·  请输入实测值",held.X,held.Y);
                Sync();
            };
            save.Click+=(s,e)=>{
                double scale=units.SelectedIndex==0?Position.Tile:1;
                double x=(double)tx.Value*scale,y=(double)ty.Value*scale,d;
                string row=held.Mark(x,y,out d);
                try{
                    File.AppendAllText(file,(File.Exists(file)?"":Position.MarkHeader+(held.Trial?Position.LineHeader+Position.Extra:"")+Environment.NewLine)+row+Environment.NewLine,new UTF8Encoding(true));
                    note=String.Format("已存 ΔX {0:F3}   ΔY {1:F3} m\n平面偏差 {2:F3} m  /  {3:F4} 格",held.X-x,held.Y-y,d,d/Position.Tile);
                    held=null;
                }catch(Exception ex){note="写入失败 "+ex.Message;}
                Sync();
            };
            Sync();
        }
        void Sync(){
            bool pending=until>DateTime.UtcNow;
            zero.Enabled=locked && !pending && held==null && !stale && last!=null && last.Ready;
            freeze.Enabled=locked && (held!=null || (zero.Enabled && !last.Gap && (!last.Trial || last.State==5)));
            freeze.Text=held==null?"锁存测点":"取消锁存";
            save.Enabled=tx.Enabled=ty.Enabled=units.Enabled=locked && held!=null;
            Invalidate();
        }
        public void SetLocked(bool value){if(value!=locked){locked=value;Sync();}}
        public void ClearData(){last=held=null;path.Clear();until=DateTime.MinValue;note="";stale=true;Sync();}
        float Px(double y){return Ox-(float)(y/Position.Tile)*Half/cells;}
        float Py(double x){return Oy-(float)(x/Position.Tile)*Half/cells;}
        void AddStroke(Point m){
            double px=Math.Max(Ox-Half,Math.Min(Ox+Half,m.X)),py=Math.Max(Oy-Half,Math.Min(Oy+Half,m.Y));
            strokeX.Add((Oy-py)*cells*Position.Tile/Half);strokeY.Add((Ox-px)*cells*Position.Tile/Half);
        }
        internal void BeginStroke(Point m){
            if(!DrawnPath.Enabled || Math.Abs(m.X-Ox)>Half || Math.Abs(m.Y-Oy)>Half)return;
            if(!DrawnPath.Editable){note="现在不能画：请锁定遥控，等车停下";Invalidate();return;}
            if((m.X-Ox)*(m.X-Ox)+(m.Y-Oy)*(m.Y-Oy)>18*18){note="请从中心红点按住鼠标开始画";Invalidate();return;}
            strokeX=new List<double>();strokeY=new List<double>();Capture=true;
            DrawnPath.Current=null;note="画到终点后松开鼠标";Invalidate();
        }
        internal void MoveStroke(Point m){
            if(strokeX==null)return;
            AddStroke(m);Invalidate();
        }
        internal void EndStroke(Point m){
            if(strokeX==null)return;
            AddStroke(m);
            var sx=strokeX;var sy=strokeY;strokeX=strokeY=null;Capture=false;
            string text;
            DrawnPath.Current=Route.Build(sx,sy,out text);note=text;Invalidate();
        }
        protected override void OnMouseDown(MouseEventArgs e){base.OnMouseDown(e);if(e.Button==MouseButtons.Left)BeginStroke(e.Location);}
        protected override void OnMouseMove(MouseEventArgs e){base.OnMouseMove(e);MoveStroke(e.Location);}
        protected override void OnMouseUp(MouseEventArgs e){base.OnMouseUp(e);if(e.Button==MouseButtons.Left)EndStroke(e.Location);}
        // 开始走一条新路线时，在记录目录里另存一份路线点，便于事后对照。
        void SaveRoute(Route r,string markFile){
            if(r==saved || String.IsNullOrEmpty(markFile))return;
            saved=r;
            try{
                var s=new StringBuilder("x_m,y_m"+Environment.NewLine);
                for(int i=0;i<r.Count;i++)
                    s.AppendLine(r.X(i).ToString("F2",CultureInfo.InvariantCulture)+","+r.Y(i).ToString("F2",CultureInfo.InvariantCulture));
                string name=Path.GetFileName(markFile).Replace("line_marks_","path_"+DateTime.Now.ToString("HHmmss")+"_");
                File.WriteAllText(Path.Combine(Path.GetDirectoryName(markFile),name),s.ToString(),new UTF8Encoding(true));
            }catch(Exception ex){note="路线记录写入失败 "+ex.Message;}
        }
        public void UpdatePoints(Position[] points,bool alarm,string markFile){
            stale=alarm;file=markFile;
            foreach(var v in points){
                if(last!=null && (last.Trial!=v.Trial || last.Origin!=v.Origin || v.Ms<last.Ms)){
                    ClearData();stale=alarm;note="坐标系已更新";
                }
                if(v.Ready){
                    if(path.Count>=18000)path.RemoveRange(0,1000);
                    path.Add(v);
                }
                last=v;
                if(v.Route!=null && v.Running)SaveRoute(v.Route,markFile);
            }
            if(until!=DateTime.MinValue && until<=DateTime.UtcNow){until=DateTime.MinValue;note="未确认原点，请重试";}
            Sync();
        }
        protected override void OnPaint(PaintEventArgs e){
            var g=e.Graphics;
            g.SmoothingMode=System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
            Action<string,int,int> text=(s,x,y)=>g.DrawString(s,Font,Brushes.DarkSlateGray,x,y);
            text("轮轴中心   /   每格 0.800 m     ↑ +X   ← +Y",12,10);
            const int o=Ox,h=Oy;
            Route drawn=DrawnPath.Enabled?DrawnPath.Current:null;
            int n=3;
            foreach(var v in path)n=Math.Max(n,(int)Math.Ceiling(Math.Max(Math.Abs(v.X),Math.Abs(v.Y))/Position.Tile+.15));
            bool goal=last!=null && last.Trial && last.Mm!=0 && last.State>=1 && last.State<=5;
            if(goal && last.Route==null)n=Math.Max(n,(int)Math.Ceiling(Math.Abs(last.Mm)/800.0+.15));
            if(drawn!=null)for(int i=0;i<drawn.Count;i++)
                n=Math.Max(n,(int)Math.Ceiling(Math.Max(Math.Abs(drawn.X(i)),Math.Abs(drawn.Y(i)))/Position.Tile));
            // 画线过程中不改变比例。
            if(strokeX==null)cells=n;else n=cells;
            float scale=158f/n;
            for(int i=-n;i<=n;i++){
                float a=i*scale;
                g.DrawLine(Pens.Gainsboro,o+a,h-158,o+a,h+158);
                g.DrawLine(Pens.Gainsboro,o-158,h+a,o+158,h+a);
            }
            g.DrawLine(Pens.SlateGray,o,h-158,o,h+158);g.DrawLine(Pens.SlateGray,o-158,h,o+158,h);
            g.FillEllipse(Brushes.OrangeRed,o-4,h-4,8,8);
            if(DrawnPath.Enabled && DrawnPath.Editable)g.DrawEllipse(Pens.OrangeRed,o-18,h-18,36,36);
            if(strokeX!=null && strokeX.Count>1){
                var line=new PointF[strokeX.Count];
                for(int i=0;i<line.Length;i++)line[i]=new PointF(Px(strokeY[i]),Py(strokeX[i]));
                g.DrawLines(Pens.DarkOrange,line);
            }
            if(drawn!=null){
                var line=new PointF[drawn.Count];
                for(int i=0;i<line.Length;i++)line[i]=new PointF(Px(drawn.Y(i)),Py(drawn.X(i)));
                using(var pen=new Pen(Color.DarkOrange,2))g.DrawLines(pen,line);
                var end=line[line.Length-1];g.DrawEllipse(Pens.DarkOrange,end.X-6,end.Y-6,12,12);
            }else if(goal && strokeX==null){
                var plan=new PointF[last.Route==null?25:128];
                for(int i=0;i<plan.Length;i++){
                    double px,py;last.Plan(i/(plan.Length-1.0),out px,out py);
                    plan[i]=new PointF(o-(float)(py/Position.Tile)*scale,h-(float)(px/Position.Tile)*scale);
                }
                g.DrawLines(Pens.DarkOrange,plan);
                float gx=plan[plan.Length-1].X,gy=plan[plan.Length-1].Y;
                g.DrawEllipse(Pens.DarkOrange,gx-6,gy-6,12,12);
            }
            Position prev=null;PointF pt=new PointF();
            using(var pen=new Pen(Remote.Teal,2)){
                foreach(var v in path){
                    var next=new PointF(o-(float)(v.Y/Position.Tile)*scale,h-(float)(v.X/Position.Tile)*scale);
                    if(prev!=null && v.Ms-prev.Ms<=100 && prev.Gap==v.Gap)g.DrawLine(pen,pt,next);
                    prev=v;pt=next;
                }
            }
            if(prev!=null){
                double a=prev.Yaw*Math.PI/180;
                g.FillEllipse(Brushes.DarkBlue,pt.X-4,pt.Y-4,8,8);
                g.DrawLine(Pens.DarkBlue,pt.X,pt.Y,pt.X-14*(float)Math.Sin(a),pt.Y-14*(float)Math.Cos(a));
                text(String.Format("X {0:F3} m     Y {1:F3} m     θ {2:F2}°",prev.X,prev.Y,prev.Yaw),12,366);
                text(String.Format("X {0:F4} 格     Y {1:F4} 格",prev.X/.8,prev.Y/.8),12,387);
            }
            text(stale?"数据过期":last==null || !last.Ready?"等待上电静止校准":last.Gap?"采样中断，请重新设原点":!locked?"锁定遥控后可测偏差":
                (last.Flags&4)!=0?"本次舍弃轮式航向":"原点 "+last.Origin+"    实测值取轮轴中心",12,409);
            text("X",19,480);text("Y",188,480);text("实测单位",97,518);
            text(note,12,551);
            text(last!=null && last.Trial?"估计 − 实测   /   Logs · line_marks_*.csv":"估计 − 实测    /    Logs · marks_*.csv",12,594);
        }
    }
}
