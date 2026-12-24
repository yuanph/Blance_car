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
        bool big;                          // 主页的大地图；否则是高级页带实测按钮的小地图
        public RouteRecorder Recording;    // 录制中时画出已经记下的路线
        // 原点在图上的位置，以及绘图区的半宽、半高，单位像素。
        int Ox {get{return big?Width/2:182;}}
        int Oy {get{return big?36+HalfH:202;}}
        int HalfW {get{return big?Width/2-14:158;}}
        int HalfH {get{return big?(Height-36-62)/2:158;}}
        float CellPixels {get{return (float)HalfH/cells;}}  // 一格多少像素
        List<double> strokeX,strokeY;      // 正在画的线，单位米
        Route saved;
        int cells=3;                       // 图的半高是几格
        public bool Available {get{return held==null && until==DateTime.MinValue;}}
        string file;
        Func<string> note;
        bool stale=true,locked;
        DateTime until;
        public bool Big {get{return big;}set{big=value;Arrange();Sync();}}
        public void Retranslate(){
            zero.Text=big?L.T("把起点设到车现在的位置","Set start point at the car"):L.T("车端设原点","Set origin");
            save.Text=L.T("保存偏差","Save error");
            units.Items[0]=L.T("格","tile");
            Sync();
        }
        void Arrange(){
            if(big)zero.SetBounds(Width-242,Height-50,230,36);
            else zero.SetBounds(14,435,156,34);
            if(big)zero.BackColor=Remote.Teal;
            foreach(var c in new Control[]{freeze,save,units,tx,ty})c.Visible=!big;
            Retranslate();
        }
        public PosePanel(Action reset){
            BackColor=Color.White;DoubleBuffered=true;
            freeze.SetBounds(180,435,168,34);
            save.SetBounds(228,512,120,33);
            foreach(Face f in new[]{zero,freeze,save}){
                f.ForeColor=Color.White;f.BackColor=Remote.Teal;Controls.Add(f);
            }
            units.DropDownStyle=ComboBoxStyle.DropDownList;units.Items.AddRange(new[]{L.T("格","tile"),"m"});
            units.SelectedIndex=0;units.SetBounds(14,515,75,30);Controls.Add(units);
            tx.SetBounds(46,478,123,26);ty.SetBounds(212,478,136,26);
            foreach(var t in new[]{tx,ty}){
                t.Minimum=-9999;t.Maximum=9999;t.DecimalPlaces=4;t.Increment=.01M;Controls.Add(t);
            }
            zero.SetBounds(14,435,156,34);
            zero.Click+=(s,e)=>{until=DateTime.UtcNow.AddSeconds(3);note=()=>L.T("等待车端确认原点","Waiting for the car");reset();Sync();};
            freeze.Click+=(s,e)=>{
                held=held==null?last:null;
                var kept=held;
                if(kept==null)note=()=>L.T("已取消锁存","Released");
                else note=()=>String.Format(L.T("锁存 ({0:F3}, {1:F3}) m  ·  请输入实测值","Held ({0:F3}, {1:F3}) m  ·  enter the measured value"),kept.X,kept.Y);
                Sync();
            };
            save.Click+=(s,e)=>{
                double scale=units.SelectedIndex==0?Position.Tile:1;
                double x=(double)tx.Value*scale,y=(double)ty.Value*scale,d;
                string row=held.Mark(x,y,out d);
                try{
                    File.AppendAllText(file,(File.Exists(file)?"":Position.MarkHeader+(held.Trial?Position.LineHeader+Position.Extra:"")+Environment.NewLine)+row+Environment.NewLine,new UTF8Encoding(true));
                    double ex=held.X-x,ey=held.Y-y,distance=d;
                    note=()=>String.Format(L.T("已存 ΔX {0:F3}   ΔY {1:F3} m\n平面偏差 {2:F3} m  /  {3:F4} 格","Saved ΔX {0:F3}   ΔY {1:F3} m\nDistance {2:F3} m  /  {3:F4} tiles"),ex,ey,distance,distance/Position.Tile);
                    held=null;
                }catch(Exception ex){string why=ex.Message;note=()=>L.T("写入失败 ","Write failed: ")+why;}
                Sync();
            };
            Retranslate();
        }
        void Sync(){
            bool pending=until>DateTime.UtcNow;
            zero.Enabled=locked && !pending && held==null && !stale && last!=null && last.Ready;
            freeze.Enabled=locked && (held!=null || (zero.Enabled && !last.Gap && (!last.Trial || last.State==5)));
            freeze.Text=held==null?L.T("锁存测点","Hold point"):L.T("取消锁存","Release");
            save.Enabled=tx.Enabled=ty.Enabled=units.Enabled=locked && held!=null;
            Invalidate();
        }
        public void SetLocked(bool value){if(value!=locked){locked=value;Sync();}}
        public void ClearData(){last=held=null;path.Clear();until=DateTime.MinValue;note=null;stale=true;Sync();}
        PointF At(double x,double y){
            float perMetre=CellPixels/(float)Position.Tile;
            return new PointF(Ox-(float)y*perMetre,Oy-(float)x*perMetre);
        }
        void AddStroke(Point m){
            double px=Math.Max(Ox-HalfW,Math.Min(Ox+HalfW,m.X)),py=Math.Max(Oy-HalfH,Math.Min(Oy+HalfH,m.Y));
            double perPixel=cells*Position.Tile/HalfH;
            strokeX.Add((Oy-py)*perPixel);strokeY.Add((Ox-px)*perPixel);
        }
        internal void BeginStroke(Point m){
            if(!DrawnPath.Enabled || Math.Abs(m.X-Ox)>HalfW || Math.Abs(m.Y-Oy)>HalfH)return;
            if(!DrawnPath.Editable){note=()=>L.T("现在不能画：请锁定遥控，等车停下","Cannot draw now: lock the remote and wait for the car to stop");Invalidate();return;}
            if((m.X-Ox)*(m.X-Ox)+(m.Y-Oy)*(m.Y-Oy)>18*18){note=()=>L.T("请从中心红点按住鼠标开始画","Start dragging on the red dot");Invalidate();return;}
            strokeX=new List<double>();strokeY=new List<double>();Capture=true;
            DrawnPath.Current=null;note=()=>L.T("画到终点后松开鼠标","Release at the end point");Invalidate();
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
            DrawnPath.Current=Route.Build(sx,sy,out text);note=()=>text;Invalidate();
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
            }catch(Exception ex){string why=ex.Message;note=()=>L.T("路线记录写入失败 ","Could not save the route: ")+why;}
        }
        public void UpdatePoints(Position[] points,bool alarm,string markFile){
            stale=alarm;file=markFile;
            foreach(var v in points){
                if(last!=null && (last.Trial!=v.Trial || last.Origin!=v.Origin || v.Ms<last.Ms)){
                    ClearData();stale=alarm;
                    if(!big)note=()=>L.T("坐标系已更新","Origin updated");
                }
                if(v.Ready){
                    if(path.Count>=18000)path.RemoveRange(0,1000);
                    path.Add(v);
                }
                last=v;
                if(v.Route!=null && v.Running)SaveRoute(v.Route,markFile);
            }
            if(until!=DateTime.MinValue && until<=DateTime.UtcNow){until=DateTime.MinValue;note=()=>L.T("未确认原点，请重试","Origin not confirmed, try again");}
            Sync();
        }
        // 让所有路线都落在图里需要的半高格数。横向比纵向宽时，左右的点可以更远。
        int Need(double x,double y,double margin){
            double across=Math.Abs(y)*HalfH/HalfW;
            return (int)Math.Ceiling(Math.Max(Math.Abs(x),across)/Position.Tile+margin);
        }
        protected override void OnPaint(PaintEventArgs e){
            var g=e.Graphics;
            g.SmoothingMode=System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
            Action<string,int,int> text=(s,x,y)=>g.DrawString(s,Font,Brushes.DarkSlateGray,x,y);
            text(big?L.T("每格 0.8 米      向上 = 车头方向，向左 = 车左边      红点 = 起点","1 square = 0.8 m      up = car's forward, left = car's left      red dot = start"):
                L.T("轮轴中心   /   每格 0.800 m     ↑ +X   ← +Y","Axle centre  /  0.800 m per square   ↑ +X  ← +Y"),12,10);
            int o=Ox,h=Oy,w=HalfW,hh=HalfH;
            Route drawn=DrawnPath.Enabled?DrawnPath.Current:null;
            int n=3;
            foreach(var v in path)n=Math.Max(n,Need(v.X,v.Y,.15));
            bool goal=last!=null && last.Trial && last.Mm!=0 && last.State>=1 && last.State<=5;
            if(goal && last.Route==null)n=Math.Max(n,(int)Math.Ceiling(Math.Abs(last.Mm)/800.0+.15));
            if(drawn!=null)for(int i=0;i<drawn.Count;i++)n=Math.Max(n,Need(drawn.X(i),drawn.Y(i),0));
            if(Recording!=null)for(int i=0;i<Recording.X.Count;i++)n=Math.Max(n,Need(Recording.X[i],Recording.Y[i],.15));
            // 画线过程中不改变比例。
            if(strokeX==null)cells=n;else n=cells;
            float scale=CellPixels;
            int across=(int)(w/scale);
            for(int i=-n;i<=n;i++)g.DrawLine(Pens.Gainsboro,o-w,h+i*scale,o+w,h+i*scale);
            for(int i=-across;i<=across;i++)g.DrawLine(Pens.Gainsboro,o+i*scale,h-hh,o+i*scale,h+hh);
            g.DrawLine(Pens.SlateGray,o,h-hh,o,h+hh);g.DrawLine(Pens.SlateGray,o-w,h,o+w,h);
            g.FillEllipse(Brushes.OrangeRed,o-5,h-5,10,10);
            if(DrawnPath.Enabled && DrawnPath.Editable)g.DrawEllipse(Pens.OrangeRed,o-18,h-18,36,36);
            if(strokeX!=null && strokeX.Count>1){
                var line=new PointF[strokeX.Count];
                for(int i=0;i<line.Length;i++)line[i]=At(strokeX[i],strokeY[i]);
                g.DrawLines(Pens.DarkOrange,line);
            }
            if(drawn!=null){
                var line=new PointF[drawn.Count];
                for(int i=0;i<line.Length;i++)line[i]=At(drawn.X(i),drawn.Y(i));
                using(var pen=new Pen(Color.DarkOrange,big?5:2)){
                    pen.LineJoin=System.Drawing.Drawing2D.LineJoin.Round;g.DrawLines(pen,line);
                }
                var end=line[line.Length-1];g.DrawEllipse(Pens.DarkOrange,end.X-7,end.Y-7,14,14);
            }else if(goal && strokeX==null){
                var plan=new PointF[last.Route==null?25:128];
                for(int i=0;i<plan.Length;i++){
                    double px,py;last.Plan(i/(plan.Length-1.0),out px,out py);
                    plan[i]=At(px,py);
                }
                g.DrawLines(Pens.DarkOrange,plan);
                float gx=plan[plan.Length-1].X,gy=plan[plan.Length-1].Y;
                g.DrawEllipse(Pens.DarkOrange,gx-6,gy-6,12,12);
            }
            Position prev=null;PointF pt=new PointF();
            using(var pen=new Pen(Remote.Teal,2)){
                foreach(var v in path){
                    var next=At(v.X,v.Y);
                    if(prev!=null && v.Ms-prev.Ms<=100 && prev.Gap==v.Gap)g.DrawLine(pen,pt,next);
                    prev=v;pt=next;
                }
            }
            if(Recording!=null){
                if(Recording.X.Count>0){
                    var line=new PointF[Recording.X.Count+1];
                    line[0]=At(0,0);
                    for(int i=1;i<line.Length;i++)line[i]=At(Recording.X[i-1],Recording.Y[i-1]);
                    using(var pen=new Pen(Color.DarkOrange,4)){pen.DashStyle=System.Drawing.Drawing2D.DashStyle.Dash;g.DrawLines(pen,line);}
                }
                using(var font=new Font(Font.FontFamily,18,FontStyle.Bold,GraphicsUnit.Pixel)){
                    string badge=String.Format(L.T("● 录制中  {0:F2} 米","● Recording  {0:F2} m"),Recording.Length);
                    var size=g.MeasureString(badge,font);
                    g.FillRectangle(Brushes.White,Width-size.Width-24,38,size.Width+12,size.Height+6);
                    g.DrawString(badge,font,Brushes.Firebrick,Width-size.Width-18,41);
                }
            }
            if(prev!=null){
                double a=prev.Yaw*Math.PI/180;
                float fx=-(float)Math.Sin(a),fy=-(float)Math.Cos(a); // 车头在屏幕上的方向
                if(big){
                    var nose=new PointF(pt.X+15*fx,pt.Y+15*fy);
                    var left=new PointF(pt.X-7*fx+9*fy,pt.Y-7*fy-9*fx);
                    var right=new PointF(pt.X-7*fx-9*fy,pt.Y-7*fy+9*fx);
                    g.FillPolygon(Brushes.DarkBlue,new[]{nose,left,right});
                    text(String.Format(L.T("车的位置：前 {0:F2} 米   左 {1:F2} 米   朝向 {2:F0}°","Car: {0:F2} m ahead   {1:F2} m left   heading {2:F0}°"),prev.X,prev.Y,prev.Yaw),12,Height-48);
                }else{
                    g.FillEllipse(Brushes.DarkBlue,pt.X-4,pt.Y-4,8,8);
                    g.DrawLine(Pens.DarkBlue,pt.X,pt.Y,pt.X+14*fx,pt.Y+14*fy);
                    text(String.Format("X {0:F3} m     Y {1:F3} m     θ {2:F2}°",prev.X,prev.Y,prev.Yaw),12,366);
                    text(String.Format(L.T("X {0:F4} 格     Y {1:F4} 格","X {0:F4} tiles    Y {1:F4} tiles"),prev.X/.8,prev.Y/.8),12,387);
                }
            }
            string condition=last==null?L.T("还没有车的位置数据","No position data yet"):stale?L.T("数据过期","Data is old"):!last.Ready?L.T("等待上电静止校准","Calibrating, keep the car still"):
                last.Gap?L.T("采样中断，请重新设原点","Sampling gap, set origin again"):null;
            if(big){
                if(condition!=null)text(condition,12,Height-26);
                else if(note!=null)text(note(),12,Height-26);
            }else{
                text(condition!=null?condition:!locked?L.T("锁定遥控后可测偏差","Lock the remote to measure error"):
                    (last.Flags&4)!=0?L.T("本次舍弃轮式航向","Wheel heading ignored this time"):String.Format(L.T("原点 {0}    实测值取轮轴中心","Origin {0}    measure at the axle centre"),last.Origin),12,409);
                text("X",19,480);text("Y",188,480);text(L.T("实测单位","unit"),97,518);
                if(note!=null)text(note(),12,551);
                text(last!=null && last.Trial?L.T("估计 − 实测   /   Logs · line_marks_*.csv","estimate − measured  /  Logs · line_marks_*.csv"):L.T("估计 − 实测    /    Logs · marks_*.csv","estimate − measured  /  Logs · marks_*.csv"),12,594);
            }
        }
    }
}
