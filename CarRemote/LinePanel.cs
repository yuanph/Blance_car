using System;
using System.Drawing;
using System.Diagnostics;
using System.Windows.Forms;
namespace CarRemote {
    // 本面板仅发送一次目标和周期心跳。距离、减速和航向修正都在单片机完成。
    sealed class LinePanel:Panel {
        static readonly string[] Names={"待命","参数确认","对准航向","直线行驶","等待停稳","完成 · 请锁存测点","已取消","心跳超时","传感器异常","偏离路线","总时长超限","拒绝 · 检查电机、姿态或速度保护","巡航未接近目标 · 已归零","拒绝 · 指令超过 300 ms，请重试","拒绝 · 原点已变或距离超过 5 cm","拒绝 · 等车身稳定半秒后重新点击"};
        static readonly string[] EnglishNames={"Idle","Confirming","Turning to heading","Driving","Settling","Finished","Cancelled","Heartbeat lost","Sensor fault","Left the route","Took too long","Refused · check motors, attitude or speed","Stopped · not getting closer","Refused · command arrived late, retry","Refused · origin changed or more than 5 cm away","Refused · wait until the car is steady"};
        public static string StateName(int state){
            return state<0 || state>=Names.Length?L.T("未知状态","Unknown state"):L.T(Names[state],EnglishNames[state]);
        }
        public string StatusText {get{return status.Text;}}
        public string ProgressText {get{return progress.Text;}}
        // 主页走路线用的是画线模式；回到高级页时取消勾选。
        public void SetPathMode(bool on){
            draw.Checked=on;
            if(!on)speed.SelectedIndex=1;
            Sync();
        }
        public bool StartRoute(int speedIndex){
            draw.Checked=true;speed.SelectedIndex=speedIndex;Sync();
            BeginTrial();
            return Active;
        }
        readonly NumericUpDown distance=new NumericUpDown(),heading=new NumericUpDown();
        readonly ComboBox unit=new ComboBox(),speed=new ComboBox();
        readonly Face start=new Face(),stop=new Face();
        readonly Label status=new Label(),target=new Label(),progress=new Label();
        readonly CheckBox arc=new CheckBox(),draw=new CheckBox();
        readonly Face clear=new Face();
        // 手画路线：先一包一包发点，车端回传核对无误后再发开始命令。
        Route route;
        bool uploading,running;
        int sent,tries;
        long sentAt;
        string failure="";
        readonly Stopwatch clock=Stopwatch.StartNew();
        readonly Action<Frame> send;
        readonly Action interrupt;
        long received,started,next;
        Position p;
        int mm,cfg,origin;
        bool accepted,allow;
        // 发送路线和行驶都算进行中：空格、切窗口、归零按钮都能中止。
        public bool Active {get{return running || uploading;}}
        public bool Busy {get{return Active || (p!=null && p.Running);}}
        int Limit {get{return (int)Math.Round(distance.Value*(unit.SelectedIndex==0?800:1000));}}
        bool InRange {get{int m=Math.Abs(Limit);return arc.Checked?m>=400 && m<=2000:m>=200 && m<=8000;}}
        void Add(Control c,string title,int x,int y,int w,int h){
            c.SetBounds(x,y,w,h);Controls.Add(c);c.Text=title;
        }
        void Add(Control c,string zh,string en,int x,int y,int w,int h){
            c.SetBounds(x,y,w,h);Controls.Add(c);L.Bind(c,zh,en);
        }
        public LinePanel(Action<Frame> output,Action cancel){
            send=output;interrupt=cancel;
            BackColor=Color.White;ForeColor=Color.FromArgb(21,43,60);
            Add(arc,"1/4 圆弧（半径，正左负右）","1/4 arc (radius, + left)",16,12,220,25);
            Add(draw,"走画的线","Drawn line",250,12,122,25);
            Add(clear,"清除画线","Clear",282,45,84,31);clear.BackColor=Remote.Teal;clear.ForeColor=Color.White;
            Add(new Label(),"距离","Dist.",16,49,56,26);Add(distance,"3",74,46,112,29);
            distance.DecimalPlaces=2;distance.Minimum=-10;distance.Maximum=10;distance.Value=3;distance.Increment=.25M;
            Add(unit,"",191,46,78,28);unit.DropDownStyle=ComboBoxStyle.DropDownList;
            unit.Items.AddRange(new[]{L.T("格","tile"),"m"});unit.SelectedIndex=0;
            Add(new Label(),"航向 °","Head. °",16,88,58,26);Add(heading,"0",74,85,90,29);
            heading.Minimum=-180;heading.Maximum=180;heading.Increment=5;
            Add(new Label(),"速度 m/s","Speed m/s",176,88,92,26);Add(speed,"",272,85,94,29);
            speed.DropDownStyle=ComboBoxStyle.DropDownList;
            speed.Items.AddRange(new[]{"0.05","0.10","0.15","0.20"});speed.SelectedIndex=1;
            Add(target,"",16,125,360,27);Add(status,"",16,155,360,29);status.ForeColor=Remote.Teal;
            Add(progress,"",16,185,360,27);
            Add(start,"开始实验","Start test",16,217,168,42);Add(stop,"中止并归零","Abort",194,217,172,42);
            start.BackColor=Remote.Teal;stop.BackColor=Color.Firebrick;start.ForeColor=stop.ForeColor=Color.White;
            Add(new Label(),"先按车身键平衡，站稳后在右侧设原点。\n空格或切出窗口中止。归零仍保持平衡。",
                "Stand the car up, then set origin (right).\nSpace or leaving the window aborts.",16,273,355,53);
            start.Click+=(s,e)=>BeginTrial();
            arc.CheckedChanged+=(s,e)=>{if(arc.Checked){draw.Checked=false;unit.SelectedIndex=0;distance.Value=1;}Sync();};
            draw.CheckedChanged+=(s,e)=>{if(draw.Checked){arc.Checked=false;if(speed.SelectedIndex<2)speed.SelectedIndex=2;}failure="";Sync();};
            clear.Click+=(s,e)=>{DrawnPath.Current=null;failure="";Sync();};
            distance.ValueChanged+=(s,e)=>Sync();
            stop.Click+=(s,e)=>interrupt();
            Sync();
        }
        internal void BeginTrial(){
                if(!start.Enabled || p==null || clock.ElapsedMilliseconds-received>250)return;
                failure="";DrawnPath.Following=null;
                if(draw.Checked){
                    route=DrawnPath.Current;
                    if(route==null)return;
                    mm=route.Count;cfg=route.Heading+180+(speed.SelectedIndex<<9);origin=p.Origin;
                    Position.ArcMode=false;
                    uploading=true;sent=0;tries=0;SendChunk();Sync();
                    return;
                }
                mm=Limit;cfg=(int)heading.Value+180+(speed.SelectedIndex<<9);origin=p.Origin;
                Position.ArcMode=arc.Checked;
                running=true;accepted=false;started=clock.ElapsedMilliseconds;next=0;
                send(Frame.StartLine(mm,cfg|(arc.Checked?2048:0),origin,p.Ms));Sync();
        }
        void SendChunk(){sentAt=clock.ElapsedMilliseconds;send(new Frame(route.Chunk(sent)));}
        // 车端每收到一包就回报点数和校验值；对上了才发下一包。
        void Upload(long now){
            int expected=Math.Min(sent+2,route.Count);
            if(p.State==0 && p.Mm==expected && p.Config==route.Sum(expected)){
                sent=expected;tries=0;
                if(sent<route.Count){SendChunk();return;}
                uploading=false;running=true;accepted=false;started=now;next=0;
                DrawnPath.Following=route.Fresh();
                send(Frame.StartLine(mm,cfg|2048,origin,p.Ms));
            }else if(now-sentAt>600){
                if(++tries>5){failure=L.T("路线发送失败，请确认小车已烧录新固件","Could not send the route. Check the car firmware.");interrupt();return;}
                SendChunk();
            }
        }
        public void Reset(){running=uploading=false;p=null;allow=false;Sync();}
        public void Retranslate(){unit.Items[0]=L.T("格","tile");failure="";Sync();}
        public void Cancel(){running=uploading=false;Sync();}
        void Sync(){
            bool fresh=p!=null && clock.ElapsedMilliseconds-received<250;
            bool editable=allow && !Busy;
            arc.Enabled=draw.Enabled=speed.Enabled=editable;
            unit.Enabled=distance.Enabled=heading.Enabled=editable && !draw.Checked;
            DrawnPath.Enabled=draw.Checked;DrawnPath.Editable=draw.Checked && editable;
            Route drawn=DrawnPath.Current;
            clear.Visible=draw.Checked;clear.Enabled=editable && drawn!=null;
            stop.Enabled=Busy;
            bool range=draw.Checked?drawn!=null:InRange;
            start.Enabled=editable && fresh && p.Ready && !p.Gap && (p.Flags&1)!=0 &&
                range && p.X*p.X+p.Y*p.Y<=.0025;
            double a=(double)heading.Value*Math.PI/180;
            double r=Math.Abs(Limit)*.001,side=Limit>0?1:-1;
            double ex=arc.Checked?r*Math.Cos(a)-r*side*Math.Sin(a):Limit*.001*Math.Cos(a);
            double ey=arc.Checked?r*Math.Sin(a)+r*side*Math.Cos(a):Limit*.001*Math.Sin(a);
            target.Text=range?String.Format(L.T("目标 ({0:F3}, {1:F3}) m   {2:F3} 格   {3:F2} m/s","Goal ({0:F3}, {1:F3}) m   {2:F3} tiles   {3:F2} m/s"),ex,ey,Math.Abs(Limit)/800.0,(speed.SelectedIndex+1)*.05):
                arc.Checked?L.T("半径需在 0.40 至 2.00 m 内","Radius must be 0.40 to 2.00 m"):L.T("距离绝对值需在 0.20 至 8.00 m 内","Distance must be 0.20 to 8.00 m");
            if(draw.Checked)target.Text=drawn==null?L.T("在右图上从中心红点按住鼠标画线","Drag on the map from the red dot"):
                String.Format(L.T("路线 {0:F2} m（{1:F2} 格）  起步朝 {2}°  {3:F2} m/s","Route {0:F2} m ({1:F2} tiles)  heading {2}°  {3:F2} m/s"),drawn.Length,drawn.Length/Position.Tile,drawn.Heading,(speed.SelectedIndex+1)*.05);
            string slow=L.T("推进较慢 · 仍在行驶","Moving slowly · still driving");
            status.Text=!fresh?L.T("等待新位置帧","Waiting for position data"):Active && !accepted?L.T("正在核对车端目标","Checking with the car"):!p.Ready?L.T("等待校准","Calibrating"):p.Gap?L.T("漏采，请重新设原点","Data gap, set origin again"):
                p.Slow && p.Running?slow:p.State>=Names.Length?L.T("未知状态","Unknown state"):p.Arc && p.State==3?L.T("圆弧行驶","Driving the arc"):(p.Flags&1)==0?L.T("电机未启用","Motors off"):!p.Running && p.State!=5 && p.X*p.X+p.Y*p.Y>.0025?L.T("请在右侧设原点","Set origin on the right"):StateName(p.State);
            if(p!=null && p.Running && p.Route!=null && p.State==3)status.Text=p.Slow?slow:L.T("沿路线行驶","Following the route");
            progress.Text=p!=null && p.Mm!=0 && p.State!=0?String.Format(L.T("剩余 {0:F3} m     {2} {1:F3} m","Left {0:F3} m     {2} {1:F3} m"),p.Remaining,p.Cross,p.Route!=null?L.T("偏离路线","off route"):p.Arc?L.T("偏离圆弧","off arc"):L.T("横偏","sideways")):L.T("航向相对原点，左转为正","Heading from origin, left is positive");
            if(uploading)status.Text=String.Format(L.T("正在发送路线 {0}/{1}","Sending route {0}/{1}"),sent,route.Count);
            else if(failure!="" && !Busy)status.Text=failure;
        }
        public void UpdateData(Position[] points,bool permitted,bool alarm){
            allow=permitted && !alarm;
            long now=clock.ElapsedMilliseconds;
            foreach(var v in points)if(v.Trial){
                if(p==null || p.Ms!=v.Ms)received=now;
                p=v;
            }
            if(Active){
                if(alarm || p==null || now-received>300 || p.Origin!=origin || !p.Ready || p.Gap || (p.Flags&1)==0){
                    interrupt();return;
                }
                if(uploading){
                    if(p.Running){interrupt();return;}
                    Upload(now);
                }else if(p.Running && p.Mm==mm && p.Config==cfg){
                    accepted=true;
                    if(now>=next){next=now+100;send(new Frame("K"+(p.Ms&65535).ToString("X4")+"\n"));}
                }else if(accepted && !p.Running)running=false;
                else if(p.Running || now-started>650){interrupt();return;}
            }
            Sync();
        }
    }
}
