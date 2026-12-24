using System;
using System.Drawing;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading.Tasks;
using System.Windows.Forms;
using System.Collections.Generic;

namespace CarRemote
{
    class Face : Button
    {
        public bool Lit;
        public string Key="";
        public Face()
        {
            SetStyle(ControlStyles.Selectable,false);
            TabStop=false; FlatStyle=FlatStyle.Flat; FlatAppearance.BorderSize=0;
            Cursor=Cursors.Hand; DoubleBuffered=true; UseVisualStyleBackColor=false;
        }
        protected override void OnPaint(PaintEventArgs e)
        {
            Color bg=Lit ? Remote.Teal : BackColor;
            if (Enabled && !Lit && ClientRectangle.Contains(PointToClient(Cursor.Position)))
                bg=ControlPaint.Dark(bg,.07f);
            e.Graphics.Clear(Enabled || Lit || Key!="" ? bg : Color.FromArgb(228,235,239));
            Color fg=Lit ? Color.White : Enabled || Key!="" ? ForeColor : Color.FromArgb(119,135,150);
            var flags=TextFormatFlags.HorizontalCenter|TextFormatFlags.VerticalCenter|TextFormatFlags.NoPadding;
            if (Key=="") TextRenderer.DrawText(e.Graphics,Text,Font,ClientRectangle,fg,flags);
            else
            {
                using(var k=new Font("Segoe UI",21,FontStyle.Bold,GraphicsUnit.Pixel))
                    TextRenderer.DrawText(e.Graphics,Key,k,new Rectangle(0,1,Width,30),fg,flags);
                TextRenderer.DrawText(e.Graphics,Text,Font,new Rectangle(0,29,Width,23),fg,flags);
            }
        }
    }

    sealed class Remote : Form
    {
        static readonly Color Ink=Color.FromArgb(21,43,60), Muted=Color.FromArgb(73,98,117),
            Light=Color.FromArgb(234,242,246), Red=Color.FromArgb(185,49,48);
        public static readonly Color Teal=Color.FromArgb(0,117,106);
        readonly Gate gate=new Gate();
        readonly Timer timer=new Timer {Interval=15};
        readonly Stopwatch clock=Stopwatch.StartNew();
        readonly Dictionary<Pad,Face> padButtons=new Dictionary<Pad,Face>();
        readonly ComboBox peers=new ComboBox();
        readonly TrackBar speed=new TrackBar(), turn=new TrackBar();
        Label state, message, packet, moveValue, turnValue, speedLabel, turnLabel, counter, hint;
        Face scan,connect,arm,stop;
        Face fullMode,fastMode,wheelMode,trackMode,yawMode,pitchMode,poseMode;
        readonly PosePanel map;
        readonly LinePanel experiment;
        readonly Face lineMode;
        readonly PitchPanel comparison;
        // 主页：大地图 + 手动开车 + 路线。高级页：原来的实验和诊断功能。
        readonly Panel drive,modes,data,log,warn;
        readonly RoutePanel route=new RoutePanel();
        readonly RouteSession routes=new RouteSession();
        Face pageButton,langButton;
        Label warnText;
        bool advanced;
        long lineRetryAt,lastPoseAt;
        Position lastPose;
        Route shownPath;
        Func<string> info;
        bool infoError;
        long selectUntil;
        readonly YawPanel monitor=new YawPanel();
        Label modeStatus,rate;
        StreamMode requestedMode;
        long modeDeadline;
        StreamMode timedOutMode;
        Search search;
        Radio radio;
        Sender sender;
        Recorder recorder;
        Label feedback,details;
        long refreshDue;
        readonly string logDirectory=System.IO.Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"Logs");
        bool changing, quitting;
        long until;
        RepeatSchedule schedule=new RepeatSchedule();
        Pad mousePad;
        Frame last;
        [DllImport("user32.dll")] static extern short GetAsyncKeyState(int key);
        static bool Held(Keys k) {return GetAsyncKeyState((int)k)<0;}
        static Font MakeFont(float size,bool bold)
        { return new Font("Microsoft YaHei UI",size,bold?FontStyle.Bold:FontStyle.Regular,GraphicsUnit.Pixel); }
        Label Put(Control parent, string text,int x,int y,int w,int h,int size,Color color,bool bold=false,bool right=false)
        {
            var l=new Label {Text=text,Bounds=new Rectangle(x,y,w,h),Font=MakeFont(size,bold),
                ForeColor=color,TextAlign=right?ContentAlignment.MiddleRight:ContentAlignment.MiddleLeft,
                AutoEllipsis=true,UseMnemonic=false};
            parent.Controls.Add(l); return l;
        }
        Panel Box(int x,int y,int w,int h,Color bg)
        {
            var p=new Panel {Bounds=new Rectangle(x,y,w,h),BackColor=bg};
            Controls.Add(p); return p;
        }
        Face Btn(Control parent,string name,int x,int y,int w,int h,Color bg,Color fg,int font=15)
        {
            var b=new Face {Text=name,Bounds=new Rectangle(x,y,w,h),Font=MakeFont(font,true),ForeColor=fg,BackColor=bg};
            parent.Controls.Add(b); return b;
        }
        void Direction(Panel panel, Pad p,string key,string text,int x,int y)
        {
            var b=Btn(panel,text,x,y,94,50,Light,Ink,13); b.Key=key;
            b.MouseDown+=(s,e)=>{ if (e.Button==MouseButtons.Left && gate.Armed && gate.Ready) {
                mousePad=p; b.Capture=true; TickInput();
            }};
            b.MouseUp+=(s,e)=>Release(p);
            b.MouseCaptureChanged+=(s,e)=>{ if(!b.Capture) Release(p); };
            b.MouseLeave+=(s,e)=>Release(p);
            padButtons.Add(p,b);
        }
        void Release(Pad p)
        {
            if (mousePad==p) {mousePad=Pad.None; TickInput();}
        }
        void Slider(Panel parent,TrackBar bar,int y,int value)
        {
            bar.SetBounds(100,y,190,32); bar.AutoSize=false; bar.Height=31;
            bar.TickStyle=TickStyle.None; bar.Minimum=1; bar.Maximum=100; bar.Value=value;
            bar.BackColor=Color.White; bar.TabStop=false; parent.Controls.Add(bar);
            bar.ValueChanged+=(s,e)=>RefreshLevels();
        }
        void RefreshLevels()
        {
            speedLabel.Text=speed.Value+" %"; turnLabel.Text=turn.Value+" %";
        }
        Label Bound(Control parent,string zh,string en,int x,int y,int w,int h,int size,Color color,bool bold=false,bool right=false)
        {
            var l=Put(parent,"",x,y,w,h,size,color,bold,right); L.Bind(l,zh,en); return l;
        }
        public Remote()
        {
            L.Load();
            Font=MakeFont(14,false);
            AutoScroll=true;
            var area=Screen.PrimaryScreen.WorkingArea;
            ClientSize=new Size(Math.Min(1240,area.Width-24),Math.Min(720,area.Height-50)); AutoScaleMode=AutoScaleMode.None;
            FormBorderStyle=FormBorderStyle.FixedSingle; MaximizeBox=false;
            StartPosition=FormStartPosition.CenterScreen; BackColor=Color.FromArgb(239,244,247);

            // 顶栏：连接、语言、页面切换
            var top=Box(0,0,1240,60,Ink);
            Bound(top,"平衡车遥控器","Balance Car",16,8,186,44,22,Color.White,true);
            scan=Btn(top,"",212,12,112,36,Teal,Color.White);
            peers.SetBounds(334,16,306,30); peers.Font=MakeFont(16,false);
            peers.DropDownStyle=ComboBoxStyle.DropDownList; peers.MaxDropDownItems=10;
            top.Controls.Add(peers);
            connect=Btn(top,"",650,12,108,36,Light,Ink);
            state=Put(top,"",768,8,210,44,15,Color.White,true,true);
            langButton=Btn(top,"",990,12,96,36,Ink,Color.White,14);
            pageButton=Btn(top,"",1096,12,130,36,Light,Ink,15);
            langButton.Click+=(s,e)=>SetLanguage(!L.En);
            pageButton.Click+=(s,e)=>ShowPage(!advanced);
            message=Put(this,"",18,63,1208,26,14,Muted);

            // 右上：手动开车（两页共用）
            drive=Box(864,92,360,300,Color.White);
            Bound(drive,"手动开车","Manual drive",16,8,150,30,18,Ink,true);
            hint=Put(drive,"",150,8,196,30,12,Muted,false,true);
            Direction(drive,Pad.Up,"W",L.T("前进","Forward"),133,40);
            Direction(drive,Pad.Left,"A",L.T("左转","Left"),33,94);
            Direction(drive,Pad.Down,"S",L.T("后退","Back"),133,94);
            Direction(drive,Pad.Right,"D",L.T("右转","Right"),233,94);
            Bound(drive,"前后速度","Speed",16,152,82,28,14,Ink,true);
            Bound(drive,"转向快慢","Turning",16,184,82,28,14,Ink,true);
            speedLabel=Put(drive,"",292,152,54,28,15,Teal,true,true);
            turnLabel=Put(drive,"",292,184,54,28,15,Teal,true,true);
            Slider(drive,speed,152,30); Slider(drive,turn,184,8); RefreshLevels();
            arm=Btn(drive,"",16,222,164,40,Teal,Color.White,16);
            stop=Btn(drive,"",188,222,156,40,Red,Color.White,15);
            moveValue=Put(drive,"0.000 m/s",16,266,164,28,13,Muted);
            turnValue=Put(drive,"0.00 rad/s",180,266,164,28,13,Muted,false,true);

            // 右下：路线（主页）
            route.Bounds=new Rectangle(864,402,360,266); Controls.Add(route);
            routes.Lock=()=>LockDrive();
            routes.Zero=()=>{if(sender!=null && !changing)sender.Push(new Frame(StreamMode.ZeroPose));};
            routes.Arm=ArmDrive;
            routes.StartRun=()=>experiment.StartRoute(route.Speed.SelectedIndex);
            routes.RunActive=()=>experiment.Active;
            routes.StateName=s=>s==5?L.T("走完了。把车搬回起点可以再走一次。","Finished. Put the car back at the start to run it again."):LinePanel.StateName(s);
            route.Record.Click+=(s,e)=>{
                if(routes.Now==RouteSession.Step.Recording)routes.StopRecording();
                else routes.Record(clock.ElapsedMilliseconds);
                RefreshRoutes();
            };
            route.Draw.Click+=(s,e)=>{routes.Draw(clock.ElapsedMilliseconds);RefreshRoutes();};
            route.Run.Click+=(s,e)=>{routes.Run(clock.ElapsedMilliseconds);RefreshRoutes();};

            // 地图
            map=new PosePanel(()=>{if(sender!=null && !gate.Armed && !changing) sender.Push(new Frame(StreamMode.ZeroPose));});

            // 底部安全提示
            warn=Box(16,676,1208,36,Color.FromArgb(255,241,216));
            warnText=Bound(warn,"手动开车时蓝牙如果断开，车可能保持最后的指令——手边要能按到车身键停车。",
                "If Bluetooth drops while driving by hand, the car may keep its last command. Keep its stop key within reach.",
                12,0,1184,36,14,Color.FromArgb(126,70,14),true);

            // 高级页：模式按钮、回传、直线实验、俯仰与航向
            modes=Box(16,92,440,76,Color.FromArgb(239,244,247));
            lineMode=Btn(modes,"",0,0,104,34,Light,Ink,14);
            poseMode=Btn(modes,"",112,0,104,34,Light,Ink,14);
            pitchMode=Btn(modes,"",224,0,104,34,Light,Ink,14);
            yawMode=Btn(modes,"",336,0,104,34,Light,Ink,14);
            fullMode=Btn(modes,"",0,42,104,34,Light,Ink,13);
            fastMode=Btn(modes,"",112,42,104,34,Light,Ink,13);
            wheelMode=Btn(modes,"",224,42,104,34,Light,Ink,13);
            trackMode=Btn(modes,"",336,42,104,34,Light,Ink,13);
            L.Bind(lineMode,"路线/直线","Line test");L.Bind(poseMode,"位置轨迹","Position");
            L.Bind(pitchMode,"俯仰对比","Pitch");L.Bind(yawMode,"航向","Heading");
            L.Bind(fullMode,"完整 2 Hz","Full 2 Hz");L.Bind(fastMode,"高速 25 Hz","Fast 25 Hz");
            L.Bind(wheelMode,"轮速 25 Hz","Wheel 25 Hz");L.Bind(trackMode,"跟踪 25 Hz","Track 25 Hz");
            lineMode.Click+=(s,e)=>SelectMode(StreamMode.Line);
            poseMode.Click+=(s,e)=>SelectMode(StreamMode.Pose);
            pitchMode.Click+=(s,e)=>SelectMode(StreamMode.Pitch);
            yawMode.Click+=(s,e)=>SelectMode(StreamMode.Yaw);
            fullMode.Click+=(s,e)=>SelectMode(StreamMode.Full);
            fastMode.Click+=(s,e)=>SelectMode(StreamMode.Fast);
            wheelMode.Click+=(s,e)=>SelectMode(StreamMode.Wheel);
            trackMode.Click+=(s,e)=>SelectMode(StreamMode.Track);
            data=Box(16,176,440,96,Color.White);
            modeStatus=Put(data,"",12,4,150,28,14,Muted,true);
            rate=Put(data,"",166,4,148,28,14,Teal,true,true);
            var logs=Btn(data,"",322,4,108,28,Light,Ink,13);
            L.Bind(logs,"记录目录","Open logs");
            feedback=Put(data,"",12,34,418,28,13,Ink,true);
            details=Put(data,"",12,62,418,28,12,Muted);
            logs.Click+=(s,e)=>{
                if(gate.Armed) LockDrive();
                try {
                    if(System.IO.Directory.Exists(logDirectory)) Process.Start("explorer.exe","\""+logDirectory+"\"");
                    else details.Text=L.T("连接后会在 Logs 文件夹保存记录。","Logs are saved to the Logs folder after connecting.");
                } catch(Exception ex) {details.Text=ex.Message;}
            };
            log=Box(864,402,360,96,Color.White);
            Bound(log,"最近一次发出的指令","Last command sent",12,6,220,27,13,Muted);
            counter=Put(log,"",232,6,116,27,13,Muted,false,true);
            packet=Put(log,"—",12,38,336,48,19,Ink,true);
            packet.Font=new Font("Consolas",18,FontStyle.Bold,GraphicsUnit.Pixel);
            experiment=new LinePanel(f=>{if(sender!=null && !changing && !gate.Armed)sender.Push(f);},()=>StopAll()){Bounds=new Rectangle(44,280,384,334)};
            Controls.Add(experiment);
            comparison=new PitchPanel(SelectPitch){Bounds=new Rectangle(468,92,364,621)};
            monitor.Bounds=new Rectangle(468,92,364,621);

            scan.Click+=(s,e)=>ToggleSearch();
            peers.SelectedIndexChanged+=(s,e)=>RefreshState();
            connect.Click+=async (s,e)=>{ if(sender==null) await Open(); else await Disconnect(); };
            arm.Click+=(s,e)=>{
                if(gate.Armed) LockDrive();
                else if(ArmDrive()) TickInput();
            };
            stop.MouseDown+=(s,e)=>LockDrive();
            Deactivate+=(s,e)=>LockDrive();
            FormClosing+=OnClosing;
            Info(()=>L.T("先断开手机与小车的连接，再点“扫描”，选中小车后点“连接”。",
                "Disconnect the phone from the car, press Scan, pick the car, then Connect."));
            ShowPage(false);
            timer.Tick+=(s,e)=>TickInput();
            timer.Start();
        }

        void SetLanguage(bool english)
        {
            L.En=english; L.Save(); L.Apply();
            map.Retranslate(); comparison.Invalidate(); monitor.Invalidate(); experiment.Retranslate();
            counter.Text=""; ShowSent(); ShowCommand(last,Pad.None); RefreshInfo(); RefreshState();
        }
        // 主页和高级页共用顶栏和“手动开车”，其余控件按页显示。
        public void ShowPage(bool toAdvanced)
        {
            LockDrive();
            advanced=toAdvanced;
            route.Visible=!advanced;
            modes.Visible=data.Visible=log.Visible=advanced;
            experiment.SetPathMode(!advanced);
            Controls.Remove(map);Controls.Remove(comparison);Controls.Remove(monitor);
            map.Bounds=advanced?new Rectangle(468,92,364,621):new Rectangle(16,92,836,576);
            map.Big=!advanced;
            Controls.Add(map);
            warn.Bounds=advanced?new Rectangle(16,640,440,72):new Rectangle(16,676,1208,36);
            warnText.Bounds=advanced?new Rectangle(12,0,416,72):new Rectangle(12,0,1184,36);
            lineRetryAt=0;
            RefreshState();
        }
        bool ArmDrive()
        {
            if(sender==null || changing || comparison.Pending>=0 || experiment.Busy) return false;
            if(!gate.Armed) {schedule=new RepeatSchedule(); gate.Arm(); RefreshState();}
            return true;
        }

        void Info(Func<string> text,bool error=false) {info=text;infoError=error;RefreshInfo();}
        void RefreshInfo() {message.ForeColor=infoError?Red:Muted;message.Text=info==null?"":info();}
        void SelectPitch(int index)
        {
            if(sender==null || changing || gate.Armed || recorder==null || recorder.Mode!=StreamMode.Pitch ||
                requestedMode!=StreamMode.Unknown || !comparison.Choices[index].Enabled) return;
            comparison.Pending=index;
            selectUntil=clock.ElapsedMilliseconds+2500;
            comparison.Notice="";
            sender.Push(new Frame((StreamMode)((int)StreamMode.UseA+index)));
            comparison.EnableSelect(false);
            comparison.Invalidate();
            RefreshMode();
        }
        void SelectMode(StreamMode mode)
        {
            if(experiment.Busy || sender==null || changing || gate.Armed || recorder==null ||
                comparison.Pending>=0 || requestedMode!=StreamMode.Unknown || recorder.Mode==mode) return;
            requestedMode=mode;
            modeDeadline=clock.ElapsedMilliseconds+3000;
            timedOutMode=StreamMode.Unknown;
            sender.Push(new Frame(mode));
            RefreshMode();
        }
        void RefreshMode()
        {
            var current=recorder==null ? StreamMode.Unknown : recorder.Mode;
            if(requestedMode!=StreamMode.Unknown && (current==requestedMode || clock.ElapsedMilliseconds>=modeDeadline))
            {
                timedOutMode=current!=requestedMode?requestedMode:StreamMode.Unknown;
                requestedMode=StreamMode.Unknown;
            }
            if(current==timedOutMode) timedOutMode=StreamMode.Unknown;
            bool modeTimedOut=timedOutMode!=StreamMode.Unknown;
            bool waiting=requestedMode!=StreamMode.Unknown;
            bool canSwitch=sender!=null && recorder!=null && !changing && !gate.Armed && !waiting;
            if(comparison.Pending>=0 && clock.ElapsedMilliseconds>=selectUntil){
                comparison.Pending=-1;comparison.Notice=L.T("未收到确认，请核对实际反馈源","No confirmation, check the source");comparison.Invalidate();
            }
            if(current!=StreamMode.Pitch && (comparison.Last!=null || comparison.Pending>=0))comparison.ClearData();
            bool showPitch=current==StreamMode.Pitch || current==StreamMode.Unknown;
            bool trial=current==StreamMode.Line;
            if(!trial)experiment.Reset();
            experiment.Visible=advanced && trial;
            canSwitch=canSwitch && !experiment.Busy;
            lineMode.Enabled=canSwitch && !trial;
            if(lineMode.Lit!=trial){lineMode.Lit=trial;lineMode.Invalidate();}
            bool showPose=current==StreamMode.Pose || trial;
            arm.Enabled=sender!=null && !changing && !experiment.Busy;
            arm.Text=experiment.Busy?L.T("车在自动行驶","Driving itself"):gate.Armed?L.T("锁定遥控","Lock"):L.T("启用遥控","Enable");
            if(trial && sender!=null) state.Text=experiment.Busy?L.T("自动行驶中 · 空格停车","Driving · Space stops"):gate.Armed?L.T("遥控已启用","Remote on"):L.T("已连接","Connected");
            Control pane=!advanced || showPose?(Control)map:showPitch?(Control)comparison:monitor;
            if(pane.Parent==null){
                Controls.Remove(monitor);Controls.Remove(comparison);Controls.Remove(map);
                Controls.Add(pane);
            }
            if(!showPose)map.ClearData();
            map.SetLocked(canSwitch && showPose);
            poseMode.Enabled=canSwitch && current!=StreamMode.Pose;
            if(poseMode.Lit!=(current==StreamMode.Pose)){poseMode.Lit=current==StreamMode.Pose;poseMode.Invalidate();}
            canSwitch=canSwitch && comparison.Pending<0;
            comparison.EnableSelect(canSwitch && current==StreamMode.Pitch);
            pitchMode.Enabled=canSwitch && current!=StreamMode.Pitch;
            if(pitchMode.Lit!=(current==StreamMode.Pitch)) {pitchMode.Lit=current==StreamMode.Pitch; pitchMode.Invalidate();}
            yawMode.Enabled=canSwitch && current!=StreamMode.Yaw;
            if(yawMode.Lit!=(current==StreamMode.Yaw)) {yawMode.Lit=current==StreamMode.Yaw; yawMode.Invalidate();}
            if(recorder==null) monitor.ShowPoint(null,false);
            trackMode.Enabled=canSwitch && current!=StreamMode.Track;
            if(trackMode.Lit!=(current==StreamMode.Track)) { trackMode.Lit=current==StreamMode.Track; trackMode.Invalidate(); }
            wheelMode.Enabled=canSwitch && current!=StreamMode.Wheel;
            wheelMode.Lit=current==StreamMode.Wheel;
            wheelMode.Invalidate();
            fullMode.Enabled=canSwitch && current!=StreamMode.Full;
            fastMode.Enabled=canSwitch && current!=StreamMode.Fast;
            if(fullMode.Lit!=(current==StreamMode.Full)) { fullMode.Lit=current==StreamMode.Full; fullMode.Invalidate(); }
            if(fastMode.Lit!=(current==StreamMode.Fast)) { fastMode.Lit=current==StreamMode.Fast; fastMode.Invalidate(); }
            modeStatus.ForeColor=modeTimedOut?Red:Muted;
            modeStatus.Text=sender==null?L.T("连接后可切换","Connect first"):recorder==null?L.T("回传未就绪","No telemetry"):
                waiting?L.T("等待车端确认…","Waiting…"):gate.Armed?L.T("遥控已启用","Remote on"):
                modeTimedOut?L.T("未确认，请重试","Not confirmed"):current==StreamMode.Unknown?L.T("等待首帧","Waiting for data"):
                current==StreamMode.Line?L.T("路线/直线","Line test"):current==StreamMode.Pose?L.T("位置轨迹","Position"):current==StreamMode.Pitch?L.T("俯仰对比","Pitch"):current==StreamMode.Yaw?L.T("航向融合","Heading"):current==StreamMode.Track?L.T("倾角跟踪","Tilt tracking"):current==StreamMode.Wheel?L.T("轮速诊断","Wheel speed"):current==StreamMode.Fast?L.T("高速回传","Fast"):L.T("完整回传","Full");
            rate.Text=recorder==null?"":recorder.Rate;
        }
        void RefreshState()
        {
            RefreshMode();
            bool live=sender!=null;
            if(!live || changing) state.Text=changing?L.T("处理连接中…","Working…"):search!=null?L.T("正在扫描…","Scanning…"):L.T("未连接","Not connected");
            else if(!experiment.Busy) state.Text=gate.Armed?L.T("遥控已启用","Remote on"):L.T("已连接","Connected");
            state.ForeColor=gate.Armed?Color.FromArgb(100,239,201):Color.White;
            scan.Text=search!=null?L.T("停止扫描","Stop scan"):L.T("扫描设备","Scan");
            scan.Enabled=!changing && !live; peers.Enabled=scan.Enabled;
            connect.Text=live?L.T("断开连接","Disconnect"):L.T("连接","Connect");
            connect.Enabled=!changing && (live || peers.SelectedItem is Peer);
            if(!experiment.Busy) arm.Text=gate.Armed?L.T("锁定遥控","Lock"):L.T("启用遥控","Enable");
            stop.Text=L.T("停车（空格）","Stop (Space)");
            langButton.Text=L.En?"中文":"English";
            pageButton.Text=advanced?L.T("← 返回主页","← Back"):L.T("高级功能","Advanced");
            foreach(var pair in padButtons) {
                pair.Value.Text=pair.Key==Pad.Up?L.T("前进","Forward"):pair.Key==Pad.Down?L.T("后退","Back"):pair.Key==Pad.Left?L.T("左转","Left"):L.T("右转","Right");
                pair.Value.Invalidate();
            }
            Text=L.T("平衡车遥控器","Balance Car Remote");
            stop.Invalidate();arm.Invalidate();scan.Invalidate();connect.Invalidate();langButton.Invalidate();pageButton.Invalidate();
            stop.Enabled=live && !changing;arm.Enabled=stop.Enabled && !experiment.Busy;
            foreach(var b in padButtons.Values) b.Enabled=gate.Armed;
            speed.Enabled=turn.Enabled=!gate.Armed && !changing;
            hint.Text=gate.Armed?L.T("按住移动，松开即停","Hold to move"):L.T("先点“启用遥控”","Press Enable first");
            RefreshRoutes();
        }
        // 路线栏的按钮和提示。提示只说一件事：现在该做什么。
        void RefreshRoutes()
        {
            long now=clock.ElapsedMilliseconds;
            bool live=sender!=null && recorder!=null && !changing;
            bool line=live && recorder.Mode==StreamMode.Line;
            bool fresh=line && lastPose!=null && now-lastPoseAt<600;
            bool ready=fresh && lastPose.Ready;
            bool on=ready && (lastPose.Flags&1)!=0;
            bool recording=routes.Now==RouteSession.Step.Recording;
            bool idle=routes.Now==RouteSession.Step.Idle && !experiment.Busy;
            map.Recording=recording?routes.Recorder:null;
            var path=DrawnPath.Current;
            if(path!=shownPath){
                shownPath=path;
                if(path!=null && path!=routes.Recorded && routes.Now==RouteSession.Step.Idle)
                    routes.Note=()=>L.T("画好了。车会从它现在的位置和朝向开始走，点“走画的线”出发。",
                        "Drawn. The car starts from where it is now. Press Drive the line.");
            }
            bool replay=path==null || path==routes.Recorded;
            route.Record.Text=recording?L.T("■ 停止录制","■ Stop recording"):L.T("● 开始录制","● Record");
            route.Record.BackColor=recording?Red:Teal;
            route.Record.Enabled=recording || (idle && on);
            route.Draw.Enabled=idle && ready;
            route.Speed.Enabled=idle;
            route.Run.Text=replay?L.T("▶ 开始重走","▶ Replay"):L.T("▶ 走画的线","▶ Drive the line");
            route.Run.Enabled=idle && on && path!=null;
            route.Record.Invalidate();route.Draw.Invalidate();route.Run.Invalidate();
            if(recording) route.Summary.Text=String.Format(L.T("已录 {0:F2} 米","Recorded {0:F2} m"),routes.Recorder.Length);
            else if(path==null) route.Summary.Text=L.T("还没有路线","No route yet");
            else route.Summary.Text=String.Format(L.T("{0}：{1:F2} 米，约 {2:F0} 秒","{0}: {1:F2} m, about {2:F0} s"),
                path==routes.Recorded?L.T("录好的路线","Recorded route"):L.T("画好的路线","Drawn route"),
                path.Length,path.Length/(.05*(route.Speed.SelectedIndex+1)));
            string text;
            if(sender==null) text=L.T("先在上面扫描并连接小车。","Scan and connect to the car first.");
            else if(recording) text=L.T("用 W A S D 开车，只往前开（可以转弯）。开完点“停止录制”或按空格。",
                "Drive with W A S D, forward only (turning is fine). Press Stop recording or Space when done.");
            else if(routes.Waiting) text=L.T("正在把起点设到车现在的位置…","Setting the start point at the car…");
            else if(experiment.Busy) text=experiment.StatusText+"\n"+experiment.ProgressText;
            else if(line && !fresh) text=L.T("车的位置数据中断了，请看车有没有电、蓝牙是否还连着。","No position data. Check the car's power and Bluetooth.");
            else if(routes.Note!=null) text=routes.Note();
            else if(!line) text=L.T("正在让车切换到路线模式…","Switching the car to route mode…");
            else if(!ready) text=L.T("车正在开机校准，请让它静止几秒。","Calibrating, keep the car still for a few seconds.");
            else if(!on) text=L.T("按车身键让车站起来。","Press the key on the car so it stands up.");
            else text=L.T("录一遍让车重走，或在地图上从红点按住鼠标画一条线。","Record a drive to replay, or drag a line on the map from the red dot.");
            route.Status.Text=text;
        }
        void Post(Action a)
        {
            try { if(IsHandleCreated && !IsDisposed) BeginInvoke(a); }
            catch(InvalidOperationException) { }
        }
        void ToggleSearch()
        {
            if(search!=null){EndSearch("");return;}
            try
            {
                peers.Items.Clear();
                var current=new Search();
                search=current; until=clock.ElapsedMilliseconds+10000;
                current.Seen=p=>Post(()=>{if(search==current) AddPeer(p);});
                current.End=why=>Post(()=>{if(search==current) EndSearch(why);});
                current.Start();
                Info(()=>L.T("正在扫描 10 秒。请核对设备名称和地址，选中后点“连接”。","Scanning for 10 s. Check the name and address, then press Connect."));
                RefreshState();
            }
            catch(Exception e) {EndSearch(e.Message);}
        }
        void AddPeer(Peer p)
        {
            for(int i=0;i<peers.Items.Count;i++)
            {
                var old=(Peer)peers.Items[i];
                if(old.Address!=p.Address) continue;
                if(String.IsNullOrWhiteSpace(old.Name) && !String.IsNullOrWhiteSpace(p.Name))
                    peers.Items[i]=p;
                return;
            }
            peers.Items.Add(p);
        }
        void EndSearch(string why)
        {
            var prior=search; search=null;
            if(prior!=null) prior.Dispose();
            int found=peers.Items.Count;
            if(why!="") Info(()=>why,true);
            else Info(()=>found==0?L.T("没有发现设备，请检查电脑蓝牙、小车供电和手机连接。","Nothing found. Check PC Bluetooth, car power and the phone."):
                String.Format(L.T("发现 {0} 个设备。请从列表中选择小车，核对地址后点“连接”。","Found {0}. Pick the car, check the address, press Connect."),found));
            RefreshState();
        }
        async Task Open()
        {
            var p=peers.SelectedItem as Peer;
            if(p==null || changing || sender!=null) return;
            if(search!=null) EndSearch("");
            changing=true; RefreshState(); Info(()=>L.T("正在连接和检查 FFF2 写入通道…","Connecting and checking the FFF2 channel…"));
            packet.Text="—"; counter.Text="";
            var r=new Radio(); radio=r;
            r.Lost=()=>Post(()=>{if(radio==r) Drop(()=>L.T("连接中断，无法确认归零。请立即检查车身。","Connection lost, stop not confirmed. Check the car now."),true,"ble_disconnected");});
            try
            {
                var connectTask=r.Connect(p);
                if(await Task.WhenAny(connectTask,Task.Delay(18000))!=connectTask)
                    throw new TimeoutException(L.T("连接超时，请检查设备后重试","Connection timed out, check the device and retry"));
                await connectTask;
                if(radio!=r) return;
                var writer=new Sender(r.Write);
                await writer.Push(new Frame());
                if(radio!=r) return;
                if(writer.Failure!=null) throw writer.Failure;
                sender=writer; changing=false; gate.Lock();
                Info(()=>L.T("已连接 ","Connected to ")+p+"    /    "+r.Mode);
                RefreshState(); ShowSent();
                StartRecording(r);
            }
            catch(Exception e) { if(radio==r) {string why=e.Message;Drop(()=>why,true);} }
        }
        async void StartRecording(Radio r)
        {
            try
            {
                var rec=new Recorder(logDirectory);
                recorder=rec;
                RefreshMode();
                feedback.Text=L.T("车辆回传     正在订阅 FFF1","Telemetry: subscribing to FFF1");
                await r.Subscribe(rec);
                if(radio!=r) return;
                refreshDue=0;
            }
            catch(Exception e)
            {
                if(radio!=r) return;
                if(recorder!=null) recorder.Dispose();
                recorder=null;
                RefreshMode();
                feedback.Text=L.T("回传不可用，遥控仍可使用","No telemetry, remote still works");
                string why=e.Message;
                Info(()=>L.T("收不到车的数据，路线功能不可用：","No data from the car, routes unavailable: ")+why,true);
                details.Text=e.Message;
            }
        }
        void Drop(Func<string> reason,bool error,string cause="local")
        {
            requestedMode=timedOutMode=StreamMode.Unknown;
            gate.Lock(); mousePad=Pad.None;
            if(recorder!=null)
            {
                if(sender!=null) recorder.Writes=sender.Count;
                recorder.EndReason=cause;
            }
            if(sender!=null) sender.Abort();
            sender=null;
            var r=radio; radio=null;
            if(recorder!=null)
            {
                recorder.Dispose();
                details.Text=recorder.FileName==null ? L.T("本次未收到有效数据。","No valid data this time.") : L.T("记录文件    ","Log file    ")+recorder.FileName;
                recorder=null;
            }
            feedback.Text=L.T("车辆回传     已断开","Telemetry disconnected");
            lastPose=null; routes.Reset(); experiment.Reset(); map.ClearData();
            if(r!=null) r.Dispose();
            changing=false; ShowCommand(new Frame(),Pad.None);
            Info(reason,error); RefreshState();
        }
        async Task Disconnect()
        {
            if(changing || sender==null) return;
            changing=true;
            var old=sender;
            gate.Lock(); mousePad=Pad.None; RefreshState();
            ShowCommand(new Frame(),Pad.None);
            await old.Neutralize(()=>sender==old);
            if(sender!=old) return;
            ShowSent();
            bool failed=old.Failure!=null;
            Drop(()=>failed?L.T("归零写入失败，请检查车身。","Stop could not be written, check the car."):L.T("已让车停下并断开连接。","Stopped the car and disconnected."),failed,
                failed ? "write_failure" : "manual");
        }
        async void OnClosing(object s,FormClosingEventArgs e)
        {
            if(quitting) return;
            timer.Stop();
            if(search!=null) EndSearch("");
            if(sender==null) {if(radio!=null) Drop(()=>"",false);return;}
            e.Cancel=true;
            if(changing) {timer.Start();return;}
            await Disconnect();
            quitting=true;
            Post(Close);
        }
        protected override bool ProcessCmdKey(ref Message msg,Keys data)
        {
            var k=data & Keys.KeyCode;
            if(k==Keys.Space || k==Keys.Escape) { LockDrive(); return true; }
            if(gate.Armed && (k==Keys.W || k==Keys.A || k==Keys.S || k==Keys.D ||
                k==Keys.Left || k==Keys.Right || k==Keys.Up || k==Keys.Down)) return true;
            return base.ProcessCmdKey(ref msg,data);
        }
        void ShowSent()
        {
            if(sender==null || sender.Count==0) return;
            string msg=sender.Count+L.T(" 帧"," sent");
            if(counter.Text!=msg) {
                counter.Text=msg;
                packet.Text=sender.Last.ToString().TrimEnd()+"\\n";
            }
        }
        void ShowCommand(Frame f,Pad p)
        {
            last=f;
            moveValue.Text=(-f.Move*.007).ToString("0.000")+" m/s";
            turnValue.Text=(-f.Turn*.15).ToString("0.00")+" rad/s";
            foreach(var pair in padButtons)
            {
                bool lit=(p&pair.Key)!=0;
                if(pair.Value.Lit!=lit) {pair.Value.Lit=lit;pair.Value.Invalidate();}
            }
        }
        // 用户或窗口要求停下：路线流程也一起结束。
        void LockDrive()
        {
            routes.Interrupt();
            StopAll();
        }
        // 只停车、锁定遥控。行驶监视发现问题时走这里，流程仍要读取车端给出的原因。
        async void StopAll()
        {
            mousePad=Pad.None;
            if(!gate.Armed && !experiment.Busy) return;
            experiment.Cancel();
            gate.Lock(); ShowCommand(new Frame(),Pad.None); RefreshState();
            var old=sender;
            if(old!=null && !changing)
                await old.Neutralize(()=>sender==old && !gate.Armed && !changing);
        }
        void TickInput()
        {
            long now=clock.ElapsedMilliseconds;
            if(search!=null && now>=until) EndSearch("");
            if(sender==null || changing) return;
            if(experiment.Active && (ActiveForm!=this || Held(Keys.Space) || Held(Keys.Escape)))LockDrive();
            if(recorder!=null) recorder.Writes=sender.Count;
            if(recorder!=null && now>=refreshDue)
            {
                refreshDue=now+(recorder.Mode==StreamMode.Pose || recorder.Mode==StreamMode.Line?40:200);
                RefreshMode();
                bool stale;
                feedback.Text=recorder.Display(out stale);
                var positions=new Position[0];
                foreach(var point in recorder.DrainYaw()) monitor.ShowPoint(point,false);
                if(stale) monitor.ShowPoint(null,true);
                if(recorder.Mode==StreamMode.Pose || recorder.Mode==StreamMode.Line){
                    positions=recorder.DrainPose();
                    if(positions.Length>0){lastPose=positions[positions.Length-1];lastPoseAt=now;}
                    map.UpdatePoints(positions,stale,recorder.MarkFile);
                    if(recorder.Mode==StreamMode.Line){
                        bool unlocked=!gate.Armed && requestedMode==StreamMode.Unknown;
                        experiment.UpdateData(positions,unlocked && map.Available,stale);
                        map.SetLocked(unlocked && !experiment.Busy);
                    }
                }
                if(recorder.Mode==StreamMode.Pitch){
                    comparison.UpdatePoints(recorder.DrainPitch(),stale);
                    comparison.EnableSelect(!changing && !gate.Armed && requestedMode==StreamMode.Unknown);
                }
                details.Text=recorder.Detail;
                feedback.ForeColor=stale ? Red : Ink;
                routes.Update(positions,stale,now);
                RefreshRoutes();
                // 主页需要车一直回传位置，所以不在路线模式时自动切换过去。
                if(!advanced && recorder.Mode!=StreamMode.Line && now>=lineRetryAt && !gate.Armed){
                    lineRetryAt=now+4000;SelectMode(StreamMode.Line);
                }
            }
            if(sender.Failure!=null) { string why=sender.Failure.Message; Drop(()=>why+L.T("。请检查车身，停车未确认。",". Stop not confirmed, check the car."),true,"write_failure"); return; }
            ShowSent();
            if(!gate.Armed) return;
            if(ActiveForm!=this || Held(Keys.Space) || Held(Keys.Escape) || ModifierKeys!=Keys.None)
            { LockDrive(); return; }
            if(!Held(Keys.LButton)) mousePad=Pad.None;
            Pad p=mousePad;
            if(Held(Keys.W)||Held(Keys.Up)) p|=Pad.Up;
            if(Held(Keys.S)||Held(Keys.Down)) p|=Pad.Down;
            if(Held(Keys.A)||Held(Keys.Left)) p|=Pad.Left;
            if(Held(Keys.D)||Held(Keys.Right)) p|=Pad.Right;
            Frame f=gate.Sample(p,speed.Value,turn.Value,true,false);
            hint.Text=gate.Ready?L.T("按住移动，松开即停","Hold to move"):L.T("请先松开方向键","Release the keys first");
            bool changed=last.Move!=f.Move || last.Turn!=f.Turn;
            if(schedule.Due(f,changed,now))
            {
                ShowCommand(f,gate.Ready?p:Pad.None);
                sender.Push(f);
            }
        }
        protected override void Dispose(bool disposing)
        {
            if(disposing) {timer.Dispose();comparison.Dispose();monitor.Dispose();}
            base.Dispose(disposing);
        }
    }
}
