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
        readonly Panel manual;
        readonly Face lineMode;
        readonly PitchPanel comparison;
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
            var b=Btn(panel,text,x,y,94,56,Light,Ink,13); b.Key=key;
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
            bar.SetBounds(16,y,352,32); bar.AutoSize=false; bar.Height=31;
            bar.TickStyle=TickStyle.None; bar.Minimum=1; bar.Maximum=100; bar.Value=value;
            bar.BackColor=Color.White; bar.TabStop=false; parent.Controls.Add(bar);
            bar.ValueChanged+=(s,e)=>RefreshLevels();
        }
        void RefreshLevels()
        {
            speedLabel.Text=speed.Value+" %"; turnLabel.Text=turn.Value+" %";
        }
        public Remote()
        {
            Text="平衡车遥控器   /   BLE 八模式回传 · 直线定距"; Font=MakeFont(14,false);
            AutoScroll=true;
            var area=Screen.PrimaryScreen.WorkingArea;
            ClientSize=new Size(Math.Min(1240,area.Width-24),Math.Min(720,area.Height-50)); AutoScaleMode=AutoScaleMode.None;
            FormBorderStyle=FormBorderStyle.FixedSingle; MaximizeBox=false;
            StartPosition=FormStartPosition.CenterScreen; BackColor=Color.FromArgb(239,244,247);
            var top=Box(0,0,1240,68,Ink);
            lineMode=Btn(top,"直线实验",720,15,122,38,Light,Ink,15);
            lineMode.Click+=(s,e)=>SelectMode(StreamMode.Line);
            experiment=new LinePanel(f=>{if(sender!=null && !changing && !gate.Armed)sender.Push(f);},LockDrive){Bounds=new Rectangle(454,191,384,334)};
            Controls.Add(experiment);experiment.Visible=false;
            poseMode=Btn(top,"位置轨迹",854,15,116,38,Light,Ink,15);
            poseMode.Click+=(s,e)=>SelectMode(StreamMode.Pose);
            map=new PosePanel(()=>{if(sender!=null && !gate.Armed && !changing) sender.Push(new Frame(StreamMode.ZeroPose));}){Bounds=new Rectangle(854,84,364,621)};
            pitchMode=Btn(top,"俯仰对比",978,15,116,38,Light,Ink,15);
            yawMode=Btn(top,"航向",1102,15,116,38,Light,Ink,15);
            pitchMode.Click+=(s,e)=>SelectMode(StreamMode.Pitch);
            comparison=new PitchPanel(SelectPitch){Bounds=new Rectangle(854,84,364,621)};
            Controls.Add(comparison);
            monitor.Bounds=new Rectangle(854,84,364,621);

            yawMode.Click+=(s,e)=>SelectMode(StreamMode.Yaw);
            Put(top,"平衡车遥控器",24,10,200,46,24,Color.White,true);
            Put(top,"BLE   /   遥控与采集",213,14,211,40,14,Color.FromArgb(148,201,204),true);
            state=Put(top,"未连接",408,10,305,46,16,Color.White,true,true);
            var link=Box(22,84,816,91,Color.White);
            scan=Btn(link,"扫描设备",16,13,119,36,Teal,Color.White);
            peers.SetBounds(149,16,517,30); peers.Font=MakeFont(16,false);
            peers.DropDownStyle=ComboBoxStyle.DropDownList; peers.MaxDropDownItems=10;
            link.Controls.Add(peers);
            connect=Btn(link,"连接",680,13,120,36,Ink,Color.White);
            message=Put(link,"先断开手机与小车的连接，再扫描并选择小车。",14,53,790,29,14,Muted);
            var left=Box(22,191,416,334,Color.White);
            Put(left,"方向控制",18,12,130,32,18,Ink,true);
            hint=Put(left,"按住移动，松开回零",144,12,253,32,13,Muted,false,true);
            Direction(left,Pad.Up,"W","前进",161,54);
            Direction(left,Pad.Left,"A","左转",59,118);
            Direction(left,Pad.Down,"S","后退",161,118);
            Direction(left,Pad.Right,"D","右转",263,118);
            Put(left,"也可按住方向键或鼠标操作，键盘支持组合转向。",22,184,383,28,14,Muted);
            arm=Btn(left,"启用遥控",20,222,376,40,Teal,Color.White,16);
            stop=Btn(left,"空格    归零并锁定",20,272,376,44,Red,Color.White,16);
            var right=manual=Box(454,191,384,334,Color.White);
            Put(right,"指令幅度",18,12,136,32,18,Ink,true);
            Put(right,"锁定时可调整",186,12,179,32,13,Muted,false,true);
            Put(right,"前进 / 后退",18,51,175,25,14,Ink,true);
            speedLabel=Put(right,"",205,50,159,27,17,Teal,true,true);
            Put(right,"左右转向",18,112,170,25,14,Ink,true);
            turnLabel=Put(right,"",205,111,159,27,17,Teal,true,true);
            Slider(right,speed,78,15); Slider(right,turn,139,8); RefreshLevels();
            Put(right,"速度目标",18,174,150,24,13,Muted);
            Put(right,"转向目标",198,174,156,24,13,Muted);
            moveValue=Put(right,"0.000 m/s",18,197,174,31,18,Ink,true);
            turnValue=Put(right,"0.00 rad/s",198,197,169,31,18,Ink,true);
            var log= new Panel {Bounds=new Rectangle(18,240,348,76),BackColor=Light};
            right.Controls.Add(log);
            Put(log,"最近写入",11,4,130,27,13,Muted);
            counter=Put(log,"0 帧",156,4,178,27,13,Muted,false,true);
            packet=Put(log,"—",11,29,326,39,19,Ink,true);
            packet.Font=new Font("Consolas",20,FontStyle.Bold,GraphicsUnit.Pixel);
            var data=Box(22,539,816,112,Color.White);
            Put(data,"车辆回传",16,8,89,34,16,Ink,true);
            fullMode=Btn(data,"完整 2 Hz",98,9,80,33,Light,Ink,14);
            fastMode=Btn(data,"高速 25 Hz",182,9,89,33,Light,Ink,14);
            wheelMode=Btn(data,"轮速 25 Hz",275,9,89,33,Light,Ink,14);
            trackMode=Btn(data,"跟踪 25 Hz",368,9,94,33,Light,Ink,14);
            trackMode.Click+=(s,e)=>SelectMode(StreamMode.Track);
            wheelMode.Click+=(s,e)=>SelectMode(StreamMode.Wheel);
            modeStatus=Put(data,"未连接",468,8,109,34,14,Muted,true);
            rate=Put(data,"",577,8,109,34,14,Teal,true,true);
            fullMode.Click+=(s,e)=>SelectMode(StreamMode.Full);
            fastMode.Click+=(s,e)=>SelectMode(StreamMode.Fast);
            feedback=Put(data,"未连接",16,47,783,29,15,Ink,true);
            details=Put(data,"锁定遥控后选择右上方的位置轨迹、俯仰对比或航向模式。请使用配套固件，数据自动保存到 Logs。",16,76,785,28,13,Muted);
            var logs=Btn(data,"记录目录",688,9,112,33,Light,Ink,14);
            logs.Click+=(s,e)=>{
                if(gate.Armed) LockDrive();
                try {
                    if(System.IO.Directory.Exists(logDirectory)) Process.Start("explorer.exe","\""+logDirectory+"\"");
                    else details.Text="连接后会在 Logs 文件夹保存蓝牙诊断记录。";
                } catch(Exception ex) {details.Text=ex.Message;}
            };
            var warn=Box(22,665,816,40,Color.FromArgb(255,241,216));
            Put(warn,"直线实验有心跳保护。手动遥控掉线可能维持原指令，请确保能用车身按键停机。",12,3,792,34,14,Color.FromArgb(126,70,14),true);
            scan.Click+=(s,e)=>ToggleSearch();
            peers.SelectedIndexChanged+=(s,e)=>RefreshState();
            connect.Click+=async (s,e)=>{ if(sender==null) await Open(); else await Disconnect(); };
            arm.Click+=(s,e)=>{
                if(sender==null || changing || comparison.Pending>=0 || experiment.Busy) return;
                if(gate.Armed) LockDrive();
                else {schedule=new RepeatSchedule(); gate.Arm(); RefreshState(); TickInput();}
            };
            stop.MouseDown+=(s,e)=>LockDrive();
            Deactivate+=(s,e)=>LockDrive();
            FormClosing+=OnClosing;
            timer.Tick+=(s,e)=>TickInput();
            timer.Start();
            RefreshState();
        }

        void Info(string text,bool error=false) {message.ForeColor=error?Red:Muted;message.Text=text;}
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
                comparison.Pending=-1;comparison.Notice="未收到确认，请核对实际反馈源";comparison.Invalidate();
            }
            if(current!=StreamMode.Pitch && (comparison.Last!=null || comparison.Pending>=0))comparison.ClearData();
            bool showPitch=current==StreamMode.Pitch || current==StreamMode.Unknown;
            bool trial=current==StreamMode.Line;
            if(!trial)experiment.Reset();
            manual.Visible=!trial;experiment.Visible=trial;
            canSwitch=canSwitch && !experiment.Busy;
            lineMode.Enabled=canSwitch && !trial;
            if(lineMode.Lit!=trial){lineMode.Lit=trial;lineMode.Invalidate();}
            bool showPose=current==StreamMode.Pose || trial;
            arm.Enabled=sender!=null && !changing && !experiment.Busy;
            arm.Text=experiment.Busy?"实验中 · 先归零再接管":gate.Armed?"锁定遥控":"启用遥控";
            if(trial) state.Text=experiment.Busy?"直线实验  /  空格中止":gate.Armed?"已启用   /   按住方向移动":"已连接   /   已锁定";
            Control pane=showPose?(Control)map:showPitch?(Control)comparison:monitor;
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
            modeStatus.Text=sender==null?"连接后可切换":recorder==null?"回传未就绪":
                waiting?"等待车端确认…":gate.Armed?"遥控已启用":
                modeTimedOut?"未确认，请重试":current==StreamMode.Unknown?"等待首帧":
                current==StreamMode.Line?"直线实验":current==StreamMode.Pose?"位置轨迹":current==StreamMode.Pitch?"俯仰对比":current==StreamMode.Yaw?"航向融合":current==StreamMode.Track?"倾角跟踪":current==StreamMode.Wheel?"轮速诊断":current==StreamMode.Fast?"高速回传":"完整回传";
            rate.Text=recorder==null?"":recorder.Rate;
        }
        void RefreshState()
        {
            RefreshMode();
            bool live=sender!=null;
            state.Text=changing ? "处理连接中…" : live ? (gate.Armed?"已启用   /   按住方向移动":"已连接   /   已锁定") : search!=null?"正在扫描…":"未连接";
            state.ForeColor=gate.Armed?Color.FromArgb(100,239,201):Color.White;
            scan.Text=search!=null?"停止扫描":"扫描设备";
            scan.Enabled=!changing && !live; peers.Enabled=scan.Enabled;
            connect.Text=live?"断开连接":"连接";
            connect.Enabled=!changing && (live || peers.SelectedItem is Peer);
            arm.Text=gate.Armed?"锁定遥控":"启用遥控";
            stop.Enabled=live && !changing;arm.Enabled=stop.Enabled && !experiment.Busy;
            foreach(var b in padButtons.Values) b.Enabled=gate.Armed;
            speed.Enabled=turn.Enabled=!gate.Armed && !changing;
            hint.Text=gate.Armed?"按住移动，松开回零":"遥控已锁定";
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
                Info("扫描 10 秒。请核对设备名称和地址，选中后可直接连接。");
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
            if(why!="") Info(why,true);
            else Info(peers.Items.Count==0?"没有发现设备，请检查电脑蓝牙、小车供电和手机连接。":
                "发现 "+peers.Items.Count+" 个设备。请从列表中选择小车，核对地址后连接。");
            RefreshState();
        }
        async Task Open()
        {
            var p=peers.SelectedItem as Peer;
            if(p==null || changing || sender!=null) return;
            if(search!=null) EndSearch("");
            changing=true; RefreshState(); Info("正在连接和检查 FFF2 写入通道…");
            packet.Text="—"; counter.Text="0 帧";
            var r=new Radio(); radio=r;
            r.Lost=()=>Post(()=>{if(radio==r) Drop("连接中断，无法确认归零。请立即检查车身。",true,"ble_disconnected");});
            try
            {
                var connectTask=r.Connect(p);
                if(await Task.WhenAny(connectTask,Task.Delay(18000))!=connectTask)
                    throw new TimeoutException("连接超时，请检查设备后重试");
                await connectTask;
                if(radio!=r) return;
                var writer=new Sender(r.Write);
                await writer.Push(new Frame());
                if(radio!=r) return;
                if(writer.Failure!=null) throw writer.Failure;
                sender=writer; changing=false; gate.Lock();
                Info(p+"    /    "+r.Mode+"    /    显示的是指令值");
                RefreshState(); ShowSent();
                StartRecording(r);
            }
            catch(Exception e) { if(radio==r) Drop(e.Message,true); }
        }
        async void StartRecording(Radio r)
        {
            try
            {
                var rec=new Recorder(logDirectory);
                recorder=rec;
                RefreshMode();
                feedback.Text="车辆回传     正在订阅 FFF1";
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
                feedback.Text="回传不可用，遥控仍可使用";
                details.Text=e.Message;
            }
        }
        void Drop(string reason,bool error,string cause="local")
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
                details.Text=recorder.FileName==null ? "本次未收到有效数据。" : "记录文件    "+recorder.FileName;
                recorder=null;
            }
            feedback.Text="车辆回传     已断开";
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
            Drop(old.Failure==null ? "已写入零目标并断开连接。" : "归零写入失败，请检查车身。",old.Failure!=null,
                old.Failure==null ? "manual" : "write_failure");
        }
        async void OnClosing(object s,FormClosingEventArgs e)
        {
            if(quitting) return;
            timer.Stop();
            if(search!=null) EndSearch("");
            if(sender==null) {if(radio!=null) Drop("",false);return;}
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
            string msg=sender.Count+" 帧";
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
        async void LockDrive()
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
                foreach(var point in recorder.DrainYaw()) monitor.ShowPoint(point,false);
                if(stale) monitor.ShowPoint(null,true);
                if(recorder.Mode==StreamMode.Pose || recorder.Mode==StreamMode.Line){
                    var positions=recorder.DrainPose();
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
            }
            if(sender.Failure!=null) { Drop(sender.Failure.Message+"。请检查车身，停车未确认。",true,"write_failure"); return; }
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
            hint.Text=gate.Ready?"按住移动，松开回零":"请先松开方向键";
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
