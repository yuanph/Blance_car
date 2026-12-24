using System;
using System.Collections.Concurrent;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;

namespace CarRemote
{
    // BLE notifications are chunks of a byte stream. Never assume a packet boundary.
    sealed class Decoder
    {
        public const int Size=200;
        readonly YawFilter filter=new YawFilter();
        public PitchPoint Comparison;
        public Position Location;
        public YawPoint Point;
        public string YawRow;
        public bool MotorRow; // 本行是电机诊断帧
        public const string MotorHeader="utc,seq,board_ms,state,motor,imu_valid,target_rad_s,wheel_rad_s,gyro_avg_deg_s,accel_pitch_avg_deg,pwm_L_pct,pwm_R_pct";
        void Sample(bool raw,int seq,uint tick,double l,double r,double z,double initial)
        {
            Point=filter.Step(raw,tick,Flags,l,r,z,initial);
            YawRow=Point.Csv(seq,tick,Flags,l,r,z,Missing,Bad);
        }
        public const string Names=
            "ax_g,ay_g,az_g,gx_deg_s,gy_deg_s,gz_deg_s,temp_C,pitch_deg,roll_deg,yaw_deg,"+
            "pos_L_deg,pos_R_deg,motor_L_rad_s,motor_R_rad_s,battery_V,"+
            "pwm_L_pct,pwm_R_pct,volt_L_V,volt_R_V,target_L_rad_s,target_R_rad_s,"+
            "err_L_rad_s,err_R_rad_s,int_L_rad,int_R_rad,"+
            "speed_sp_m_s,speed_m_s,speed_err_m_s,speed_int_m,speed_out_m_s2,"+
            "angle_sp_rad,angle_err_rad,angle_int_rad_s,rate_sp_rad_s,rate_err_rad_s,rate_int_rad,rate_out_rad_s2,"+
            "accel_sp_m_s2,wheel_sp_rad_s,turn_sp_rad_s,turn_err_rad_s,turn_int_rad,turn_out_rad_s,control_L_rad_s,control_R_rad_s";
        public const string Header="utc,sequence,board_ms,control_us,control_max_us,motor_max_ms,board_skipped,dma_errors,flags,"+
            "motor_enabled,imu_valid,limit_L,limit_R,limit_speed,limit_angle,limit_rate,limit_turn,"+
            Names+",seq_missing,crc_bad";
        readonly byte[] buf=new byte[Size];
        int used,previous=-1,window;
        uint lastTick;
        public int Bad,Missing,Frames,Headers;
        public double Pitch,Velocity,Battery;
        public int Flags,ControlMax,MotorMax;
        public static ushort Crc(byte[] b,int length)
        {
            int crc=65535;
            for(int i=0;i<length;i++)
            {
                crc^=b[i]<<8;
                for(int bit=0;bit<8;bit++) crc=((crc<<1)^((crc&32768)!=0 ? 0x1021 : 0))&65535;
            }
            return (ushort)crc;
        }
        public const string WheelHeader="utc,sequence8,board_ms,flags,motor_enabled,imu_valid,ax_g,ay_g,az_g,motor_L_rad_s,motor_R_rad_s,battery_V,pwm_L_pct,pwm_R_pct,seq_missing,crc_bad";
        public string WheelText,TrackText;
        public const string TrackHeader="utc,sequence8,board_ms,flags,motor_enabled,imu_valid,tracking_valid,angle_sp_deg,pitch_deg,angle_err_deg,speed_sp_m_s,speed_m_s,control_L_rad_s,control_R_rad_s,seq_missing,crc_bad";
        public const string FastHeader="utc,sequence8,board_ms,flags,motor_enabled,imu_valid,pitch_deg,gx_deg_s,speed_sp_m_s,speed_m_s,turn_sp_rad_s,pwm_L_pct,pwm_R_pct,seq_missing,crc_bad";
        public StreamMode Mode;
        public double Gx;
        void Discard(int n)
        {
            while(n<used && buf[n]!=0xa5) n++;
            used-=n;
            if(used>0) Buffer.BlockCopy(buf,n,buf,0,used);
        }
        public void Feed(byte[] data,Action<string> output)
        {
            foreach(byte b in data)
            {
                window=((window<<8)|b)&0xffffff;
                if(window==0xa55a01 || ((window&65535)>=0xa55b && (window&65535)<=0xa563)) Headers++;
                if(used==0 && b!=0xa5) continue;
                buf[used++]=b;
                // A damaged full frame can contain several good short frames.
                while(used>=2)
                {
                    bool fast=buf[1]==0x63 || buf[1]==0x62 || buf[1]==0x61 || buf[1]==0x60 || buf[1]==0x5f || buf[1]==0x5e || buf[1]==0x5d || buf[1]==0x5b || buf[1]==0x5c;
                    if(!fast && (buf[1]!=0x5a || (used>=3 && buf[2]!=1))) { Discard(1); continue; }
                    int size=fast?20:Size;
                    if(used<size) break;
                    if(BitConverter.ToUInt16(buf,size-2)!=Crc(buf,size-2))
                    {
                        Bad++; Discard(1); continue;
                    }
                    Decode(fast,output);
                    Discard(size);
                }
            }
        }
        static double Signal(int raw,int invalid,double unit)
        {
            return raw==invalid ? Double.NaN : raw*unit;
        }
        void Decode(bool fast,Action<string> output)
        {
            int seq=fast ? (int)buf[2] : BitConverter.ToUInt16(buf,4);
            uint tick=BitConverter.ToUInt32(buf,fast?4:8);
            if(previous>=0 && unchecked(tick-lastTick)<0x80000000u)
            {
                int mod=fast || Mode==StreamMode.Fast || Mode==StreamMode.Wheel || Mode==StreamMode.Track || Mode==StreamMode.Yaw || Mode==StreamMode.Pitch || Mode==StreamMode.Pose || Mode==StreamMode.Line ? 256 : 65536;
                int diff=(seq-previous)&(mod-1);
                if(diff==0 && tick==lastTick) return;
                if(diff>0 && diff<mod/2) Missing+=diff-1;
            }
            previous=seq; lastTick=tick;
            Mode=fast ? StreamMode.Fast : StreamMode.Full;
            Flags=buf[3];
            Point=null; YawRow=null; Comparison=null; MotorRow=false;
            if(buf[1]==0x63){
                filter.Break();Mode=StreamMode.Line;Location=null;MotorRow=true;
                Frames++;
                output(String.Format(CultureInfo.InvariantCulture,
                    "{0:O},{1},{2},{3},{4},{5},{6:F2},{7:F2},{8:F2},{9:F2},{10},{11}",
                    DateTime.UtcNow,seq,tick,Flags>>4,Flags&1,(Flags>>1)&1,
                    BitConverter.ToInt16(buf,8)*.01,BitConverter.ToInt16(buf,10)*.01,
                    BitConverter.ToInt16(buf,12)*.01,BitConverter.ToInt16(buf,14)*.01,
                    unchecked((sbyte)buf[16]),unchecked((sbyte)buf[17])));
                return;
            }
            if(buf[1]==0x62){
                filter.Break();Mode=StreamMode.Line;Location=null;
                output(String.Format(CultureInfo.InvariantCulture,
                    "{0:O},{1},{2},{3},{4},{5},{6:F3},{7:F3},{8:F3},{9:F2},{10:F2}",
                    DateTime.UtcNow,seq,tick,Flags>>4,Flags&1,(Flags>>1)&1,
                    BitConverter.ToInt16(buf,8)*.001,BitConverter.ToInt16(buf,10)*.001,
                    BitConverter.ToInt16(buf,12)*.001,BitConverter.ToInt16(buf,14)*.01,BitConverter.ToInt16(buf,16)*.01));
                Frames++;return;
            }
            if(buf[1]==0x60 || buf[1]==0x61){
                filter.Break();Mode=buf[1]==0x61?StreamMode.Line:StreamMode.Pose;
                Location=new Position(buf,tick,seq,Flags);
                Frames++;output(Location.Csv(Missing,Bad));return;
            }
            if(buf[1]==0x5f){
                filter.Break();
                Mode=StreamMode.Pitch;
                Comparison=new PitchPoint(buf,tick,seq,Flags);
                Pitch=Comparison.Angles[Comparison.Active];
                Frames++;
                output(Comparison.Csv(Missing,Bad));return;
            }
            if(buf[1]==0x5e)
            {
                Mode=StreamMode.Yaw;
                double offset=Signal(BitConverter.ToInt16(buf,16),-32768,.001);
                Sample(true,seq,tick,BitConverter.ToUInt16(buf,12),BitConverter.ToUInt16(buf,14),
                    BitConverter.ToUInt32(buf,8),(Flags&4)!=0?offset:Double.NaN);
                Frames++; output(YawRow); return;
            }
            if(fast) filter.Break();
            if(buf[1]==0x5d)
            {
                Mode=StreamMode.Track;
                Battery=Gx=Double.NaN;
                int measured=BitConverter.ToInt16(buf,8),target=BitConverter.ToInt16(buf,10);
                Pitch=Signal(measured,-32768,.01);
                double sp=(Flags&1)==0 ? Double.NaN : Signal(target,-32768,.01);
                bool valid=(Flags&3)==3 && !Double.IsNaN(sp) && !Double.IsNaN(Pitch);
                double error=valid ? (target-measured)*.01 : Double.NaN;
                int v=buf[12]|(buf[13]<<8)|(buf[14]<<16);
                int w=buf[15]|(buf[16]<<8)|(buf[17]<<16);
                double cmd=Signal((v&2047)-1024,-1024,.001);
                Velocity=Signal((v>>11)-4096,-4096,.001);
                double left=Signal((w&4095)-2048,-2048,.05),right=Signal((w>>12)-2048,-2048,.05);
                TrackText=String.Format(L.T("目标 {0}°  实际 {1:F2}°  误差 {2}°   速度 {3:F3}/{4:F3} m/s   轮速 {5:F2}/{6:F2} rad/s  {7}","Target {0}°  actual {1:F2}°  error {2}°   speed {3:F3}/{4:F3} m/s   wheels {5:F2}/{6:F2} rad/s  {7}"),
                    Double.IsNaN(sp)?"—":sp.ToString("F2"),Pitch,valid?error.ToString("F2"):"—",cmd,Velocity,left,right,
                    (Flags&2)==0?L.T("IMU无效","IMU invalid"):(Flags&1)==0?L.T("待机","standby"):valid?L.T("启用","on"):L.T("无效","invalid"));
                Frames++;
                output(String.Format(CultureInfo.InvariantCulture,
                    "{0:O},{1},{2},{3},{4},{5},{6},{7:F2},{8:F2},{9:F2},{10:F3},{11:F3},{12:F2},{13:F2},{14},{15}",
                    DateTime.UtcNow,seq,tick,Flags,Flags&1,(Flags>>1)&1,valid?1:0,sp,Pitch,error,cmd,Velocity,left,right,Missing,Bad));
                return;
            }
            if(buf[1]==0x5c)
            {
                Mode=StreamMode.Wheel;
                ulong bits=BitConverter.ToUInt64(buf,8);
                double x=Signal((int)(bits&1023)-512,-512,.005);
                double y=Signal((int)((bits>>10)&1023)-512,-512,.005);
                double z=Signal((int)((bits>>20)&1023)-512,-512,.005);
                double l=Signal((int)((bits>>30)&8191)-4096,-4096,.025);
                double r=Signal((int)((bits>>43)&8191)-4096,-4096,.025);
                Battery=Signal(buf[15],255,.04);
                double pl=Signal(unchecked((sbyte)buf[16]),-128,1),pr=Signal(unchecked((sbyte)buf[17]),-128,1);
                Pitch=Velocity=Gx=Double.NaN;
                WheelText=String.Format(L.T("加速度 {0:F3} / {1:F3} / {2:F3} g   轮速 {3:F3} / {4:F3} rad/s   {5:F2} V   PWM {6}/{7}% {8}","Accel {0:F3} / {1:F3} / {2:F3} g   wheels {3:F3} / {4:F3} rad/s   {5:F2} V   PWM {6}/{7}% {8}"),
                    x,y,z,l,r,Battery,pl,pr,(Flags&2)==0?L.T("IMU无效","IMU invalid"):(Flags&1)==0?L.T("关闭","off"):L.T("启用","on"));
                Frames++;
                output(String.Format(CultureInfo.InvariantCulture,
                    "{0:O},{1},{2},{3},{4},{5},{6:F3},{7:F3},{8:F3},{9:F3},{10:F3},{11:F2},{12},{13},{14},{15}",
                    DateTime.UtcNow,seq,tick,Flags,Flags&1,(Flags>>1)&1,x,y,z,l,r,Battery,pl,pr,Missing,Bad));
                return;
            }
            if(fast)
            {
                Pitch=Signal(BitConverter.ToInt16(buf,8),-32768,.01);
                Gx=Signal(BitConverter.ToInt16(buf,10),-32768,.1);
                Velocity=Signal(BitConverter.ToInt16(buf,12),-32768,.001);
                Battery=Double.NaN;
                Frames++;
                output(String.Format(CultureInfo.InvariantCulture,
                    "{0:O},{1},{2},{3},{4},{5},{6:F2},{7:F1},{8:F3},{9:F3},{10:F2},{11},{12},{13},{14}",
                    DateTime.UtcNow,seq,tick,Flags,Flags&1,(Flags>>1)&1,Pitch,Gx,
                    Signal(unchecked((sbyte)buf[14]),-128,.007),Velocity,Signal(unchecked((sbyte)buf[15]),-128,.15),
                    Signal(unchecked((sbyte)buf[16]),-128,1),Signal(unchecked((sbyte)buf[17]),-128,1),Missing,Bad));
                return;
            }
            Sample(false,seq,tick,BitConverter.ToSingle(buf,56),BitConverter.ToSingle(buf,60),
                BitConverter.ToSingle(buf,52),Double.NaN);
            ControlMax=BitConverter.ToUInt16(buf,14); MotorMax=buf[196];
            var row=new StringBuilder(720);
            row.AppendFormat(CultureInfo.InvariantCulture,"{0:O},{1},{2},{3},{4},{5},{6},{7},{8}",DateTime.UtcNow,
                seq,tick,BitConverter.ToUInt16(buf,12),ControlMax,MotorMax,BitConverter.ToUInt16(buf,6),buf[197],Flags);
            for(int bit=0;bit<8;bit++) row.Append(',').Append((Flags>>bit)&1);
            for(int i=0;i<45;i++)
            {
                float x=BitConverter.ToSingle(buf,16+4*i);
                if(i==7) Pitch=x;
                if(i==14) Battery=x;
                if(i==26) Velocity=x;
                row.Append(',').Append(x.ToString("R",CultureInfo.InvariantCulture));
            }
            Frames++;
            output(row.Append(',').Append(Missing).Append(',').Append(Bad).ToString());
        }
    }

    // File IO and reconstruction stay off both the BLE callback and control window.
    sealed class Recorder : IDisposable
    {
        struct Block { public byte[] Data; public int At; }
        readonly BlockingCollection<Block> inbox=new BlockingCollection<Block>(256);
        readonly Decoder decoder=new Decoder();
        readonly System.Collections.Generic.Queue<YawPoint> pendingYaw=new System.Collections.Generic.Queue<YawPoint>();
        readonly System.Collections.Generic.Queue<PitchPoint> pendingPitch=new System.Collections.Generic.Queue<PitchPoint>();
        readonly System.Collections.Generic.Queue<Position> poses=new System.Collections.Generic.Queue<Position>();
        public volatile string MarkFile;
        public Position[] DrainPose(){
            lock(poses){var result=poses.ToArray();poses.Clear();return result;}
        }
        public PitchPoint[] DrainPitch(){
            lock(pendingPitch){var result=pendingPitch.ToArray();pendingPitch.Clear();return result;}
        }
        public YawPoint[] DrainYaw()
        {
            lock(pendingYaw) {
                var points=pendingYaw.ToArray();
                pendingYaw.Clear();
                return points;
            }
        }
        readonly string directory;
        readonly Thread worker;
        readonly int start=Environment.TickCount;
        int dropped,blocks,bytes;
        volatile int rawAt,validAt,readyAt;
        volatile bool closed,ready,hasData,hasFrame;
        volatile string failure,summary=L.T("等待 FFF1 数据","Waiting for FFF1 data");
        public volatile string Detail=L.T("首帧校验通过后自动记录 CSV","CSV recording starts with the first valid frame");
        public volatile string FileName;
        public volatile StreamMode Mode;
        public volatile string Rate=L.T("等待数据","No data yet");
        int rateAt,rateFrames;
        StreamMode rateMode;
        public volatile int IntervalUnits=0;
        public volatile string Preference="pending";
        public volatile int Writes=0;
        public volatile string EndReason="";
        public Recorder(string directory)
        {
            this.directory=directory;
            worker=new Thread(Consume){Name="BLE CSV", IsBackground=false};
            worker.Start();
        }
        public void Subscribed()
        {
            readyAt=Environment.TickCount;
            ready=true;
        }
        public void Receive(byte[] data)
        {
            if(closed || data.Length==0) return;
            int now=Environment.TickCount;
            rawAt=now;
            hasData=true;
            Interlocked.Increment(ref blocks);
            Interlocked.Add(ref bytes,data.Length);
            try { if(!inbox.TryAdd(new Block{Data=data,At=now})) Interlocked.Increment(ref dropped); }
            catch(InvalidOperationException) {}
        }
        public void Dispose()
        {
            if(closed) return;
            closed=true; inbox.CompleteAdding();
        }
        public bool Finished(int ms) { return worker.Join(ms); }
        static uint Age(int now,int then) { return unchecked((uint)(now-then)); }
        public static string Timeout(int now,int raw,int valid,int queued)
        {
            if(Age(now,valid)<=1500u) return null;
            if(Age(now,raw)>1500u) return L.T("回传超时，电脑未收到新的 FFF1 数据","Timeout: no new FFF1 data");
            if(queued>0) return L.T("回传超时，电脑接收队列有积压","Timeout: the PC receive queue is backed up");
            return L.T("回传超时，仍有蓝牙数据，未拼出有效新帧","Timeout: data arrives but no valid frame");
        }
        public string Display(out bool alarm)
        {
            alarm=true;
            string error=failure;
            if(error!=null) return error;
            if(ready)
            {
                int valid=hasFrame?validAt:readyAt;
                int raw=hasData?rawAt:readyAt;
                string warning=Timeout(Environment.TickCount,raw,valid,inbox.Count);
                if(warning!=null) return warning;
            }
            alarm=false;
            return summary;
        }
        StreamWriter Open(string name,string header)
        {
            var stream=new StreamWriter(new FileStream(Path.Combine(directory,name),FileMode.CreateNew,
                FileAccess.Write,FileShare.Read),new UTF8Encoding(true));
            stream.WriteLine(header);
            return stream;
        }
        void Trace(StreamWriter log)
        {
            bool rawSeen=hasData,frameSeen=hasFrame;
            int raw=rawAt,valid=validAt;
            int now=Environment.TickCount;
            int count=Volatile.Read(ref blocks),total=Volatile.Read(ref bytes);
            int lost=Volatile.Read(ref dropped);
            int interval=IntervalUnits;
            string ms=interval==0 ? "" : (interval*1.25).ToString(CultureInfo.InvariantCulture);
            log.WriteLine(String.Format(CultureInfo.InvariantCulture,
                "{0:O},{1},{2},{3},{4},{5},{6},{7},{8},{9},{10},{11},{12},{13},{14},{15},{16},{17}",
                DateTime.UtcNow,Age(now,start),ready?1:0,Preference,ms,count,total,decoder.Headers,
                decoder.Frames,decoder.Missing,decoder.Bad,lost,inbox.Count,
                rawSeen?Age(now,raw).ToString():"",frameSeen?Age(now,valid).ToString():"",Writes,EndReason,Mode));
            log.Flush();
            if(Mode!=StreamMode.Unknown && Age(now,rateAt)>=1000)
            {
                Rate=String.Format(L.T("实收 {0:F1} 帧/秒","{0:F1} frames/s"),(decoder.Frames-rateFrames)*1000.0/Age(now,rateAt));
                rateAt=now; rateFrames=decoder.Frames;
            }
            Detail=String.Format(L.T("已存 {0} 帧   缺号 {1}   校验失败 {2}   丢块 {3}   收到 {4} B   BLE {5}","Saved {0}   missing {1}   bad CRC {2}   dropped {3}   {4} B   BLE {5}"),
                decoder.Frames,decoder.Missing,decoder.Bad,lost,total,interval==0?L.T("未知","?"):ms+" ms");
            if(Mode==StreamMode.Full) Detail+=String.Format(L.T("   电机 {0} ms / 控制 {1} µs","   motor {0} ms / control {1} µs"),decoder.MotorMax,decoder.ControlMax);
        }
        void Consume()
        {
            StreamWriter full=null,fast=null,wheel=null,track=null,yaw=null,pose=null,lineLog=null,loopLog=null,motorLog=null,pitchLog=null;
            try
            {
                Directory.CreateDirectory(directory);
                var suffix=DateTime.Now.ToString("yyyyMMdd_HHmmss_fff",CultureInfo.InvariantCulture)+
                    "_"+Guid.NewGuid().ToString("N").Substring(0,6)+".csv";
                using(var log=Open("link_"+suffix,
                    "utc,elapsed_ms,subscribed,preference,interval_ms,blocks,bytes,headers,frames,seq_missing,crc_bad,dropped,queued,raw_age_ms,valid_age_ms,tx_writes,end_reason,mode"))
                {
                    Trace(log);
                    int last=Environment.TickCount;
                    while(!inbox.IsCompleted)
                    {
                        Block block;
                        int wait=Math.Max(0,1000-(int)Age(Environment.TickCount,last));
                        if(inbox.TryTake(out block,wait))
                        {
                            decoder.Feed(block.Data,row=>{
                                validAt=block.At; hasFrame=true;
                                bool yawOnly=decoder.Mode==StreamMode.Yaw;
                                lock(pendingYaw){
                                    if(pendingYaw.Count==100)pendingYaw.Dequeue();
                                    pendingYaw.Enqueue(decoder.Point);
                                }
                                if(decoder.YawRow!=null)
                                {
                                    if(yaw==null) yaw=Open("yaw_"+suffix,YawPoint.Header);
                                    yaw.WriteLine(decoder.YawRow); yaw.Flush();
                                }
                                if(decoder.Mode==StreamMode.Pose || decoder.Mode==StreamMode.Line){
                                    bool trial=decoder.Mode==StreamMode.Line;
                                    // 诊断帧没有位置，不能当成一帧新的位置给心跳续期。
                                    if(trial && decoder.MotorRow){
                                        if(motorLog==null)motorLog=Open("motor_"+suffix,Decoder.MotorHeader);
                                        motorLog.WriteLine(row);motorLog.Flush();return;
                                    }
                                    if(trial && decoder.Location==null){
                                        if(loopLog==null)loopLog=Open("loop_"+suffix,"utc,seq,board_ms,state,motor,imu_valid,speed_sp_m_s,speed_m_s,speed_integral_m,pitch_sp_deg,pitch_deg");
                                        loopLog.WriteLine(row);loopLog.Flush();return;
                                    }
                                    if(trial && lineLog==null)lineLog=Open("line_"+suffix,Position.Header+Position.LineHeader);
                                    if(!trial && pose==null)pose=Open("pose_"+suffix,Position.Header);
                                    MarkFile=Path.Combine(directory,(trial?"line_marks_":"marks_")+suffix);
                                    var stream=trial?lineLog:pose;
                                    stream.WriteLine(row);stream.Flush();
                                    lock(poses){
                                        if(poses.Count>=250) poses.Dequeue();
                                        poses.Enqueue(decoder.Location);
                                    }
                                    if(rateMode!=decoder.Mode){
                                        rateMode=decoder.Mode;rateAt=block.At;rateFrames=decoder.Frames;Rate=L.T("测量中","measuring");
                                    }
                                    FileName=(trial?"line_":"pose_")+suffix;
                                    summary=(trial?L.T("路线模式    ","Route mode    "):L.T("位置轨迹    ","Position    "))+((decoder.Flags&1)!=0?L.T("电机启用","motors on"):L.T("电机关闭","motors off"))+"    "+FileName;
                                    Mode=decoder.Mode;return;
                                }
                                lock(poses) poses.Clear();
                                if(decoder.Mode==StreamMode.Pitch){
                                    if(pitchLog==null) pitchLog=Open("pitch_"+suffix,PitchPoint.Header);
                                    pitchLog.WriteLine(row);pitchLog.Flush();
                                    lock(pendingPitch){
                                        if(pendingPitch.Count>=125) pendingPitch.Dequeue();
                                        pendingPitch.Enqueue(decoder.Comparison);
                                    }
                                    if(rateMode!=StreamMode.Pitch){
                                        rateMode=StreamMode.Pitch;rateAt=block.At;rateFrames=decoder.Frames;Rate=L.T("测量中","measuring");
                                    }
                                    FileName="pitch_"+suffix;
                                    summary=decoder.Comparison.Status()+"    "+FileName;
                                    Mode=StreamMode.Pitch;return;
                                }
                                lock(pendingPitch) pendingPitch.Clear();
                                bool high=decoder.Mode==StreamMode.Fast;
                                bool diag=decoder.Mode==StreamMode.Wheel;
                                bool tracking=decoder.Mode==StreamMode.Track;
                                if(tracking && track==null) track=Open("track_"+suffix,Decoder.TrackHeader);
                                if(diag && wheel==null) wheel=Open("wheel_"+suffix,Decoder.WheelHeader);
                                if(high && fast==null) fast=Open("fast_"+suffix,Decoder.FastHeader);
                                if(!yawOnly && !tracking && !diag && !high && full==null) full=Open("car_"+suffix,Decoder.Header);
                                StreamWriter file=tracking?track:diag?wheel:high?fast:full;
                                if(!yawOnly) {file.WriteLine(row); file.Flush();}
                                if(rateMode!=decoder.Mode)
                                {
                                    FileName=(yawOnly?"yaw_":tracking?"track_":diag?"wheel_":high?"fast_":"car_")+suffix;
                                    rateMode=decoder.Mode; rateAt=block.At; rateFrames=decoder.Frames;
                                    Rate=L.T("测量中","measuring");
                                }
                                summary=yawOnly?String.Format(L.T("航向实验    电机{0}    IMU {1}    车端初始零偏 {2}    {3}","Heading    motors {0}    IMU {1}    car bias {2}    {3}"),
                                    (decoder.Flags&1)!=0?L.T("启用","on"):L.T("关闭","off"),(decoder.Flags&2)!=0?L.T("有效","OK"):L.T("无效","invalid"),
                                    Double.IsNaN(decoder.Point.InitialBias)?"—":decoder.Point.InitialBias.ToString("F3")+" °/s", FileName):tracking?decoder.TrackText:diag?decoder.WheelText:String.Format(L.T("俯仰 {0:F2}°     车速 {1:F3} m/s     {2}     电机{3}     {4}","Pitch {0:F2}°     speed {1:F3} m/s     {2}     motors {3}     {4}"),
                                    decoder.Pitch,decoder.Velocity,high?String.Format(L.T("角速度 {0:F1} °/s","rate {0:F1} °/s"),decoder.Gx):String.Format(L.T("电压 {0:F2} V","battery {0:F2} V"),decoder.Battery),(decoder.Flags&1)!=0?L.T("已启用","on"):L.T("未启用","off"),
                                    (decoder.Flags&2)!=0?"":L.T("IMU 数据无效","IMU data invalid"));
                                Mode=decoder.Mode;
                            });
                        }
                        if(Age(Environment.TickCount,last)>=1000u)
                        {
                            Trace(log);
                            last=Environment.TickCount;
                        }
                    }
                    Trace(log);
                }
            }
            catch(Exception e) { Detail=e.Message; failure=L.T("记录失败","Recording failed"); }
            finally
            {
                foreach(var file in new[]{full,fast,wheel,track,yaw,pose,lineLog,loopLog,motorLog,pitchLog})
                    if(file!=null) try {file.Dispose();} catch(IOException e) {Detail=e.Message; failure=L.T("保存失败","Save failed");}
            }
        }
    }
}
