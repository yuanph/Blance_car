using System;
using System.Collections.Generic;
namespace CarRemote {
    // 手动开车时记下走过的路线。只看车回传的位置，不碰界面和蓝牙。
    sealed class RouteRecorder {
        public enum End { None, Gap, MotorOff, Origin, Full }
        // 平衡车停着也会前后轻晃。记录点像被一根 4 厘米的绳子拖着走，晃动幅度小于绳长就不动。
        const double Leash=.04;
        const double BackLimit=.20;    // 朝相反方向走超过这么远，才认为车真的换了方向（前进变倒车，或倒车变前进）
        const double JumpLimit=.35;    // 两帧之间位置跳这么远，数据不可信
        const uint GapMs=800;          // 这么久没收到位置，中间走过哪里就不知道了
        public const double MaxLength=12.4; // 车里最多存 128 个点，每 10 厘米一个
        public readonly List<double> X=new List<double>(),Y=new List<double>();
        public double Length {get;private set;}
        Position previous;
        double dragX,dragY,back;
        int way=1;                     // 1 = 正在往前开，-1 = 正在倒车
        readonly List<int> turns=new List<int>(); // 换方向的地方是第几个记录点

        public void Start(Position origin){
            X.Clear();Y.Clear();turns.Clear();Length=0;back=0;way=1;
            previous=origin;dragX=origin.X;dragY=origin.Y;
        }
        double LastX {get{return X.Count>0?X[X.Count-1]:0;}}
        double LastY {get{return Y.Count>0?Y[Y.Count-1]:0;}}
        static double Hypot(double a,double b){return Math.Sqrt(a*a+b*b);}
        void Append(double x,double y){
            Length+=Hypot(x-LastX,y-LastY);X.Add(x);Y.Add(y);
        }
        public End Add(Position p){
            if(p==null || previous==null)return End.None;
            if(p.Origin!=previous.Origin)return End.Origin;
            uint dt=unchecked(p.Ms-previous.Ms);
            if(dt==0)return End.None;
            if(!p.Ready || p.Gap || dt>GapMs || Hypot(p.X-previous.X,p.Y-previous.Y)>JumpLimit)return End.Gap;
            if((p.Flags&1)==0)return End.MotorOff;
            previous=p;
            double dx=p.X-dragX,dy=p.Y-dragY,d=Hypot(dx,dy);
            if(d<=Leash)return End.None;
            double step=d-Leash;
            dragX+=dx/d*step;dragY+=dy/d*step;
            double a=p.Yaw*Math.PI/180,hx=way*Math.Cos(a),hy=way*Math.Sin(a);
            if((dx*hx+dy*hy)/d<-.5){           // 移动方向和现在的行驶方向相反
                back+=step;
                if(back<=BackLimit)return End.None;
                // 车确实换了方向（例如倒车调头）。倒的这一段也记进路线，重走时车先转身，再往前开过去。
                way=-way;
                if(X.Count>0)turns.Add(X.Count-1);
            }else{
                double gx=dragX-LastX,gy=dragY-LastY,g=Hypot(gx,gy);
                // 倒了一小段又往前时，先走回原来的位置，再继续记新点。
                if(g<.02 || gx*hx+gy*hy<-.5*g)return End.None;
            }
            back=0;
            Append(dragX,dragY);
            return Length>=MaxLength?End.Full:End.None;
        }
        // 结束时补上最后几厘米（记录点比车落后一个绳长），再整理成车能走的点。
        public Route Finish(out string note){
            if(previous!=null){
                double gx=previous.X-LastX,gy=previous.Y-LastY,g=Hypot(gx,gy),a=previous.Yaw*Math.PI/180;
                if(g>.02 && g<Leash+.04 && way*(gx*Math.Cos(a)+gy*Math.Sin(a))>.7*g)Append(previous.X,previous.Y);
                previous=null;
            }
            return Route.Build(new List<double>(X),new List<double>(Y),out note,turns);
        }
    }

    // 主页“路线”一栏的流程：录制、画线、重走。锁定、发指令这些动作由主窗口传进来。
    sealed class RouteSession {
        public enum Step { Idle, ZeroRecord, Recording, ZeroDraw, ZeroRun, Running }
        const long ZeroTimeout=3000;
        const long SettleMs=800;      // 设原点后车端要攒约 0.4 秒位置，才肯认为车是稳的
        const int Moving=15,MaxRetries=3;
        public Action Lock,Zero;
        public Func<bool> Arm,RunActive,StartRun;
        public Func<int,string> StateName;
        public Step Now {get;private set;}
        public readonly RouteRecorder Recorder=new RouteRecorder();
        public Route Recorded;        // 录出来的那条路线，用来区分“重走”和“走画的线”
        public Func<string> Note;     // 最近一次操作的结果，切换语言时重新取
        Position latest,origin;
        int originBefore,retries,state;
        long deadline,startAt;

        public bool Waiting {get{return Now==Step.ZeroRecord || Now==Step.ZeroDraw || Now==Step.ZeroRun;}}
        public void Reset(){Now=Step.Idle;latest=origin=null;Note=null;}
        public void Record(long now){Begin(Step.ZeroRecord,now);}
        public void Draw(long now){DrawnPath.Current=null;Begin(Step.ZeroDraw,now);}
        public void Run(long now){retries=0;Begin(Step.ZeroRun,now);}
        // 先把车现在的位置和朝向设成起点。车端确认之后才做下一步。
        void Begin(Step step,long now){
            if(latest==null)return;
            Now=Step.Idle;Note=null;
            Lock();
            originBefore=latest.Origin;origin=null;
            Now=step;deadline=now+ZeroTimeout;
            Zero();
        }
        // 点“停止录制”。
        public void StopRecording(){
            if(Now!=Step.Recording)return;
            Finish(RouteRecorder.End.None);
            Lock();
        }
        // 空格、切换窗口、停车按钮。
        public void Interrupt(){
            if(Now==Step.Recording){Finish(RouteRecorder.End.None);return;}
            if(Now==Step.Idle)return;
            Now=Step.Idle;
            Note=()=>L.T("已停下。","Stopped.");
        }
        void Fail(Func<string> why){Now=Step.Idle;Note=why;}
        void Finish(RouteRecorder.End why){
            Now=Step.Idle;
            string ignored;
            var route=Recorder.Finish(out ignored);
            Func<string> reason=()=>
                why==RouteRecorder.End.Gap?L.T("位置数据断了一下，录制已结束。\n","Position data dropped out, recording ended.\n"):
                why==RouteRecorder.End.MotorOff?L.T("电机已关闭，录制结束。\n","Motors off, recording ended.\n"):
                why==RouteRecorder.End.Origin?L.T("原点变了，录制已结束。\n","Origin changed, recording ended.\n"):
                why==RouteRecorder.End.Full?L.T("到了长度上限，录制已结束。\n","Length limit reached, recording ended.\n"):"";
            if(route==null){
                Note=()=>reason()+L.T("开的距离太短（至少 30 厘米），请重新录。","Too short (30 cm at least). Please record again.");
                return;
            }
            DrawnPath.Current=Recorded=route;
            Note=()=>reason()+L.T("录好了。关掉电机，把车搬回起点、朝向摆回原样，开电机后点“开始重走”。",
                "Saved. Motors off, put the car back at the start facing the same way, motors on, then press Replay.");
        }
        public void Update(Position[] points,bool stale,long now){
            foreach(var p in points){
                latest=p;state=p.State;
                if(Waiting && origin==null && p.Origin!=originBefore && p.Ready && !p.Gap && p.X*p.X+p.Y*p.Y<=.0025){
                    origin=p;startAt=now+SettleMs;
                    if(Now==Step.ZeroRecord){StartRecording();continue;}
                    if(Now==Step.ZeroDraw){
                        Now=Step.Idle;
                        Note=()=>L.T("在地图上从红点按住鼠标，画到终点再松开。","Drag on the map from the red dot to where you want to end.");
                    }
                    continue;
                }
                if(Now==Step.Recording){
                    var why=Recorder.Add(p);
                    // 录制自己结束时把车停下。不然人还在开，很容易没发现后面的路没录上。
                    if(why!=RouteRecorder.End.None){Finish(why);Lock();}
                }
            }
            if(Now==Step.Recording && stale){Finish(RouteRecorder.End.Gap);Lock();}
            if(Waiting && origin==null && now>=deadline)
                Fail(()=>L.T("车没有确认起点。等车站稳后再点一次。","The car did not confirm the start point. Wait until it is steady and try again."));
            if(Now==Step.ZeroRun && origin!=null && now>=startAt){
                if(StartRun())Now=Step.Running;
                else Fail(()=>L.T("现在不能出发：请确认车已站起并静止。","Cannot start: make sure the car is balancing and still."));
            }else if(Now==Step.Running && !RunActive()){
                if(state==Moving && retries<MaxRetries){retries++;Now=Step.ZeroRun;startAt=now+SettleMs;}
                else{
                    int final=state;
                    Now=Step.Idle;
                    Note=()=>StateName(final);
                }
            }
        }
        void StartRecording(){
            if((origin.Flags&1)==0){Fail(()=>L.T("请先按车身键让车站起来，再录制。","Press the key on the car so it stands up, then record."));return;}
            Recorder.Start(origin);
            DrawnPath.Current=null;
            if(!Arm()){Fail(()=>L.T("现在不能启用遥控。","Remote control cannot be enabled right now."));return;}
            Now=Step.Recording;
        }
    }
}
