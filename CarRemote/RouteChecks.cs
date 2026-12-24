using System;
using System.Drawing;
using System.Windows.Forms;
using System.Collections.Generic;
namespace CarRemote {
    // 手画路线的离线检查，不连蓝牙。由 --self-test 调用。
    static class RouteChecks {
        static void Check(bool ok,string what){if(!ok)throw new Exception("FAIL route: "+what);}
        static Route Stroke(Func<double,double> x,Func<double,double> y,int samples,out string note){
            var sx=new List<double>();var sy=new List<double>();
            for(int i=1;i<=samples;i++){double k=(double)i/samples;sx.Add(x(k));sy.Add(y(k));}
            return Route.Build(sx,sy,out note);
        }

        // ---- 路线重走：录制和流程 ----
        static Position At(uint ms,double x,double y,double yaw,int origin=1,int state=0,bool motor=true){
            var b=new byte[20];b[1]=0x61;
            BitConverter.GetBytes((short)Math.Round(x*1000)).CopyTo(b,8);
            BitConverter.GetBytes((short)Math.Round(y*1000)).CopyTo(b,10);
            BitConverter.GetBytes((ushort)(state<<12)).CopyTo(b,14);
            BitConverter.GetBytes((short)Math.Round(yaw*100)).CopyTo(b,16);
            return new Position(b,ms,(int)(ms/40),(motor?1:0)|2|(origin<<4));
        }
        static double Sway(uint ms){return .012*Math.Sin(ms*.001*2*Math.PI*1.3);}
        // 从 x0 开到 x1（沿 X 轴，车头朝前），带平衡晃动。返回第一个让录制结束的原因。
        static RouteRecorder.End Drive(RouteRecorder r,ref uint ms,double x0,double x1){
            int steps=(int)Math.Ceiling(Math.Abs(x1-x0)/.006);
            for(int i=1;i<=steps;i++){
                ms+=40;
                var why=r.Add(At(ms,x0+(x1-x0)*i/steps+Sway(ms),0,0));
                if(why!=RouteRecorder.End.None)return why;
            }
            return RouteRecorder.End.None;
        }
        static void ReplayChecks(Action<string> log){
            string note;var r=new RouteRecorder();uint ms=1000;
            r.Start(At(ms,0,0,0));
            for(int i=0;i<200;i++){ms+=40;r.Add(At(ms,Sway(ms),0,0));}
            Check(r.Length==0 && r.Finish(out note)==null,"swaying in place records nothing");
            r.Start(At(ms,0,0,0));
            Check(Drive(r,ref ms,0,1)==RouteRecorder.End.None,"forward drive keeps recording");
            var route=r.Finish(out note);
            Check(route!=null && Math.Abs(route.Length-1)<.05 && Math.Abs(route.EndX-1)<.05,"forward drive length");
            // 倒一小段（10 厘米）再往前：不多记。
            r.Start(At(ms,0,0,0));Drive(r,ref ms,0,1);Drive(r,ref ms,1,.9);Drive(r,ref ms,.9,1.3);
            route=r.Finish(out note);
            Check(route!=null && Math.Abs(route.Length-1.3)<.06,"short back up is ignored");
            // 倒车超过 20 厘米：继续录，倒的这一段也在路线里。
            r.Start(At(ms,0,0,0));Drive(r,ref ms,0,1);
            Check(Drive(r,ref ms,1,.5)==RouteRecorder.End.None,"reversing keeps recording");
            route=r.Finish(out note);
            Check(route!=null && route.Length>1.35 && route.Length<1.55 && Math.Abs(route.EndX-.5)<.08,"reversed part is recorded");
            // 倒车以后再往前开，照样录。
            r.Start(At(ms,0,0,0));Drive(r,ref ms,0,1);Drive(r,ref ms,1,.5);
            Check(Drive(r,ref ms,.5,1.2)==RouteRecorder.End.None,"forward again keeps recording");
            route=r.Finish(out note);
            Check(route!=null && route.Length>1.9 && route.Length<2.25 && Math.Abs(route.EndX-1.2)<.08,"forward after reversing");
            r.Start(At(ms,0,0,0));Check(r.Add(At(ms+1000,0,0,0))==RouteRecorder.End.Gap,"data gap");
            r.Start(At(ms,0,0,0));Check(r.Add(At(ms+40,0,0,0,1,0,false))==RouteRecorder.End.MotorOff,"motor off");
            r.Start(At(ms,0,0,0));Check(r.Add(At(ms+40,0,0,0,2))==RouteRecorder.End.Origin,"origin change");

            int locks=0,zeros=0,arms=0,starts=0;bool active=false;long now=0;
            var session=new RouteSession{Lock=()=>locks++,Zero=()=>zeros++,Arm=()=>{arms++;return true;},
                StartRun=()=>{starts++;active=true;return true;},RunActive=()=>active,StateName=s=>"state "+s};
            Action<Position> feed=p=>{now+=40;session.Update(new[]{p},false,now);};
            feed(At(ms+=40,0,0,0));
            session.Record(now);
            Check(locks==1 && zeros==1 && session.Now==RouteSession.Step.ZeroRecord,"record locks and sets origin");
            feed(At(ms+=40,0,0,0));Check(arms==0,"waits for the new origin");
            feed(At(ms+=40,0,0,0,2));Check(arms==1 && session.Now==RouteSession.Step.Recording,"arms after origin");
            for(int i=1;i<=170;i++)feed(At(ms+=40,.006*i,0,0,2));
            session.StopRecording();
            Check(session.Now==RouteSession.Step.Idle && session.Recorded!=null && DrawnPath.Current==session.Recorded &&
                Math.Abs(session.Recorded.Length-1)<.06,"recorded route is kept");
            session.Run(now);
            feed(At(ms+=40,0,0,0,3));
            for(int i=0;i<15;i++)feed(At(ms+=40,0,0,0,3));
            Check(starts==0,"waits for the car to settle before starting");
            for(int i=0;i<10;i++)feed(At(ms+=40,0,0,0,3));
            Check(starts==1 && session.Now==RouteSession.Step.Running,"starts the run");
            active=false;feed(At(ms+=40,0,0,0,3,15));
            for(int i=0;i<25;i++)feed(At(ms+=40,0,0,0,3,15));
            Check(starts==2,"retries when the car was still moving");
            active=false;feed(At(ms+=40,1,0,0,3,5));
            Check(session.Now==RouteSession.Step.Idle && session.Note()=="state 5","reports the result");
            session.Record(now);
            for(int i=0;i<90;i++)feed(At(ms+=40,0,0,0,3));
            Check(session.Now==RouteSession.Step.Idle && session.Note!=null && arms==1,"gives up if origin is not confirmed");
            session.Record(now);feed(At(ms+=40,0,0,0,4,0,false));
            Check(session.Now==RouteSession.Step.Idle && arms==1,"does not record with motors off");
            session.Record(now);feed(At(ms+=40,0,0,0,5));
            int before=locks;feed(At(ms+=40,0,0,0,5,0,false));
            Check(session.Now==RouteSession.Step.Idle && locks==before+1,"stops the car when recording ends by itself");
            DrawnPath.Current=DrawnPath.Following=null;
            log("PASS recording filters sway, keeps reversing, record and replay steps");
        }
        public static void Run(Action<string> log){
            string note;
            var straight=Stroke(k=>1.6*k,k=>0,40,out note);
            Check(straight!=null && straight.Count==17 && straight.Heading==0,"straight shape");
            Check(Math.Abs(straight.Length-1.6)<.001 && straight.EndX==1.6 && straight.EndY==0,"straight size");
            Check(straight.Chunk(0)=="P0000000000A00067F2\n" && straight.Chunk(16).Length==20,"packet text "+straight.Chunk(0).Trim());
            Check(Stroke(k=>.1*k,k=>0,5,out note)==null,"too short is rejected");
            var longLine=Stroke(k=>20*k,k=>0,400,out note);
            Check(longLine!=null && longLine.Count==Route.MaxPoints && longLine.Length<12.6,"too long is cut");
            // 手抖：左右各偏 1.5 cm，整理后应基本是直线。
            int flip=0;
            var shaky=Stroke(k=>1.6*k,k=>(flip++%2==0?.015:-.015),120,out note);
            double worst=0;for(int i=2;i<shaky.Count-2;i++)worst=Math.Max(worst,Math.Abs(shaky.Y(i)));
            Check(worst<=.01,"jitter is smoothed "+worst);
            // 闭合圆：刚出发时不能把终点当成当前位置。
            var loop=Stroke(k=>.6*Math.Sin(2*Math.PI*k),k=>.6*(1-Math.Cos(2*Math.PI*k)),200,out note).Fresh();
            double left,cross;
            loop.Measure(0,0,out left,out cross);Check(left>loop.Length-.05,"loop start");
            for(int i=0;i<=100;i++){
                double a=2*Math.PI*i/100;
                loop.Measure(.6*Math.Sin(a),.6*(1-Math.Cos(a)),out left,out cross);
                Check(Math.Abs(cross)<.05,"loop cross");
            }
            Check(left<.05,"loop end");
            log("PASS route shaping, packet format, loop progress");

            var sent=new List<Frame>();
            using(var map=new PosePanel(()=>{}))
            using(var panel=new LinePanel(f=>sent.Add(f),()=>{})){
                var input=new byte[20];input[1]=0x61;uint ms=100;int seq=1;
                Action<int,int,int> echo=(state,mm,config)=>{
                    ms+=40;seq++;
                    BitConverter.GetBytes((short)mm).CopyTo(input,12);
                    BitConverter.GetBytes((ushort)(config|(state<<12))).CopyTo(input,14);
                    panel.UpdateData(new[]{new Position(input,ms,seq,19)},true,false);
                };
                echo(0,0,0);
                CheckBox draw=null;
                foreach(Control c in panel.Controls)if(c is CheckBox && c.Text=="走画的线")draw=(CheckBox)c;
                DrawnPath.Current=null;draw.Checked=true;
                // 鼠标：从红点向上画约 1.2 m。图上 1 格约 53 像素。
                map.BeginStroke(new Point(182,202));
                for(int i=1;i<=20;i++)map.MoveStroke(new Point(182,202-4*i));
                map.EndStroke(new Point(182,122));
                var route=DrawnPath.Current;
                Check(route!=null && Math.Abs(route.Length-1.2)<.03 && route.Heading==0,"mouse stroke");
                echo(0,0,0);panel.BeginTrial();
                Check(sent.Count==1 && sent[0].ToString()==route.Chunk(0) && panel.Active,"first packet");
                echo(0,2,route.Sum(2)^1);Check(sent.Count==1,"wrong checksum is not accepted");
                for(int n=2;n<route.Count;n+=2){
                    echo(0,n,route.Sum(n));
                    Check(sent[sent.Count-1].ToString()==route.Chunk(n),"next packet "+n);
                }
                int cfg=180+(2<<9);
                echo(0,route.Count,route.Sum(route.Count));
                string start=sent[sent.Count-1].ToString();
                Check(start.StartsWith("L"+route.Count.ToString("X4")+(cfg|2048|(1<<12)).ToString("X4")),"start command "+start.Trim());
                echo(1,route.Count,cfg);
                Check(sent[sent.Count-1].ToString().StartsWith("K") && panel.Active,"heartbeat");
                BitConverter.GetBytes((short)600).CopyTo(input,8);BitConverter.GetBytes((short)30).CopyTo(input,10);
                BitConverter.GetBytes((short)route.Count).CopyTo(input,12);
                BitConverter.GetBytes((ushort)(cfg|(3<<12))).CopyTo(input,14);
                // 进度只向前一小段一小段地找，所以先给一个中途点。
                BitConverter.GetBytes((short)300).CopyTo(input,8);new Position(input,ms+20,seq,19);
                BitConverter.GetBytes((short)600).CopyTo(input,8);
                var live=new Position(input,ms+40,seq+1,19);
                Check(live.Route!=null && !live.Arc && Math.Abs(live.Remaining-.6)<.03 && Math.Abs(live.Cross-.03)<.005,"live distance to route");
                Check(Math.Abs(live.TargetX-route.EndX)<1e-9,"target is route end");
                echo(5,route.Count,cfg);Check(!panel.Active,"finished");
                draw.Checked=false;DrawnPath.Current=DrawnPath.Following=null;
            }
            log("PASS drawing, packet-by-packet upload, start and progress");
            ReplayChecks(log);
        }
    }
}
