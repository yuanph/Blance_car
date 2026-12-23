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
        }
    }
}
