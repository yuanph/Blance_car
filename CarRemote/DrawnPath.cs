using System;
using System.Text;
using System.Globalization;
using System.Collections.Generic;
namespace CarRemote {
    // 手画路线。单位米，X 向前、Y 向左，起点固定为原点。整理好后内容不再改变。
    sealed class Route {
        public const double Spacing=.10;     // 发给小车的点距
        public const double MinLength=.30;
        public const int MaxPoints=126;      // 车端最多 128 个点，约 12.5 m
        public const double SharpRadius=.25; // 比这更急的弯只提示，不拒绝
        readonly double[] x,y,at;
        double progress;                     // 只用于电脑端显示剩余路程
        Route(double[] px,double[] py){
            x=px;y=py;at=new double[x.Length];
            for(int i=1;i<x.Length;i++)at[i]=at[i-1]+Hypot(x[i]-x[i-1],y[i]-y[i-1]);
        }
        public Route Fresh(){return new Route(x,y);}
        public int Count {get{return x.Length;}}
        public double Length {get{return at[at.Length-1];}}
        public double X(int i){return x[i];}
        public double Y(int i){return y[i];}
        public double EndX {get{return x[x.Length-1];}}
        public double EndY {get{return y[y.Length-1];}}
        // 起步方向：看前方约 20 cm 处的点，度，左为正。
        public int Heading {get{int i=Math.Min(2,Count-1);return (int)Math.Round(Math.Atan2(y[i],x[i])*180/Math.PI);}}
        public double MinRadius {get{
            double best=double.PositiveInfinity;
            for(int i=1;i<Count-1;i++){
                double a=Math.Atan2(y[i+1]-y[i],x[i+1]-x[i])-Math.Atan2(y[i]-y[i-1],x[i]-x[i-1]);
                a=Math.Abs(Math.Atan2(Math.Sin(a),Math.Cos(a)));
                if(a>1e-6)best=Math.Min(best,.5*(at[i+1]-at[i-1])/a);
            }
            return best;
        }}
        static double Hypot(double a,double b){return Math.Sqrt(a*a+b*b);}

        // 按固定间距重新取点，保留最后一个点。
        static void Resample(List<double> ax,List<double> ay,double step,out List<double> bx,out List<double> by){
            bx=new List<double>{ax[0]};by=new List<double>{ay[0]};
            double need=step;
            for(int i=1;i<ax.Count;i++){
                double x0=ax[i-1],y0=ay[i-1],d=Hypot(ax[i]-x0,ay[i]-y0);
                while(d>=need && d>0){
                    double t=need/d;
                    x0+=(ax[i]-x0)*t;y0+=(ay[i]-y0)*t;d-=need;need=step;
                    bx.Add(x0);by.Add(y0);
                }
                need-=d;
            }
            double lx=ax[ax.Count-1],ly=ay[ay.Count-1];
            if(Hypot(lx-bx[bx.Count-1],ly-by[by.Count-1])>.03 || bx.Count==1){bx.Add(lx);by.Add(ly);}
            else{bx[bx.Count-1]=lx;by[by.Count-1]=ly;}
        }

        // 一段轨迹：去手抖、等距取点。两个端点保持不动。
        static void Tidy(List<double> ax,List<double> ay,out List<double> cx,out List<double> cy){
            List<double> bx,by;
            Resample(ax,ay,.02,out bx,out by);
            for(int pass=0;pass<3;pass++){
                var sx=new List<double>(bx);var sy=new List<double>(by);
                for(int i=1;i<bx.Count-1;i++){
                    // 靠近两端时缩小窗口，起点和终点保持不动。
                    int w=Math.Min(4,Math.Min(i,bx.Count-1-i));
                    double mx=0,my=0;
                    for(int k=-w;k<=w;k++){mx+=bx[i+k];my+=by[i+k];}
                    sx[i]=mx/(2*w+1);sy[i]=my/(2*w+1);
                }
                bx=sx;by=sy;
            }
            Resample(bx,by,Spacing,out cx,out cy);
        }

        // 把鼠标轨迹整理成路线：接到原点、去手抖、等距取点、取整到厘米。
        // turns 是折返点（录制时换方向的地方）在 stroke 里的序号。分段整理，折返点才不会被磨掉。
        public static Route Build(List<double> strokeX,List<double> strokeY,out string note,List<int> turns=null){
            var ax=new List<double>{0};var ay=new List<double>{0};
            ax.AddRange(strokeX);ay.AddRange(strokeY);
            var ends=new List<int>();
            if(turns!=null)foreach(int i in turns)if(i+1>0 && i+1<ax.Count-1)ends.Add(i+1); // +1：前面补了原点
            ends.Add(ax.Count-1);
            var cx=new List<double>();var cy=new List<double>();
            int from=0;
            foreach(int to in ends){
                if(to<=from)continue;
                List<double> legX,legY;
                Tidy(ax.GetRange(from,to-from+1),ay.GetRange(from,to-from+1),out legX,out legY);
                cx.AddRange(legX);cy.AddRange(legY);
                from=to;
            }
            bool cut=cx.Count>MaxPoints;
            var px=new List<double>();var py=new List<double>();
            for(int i=0;i<cx.Count && px.Count<MaxPoints;i++){
                double qx=Math.Round(cx[i]*100)/100,qy=Math.Round(cy[i]*100)/100;
                if(px.Count>0 && Hypot(qx-px[px.Count-1],qy-py[py.Count-1])<.02)continue;
                px.Add(qx);py.Add(qy);
            }
            if(px.Count<2){note=TooShort;return null;}
            var route=new Route(px.ToArray(),py.ToArray());
            if(route.Length<MinLength){note=TooShort;return null;}
            note=String.Format(L.T("路线 {0:F2} m，{1} 个点{2}","Route {0:F2} m, {1} points{2}"),route.Length,route.Count,
                cut?L.T("（太长，已截断）"," (too long, cut)"):route.MinRadius<SharpRadius?L.T("\n有很急的弯，车可能抄近路","\nVery sharp bend, the car may cut it"):"");
            return route;
        }

        static string TooShort {get{return L.T("线太短，请重画（至少 0.3 m）","Too short, draw again (0.3 m at least)");}}
        static int Cm(double v){return (int)Math.Round(v*100);}
        // 前 n 个点的校验值，和车端算法一致。
        public int Sum(int n){
            var b=new byte[n*4];
            for(int i=0;i<n;i++){
                BitConverter.GetBytes((short)Cm(x[i])).CopyTo(b,4*i);
                BitConverter.GetBytes((short)Cm(y[i])).CopyTo(b,4*i+2);
            }
            return Decoder.Crc(b,b.Length)&2047;
        }
        // 一包两个点，连换行共 20 字节。只有一个点时第二个位置填 800800。
        public string Chunk(int index){
            var s=new StringBuilder("P");
            s.Append(index.ToString("X2",CultureInfo.InvariantCulture));
            for(int i=index;i<index+2;i++)
                s.Append(i<Count?(Cm(x[i])&4095).ToString("X3")+(Cm(y[i])&4095).ToString("X3"):"800800");
            string body=s.ToString();
            return body+Decoder.Crc(Encoding.ASCII.GetBytes(body),body.Length).ToString("X4")+"\n";
        }

        // 车现在走到哪：只从上次位置向前找一小段，路线交叉时不会跳到别处。cross 左偏为正。
        public void Measure(double cx,double cy,out double remaining,out double cross){
            double best=double.MaxValue,bestS=progress,side=0;
            for(int i=0;i<Count-1;i++){
                if(at[i+1]<progress)continue;
                if(at[i]>progress+.40)break;
                double dx=x[i+1]-x[i],dy=y[i+1]-y[i],len=at[i+1]-at[i];
                double t=Math.Max(0,Math.Min(1,((cx-x[i])*dx+(cy-y[i])*dy)/(len*len)));
                double ex=cx-x[i]-t*dx,ey=cy-y[i]-t*dy,d=Hypot(ex,ey);
                if(d<best){best=d;bestS=at[i]+t*len;side=dx*ey-dy*ex;}
            }
            if(bestS>progress)progress=bestS;
            remaining=Length-progress;
            cross=side<0?-best:best;
        }
        public void At(double s,out double px,out double py){
            int i=0;
            while(i<Count-2 && at[i+1]<s)i++;
            double t=Math.Max(0,Math.Min(1,(s-at[i])/(at[i+1]-at[i])));
            px=x[i]+t*(x[i+1]-x[i]);py=y[i]+t*(y[i+1]-y[i]);
        }
    }
    // 画图面板和实验面板之间的共享状态。
    static class DrawnPath {
        public static volatile Route Current;    // 画好、还没发送的路线
        public static volatile Route Following;  // 正在让车走的路线；直线和圆弧时为空
        public static bool Enabled,Editable;
    }
}
