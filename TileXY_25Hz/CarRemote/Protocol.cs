using System;
using System.Text;
using System.Globalization;
using System.Threading.Tasks;

namespace CarRemote
{
    [Flags]
    enum Pad { None=0, Up=1, Down=2, Left=4, Right=8 }
    enum StreamMode { Unknown, Full, Fast, Wheel, Track, Yaw, Pitch, Pose, Line, ZeroPose, UseA, UseB, UseC, UseD }

    struct Frame
    {
        public readonly int Turn, Move;
        public readonly StreamMode Mode;
        readonly string line;
        // 实验写入和普通移动共用单写入队列，归零能覆盖尚未发出的启动或心跳。
        public Frame(string command):this(){line=command;}
        public static Frame StartLine(int mm,int config,int origin,uint ms){
            string s=String.Format(CultureInfo.InvariantCulture,"L{0:X4}{1:X4}{2:X4}",unchecked((ushort)mm),config|(origin<<12),ms&65535);
            return new Frame(s+Decoder.Crc(Encoding.ASCII.GetBytes(s),13).ToString("X4")+"\n");
        }
        public bool Zero { get { return line==null && Mode==StreamMode.Unknown && Turn == 0 && Move == 0; } }
        public Frame(StreamMode mode):this()
        {
            if((int)mode<1 || (int)mode>(int)StreamMode.UseD) throw new ArgumentException("mode");
            Mode=mode; Turn=Move=0;
        }
        public Frame(int turn, int move):this()
        {
            Mode=StreamMode.Unknown;
            Turn = Math.Max(-100, Math.Min(100, turn));
            Move = Math.Max(-100, Math.Min(100, move));
        }
        public override string ToString()
        {
            if(line!=null)return line;
            if(Mode==StreamMode.Line)return "telem line\n";
            if(Mode==StreamMode.Pose) return "telem pose\n";
            if(Mode==StreamMode.ZeroPose) return "pose zero\n";
            if(Mode==StreamMode.Pitch) return "telem pitch\n";
            if((int)Mode>=(int)StreamMode.UseA) return "pitch "+(char)('A'+(int)Mode-(int)StreamMode.UseA)+"\n";
            if(Mode==StreamMode.Yaw) return "telem yaw\n";
            if(Mode==StreamMode.Track) return "telem track\n";
            if(Mode==StreamMode.Wheel) return "telem wheel\n";
            if(Mode==StreamMode.Fast) return "telem fast\n";
            if(Mode==StreamMode.Full) return "telem full\n";
            return String.Format(CultureInfo.InvariantCulture,"move {0} {1}\n",Turn,Move);
        }
        public byte[] Bytes() { return Encoding.ASCII.GetBytes(ToString()); }

        public static Frame For(Pad p, int speed, int steer)
        {
            int x = ((p & Pad.Right) != 0 ? 1 : 0) - ((p & Pad.Left) != 0 ? 1 : 0);
            int y = ((p & Pad.Down) != 0 ? 1 : 0) - ((p & Pad.Up) != 0 ? 1 : 0);
            return new Frame(x * steer,y * speed);
        }
    }

    // Only slow down repeated neutral commands. Changes and releases go out immediately.
    sealed class RepeatSchedule
    {
        long next;
        int zeros;
        public bool Due(Frame frame,bool changed,long now)
        {
            if(!changed && now<next) return false;
            if(changed || !frame.Zero) zeros=0;
            if(frame.Zero && zeros<3) ++zeros;
            int period=zeros==3 ? 250 : 50;
            next=changed || now-next>=period ? now+period : next+period;
            return true;
        }
    }

    // The UI thread owns this gate. A new session must always start locked.
    sealed class Gate
    {
        public bool Armed { get; private set; }
        public bool Ready { get; private set; }
        public void Lock() { Armed = Ready = false; }
        public void Arm() { Armed = true; Ready = false; }
        public Frame Sample(Pad pad, int speed, int steer, bool active, bool stop)
        {
            if (!active || stop) Lock();
            if (!Armed) return new Frame();
            if (pad == Pad.None) Ready = true;
            return Ready ? Frame.For(pad,speed,steer) : new Frame();
        }
    }

    // A single async writer. Never accumulate a queue of stale movement commands.
    // A requested stop must be sent before any new movement, even during a write.
    sealed class Sender
    {
        readonly Func<Frame,Task> write;
        Frame latest;
        StreamMode requested;
        bool pending, zeroPending, closed;
        Task drain = Task.FromResult(0);
        public int Count {get; private set;}
        public Frame Last {get; private set;}
        public Exception Failure {get; private set;}
        public Sender(Func<Frame,Task> output) { write=output; }
        public Task Push(Frame f)
        {
            if (closed || Failure!=null) return drain;
            if(f.Mode!=StreamMode.Unknown) requested=f.Mode;
            else {
                latest=f; pending=true;
                if (f.Zero) zeroPending=true;
            }
            if (drain.IsCompleted) drain=Drain();
            return drain;
        }
        public void Abort() { closed=true; pending=false; zeroPending=false; }
        // FFF2 can be a write without response. Repeat zero only while still locked.
        public async Task Neutralize(Func<bool> stillLocked)
        {
            for(int i=0;i<3;i++)
            {
                if(i!=0) await Task.Delay(50);
                if(closed || !stillLocked()) return;
                await Push(new Frame());
            }
        }
        async Task Drain()
        {
            try
            {
                while (!closed && (pending || requested!=StreamMode.Unknown))
                {
                    Frame f;
                    if(pending)
                    {
                        f=zeroPending ? new Frame() : latest;
                        pending=zeroPending && !latest.Zero;
                        zeroPending=false;
                    }
                    else { f=new Frame(requested); requested=StreamMode.Unknown; }
                    Task work=write(f);
                    if (!work.IsCompleted && await Task.WhenAny(work,Task.Delay(800))!=work)
                        throw new TimeoutException("蓝牙写入超时，停车未确认");
                    await work;
                    Last=f; Count++;
                }
            }
            catch (Exception e) { Failure=e; Abort(); }
        }
    }
}
