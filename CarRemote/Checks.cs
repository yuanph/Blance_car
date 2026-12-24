using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Drawing;
using System.Windows.Forms;
using System.Threading.Tasks;
using Windows.Devices.Bluetooth.GenericAttributeProfile;

namespace CarRemote
{
    static class Program
    {
        static void Check(bool ok,string what)
        {
            if(!ok) throw new ApplicationException(what);
        }
        static void Tests(StreamWriter report)
        {
            var neutral=new Frame();
            Check(Encoding.ASCII.GetString(neutral.Bytes())=="move 0 0\n","stop LF");
            Check(Frame.For(Pad.Up|Pad.Left,15,8).ToString()=="move -8 -15\n","left forward");
            Check(Frame.For(Pad.Right|Pad.Down,15,8).ToString()=="move 8 15\n","right backward");
            Check(Frame.For((Pad)15,100,100).Zero,"opposite keys");
            Check(new Frame(120,-500).ToString()=="move 100 -100\n","bounds");
            for(int mask=0;mask<16;mask++)
            {
                var f=Frame.For((Pad)mask,100,100);
                Check(f.Bytes().Length<=15 && f.ToString().EndsWith("\n"),"length");
            }
            report.WriteLine("PASS packets: 16 key combinations, ASCII LF, signs, bounds");
            var repeat=new RepeatSchedule();
            int idle=0,moving=0;
            for(int ms=0;ms<1000;ms++) if(repeat.Due(neutral,false,ms)) idle++;
            Check(idle==6,"three initial zeros then 350/600/850");
            for(int ms=1000;ms<2000;ms++) if(repeat.Due(neutral,false,ms)) idle++;
            Check(idle==10,"steady idle");
            for(int ms=2000;ms<3000;ms++) if(repeat.Due(new Frame(1,2),ms==2000,ms)) moving++;
            Check(moving==20 && repeat.Due(neutral,true,2999) && repeat.Due(neutral,false,3049) &&
                repeat.Due(neutral,false,3099) && !repeat.Due(neutral,false,3149) &&
                repeat.Due(new Frame(1,2),true,3150),"move and immediate release");
            report.WriteLine("PASS steady idle=4/s moving=20/s release=0,50,100 ms immediate restart");
            var g=new Gate();
            Check(g.Sample(Pad.Up,15,8,true,false).Zero,"locked");
            g.Arm();
            Check(g.Sample(Pad.Up,15,8,true,false).Zero,"stuck key");
            Check(g.Sample(Pad.None,15,8,true,false).Zero,"ready");
            Check(g.Sample(Pad.Up,15,8,true,false).Move==-15,"forward");
            Check(g.Sample(Pad.None,15,8,true,false).Zero,"release");
            Check(g.Sample(Pad.Up,15,8,false,false).Zero && !g.Armed,"focus");
            g.Arm(); g.Sample(Pad.None,15,8,true,false);
            Check(g.Sample(Pad.Left,15,8,true,true).Zero && !g.Armed,"stop");
            report.WriteLine("PASS gate: locked start, key release, focus loss, stop, rearm");
            var sent=new List<string>();
            var wait=new TaskCompletionSource<bool>();
            var sender=new Sender(f=>{sent.Add(f.ToString().Trim());return wait.Task;});
            var job=sender.Push(new Frame(0,-15));
            sender.Push(new Frame(8,-15));
            sender.Push(new Frame());
            sender.Push(new Frame(-8,0));
            Check(sent.Count==1,"single writer");
            wait.SetResult(true);
            Check(job.Wait(1500) && String.Join("|",sent)=="move 0 -15|move 0 0|move -8 0","stop priority");
            sender.Neutralize(()=>true).Wait();
            Check(sent.Count==6 && sent.GetRange(3,3).TrueForAll(x=>x=="move 0 0"),"repeat neutral");
            sender.Neutralize(()=>false).Wait();
            Check(sent.Count==6,"stop bursts canceled after rearm");
            var fail=new Sender(f=>{throw new IOException("offline");});
            fail.Push(neutral).Wait();
            Check(fail.Failure!=null && fail.Count==0,"fault");
            var slow=new Sender(f=>new TaskCompletionSource<bool>().Task);
            slow.Push(neutral).Wait();
            Check(slow.Failure is TimeoutException,"write timeout");
            report.WriteLine("PASS writer: serialized, superseded moves discarded, zero priority, triple zero, fault, timeout");
            var jobs=new List<string>();
            var hold=new TaskCompletionSource<bool>();
            var shared=new Sender(f=>{jobs.Add(Encoding.ASCII.GetString(f.Bytes())); return hold.Task;});
            var tx=shared.Push(new Frame(0,-15));
            shared.Push(new Frame(StreamMode.Fast));
            shared.Push(neutral);
            hold.SetResult(true);
            Check(tx.Wait(1500) && String.Join("",jobs)=="move 0 -15\nmove 0 0\ntelem fast\n","stop before mode");
            Check(new Frame(StreamMode.Full).ToString()=="telem full\n","full mode");
            Check(Radio.OutId.ToString()=="0000fff2-0000-1000-8000-00805f9b34fb","UUID");
            Check(Radio.SelectMode(GattCharacteristicProperties.WriteWithoutResponse|GattCharacteristicProperties.Write)==GattWriteOption.WriteWithoutResponse,"prefer no response");
            Check(Radio.SelectMode(GattCharacteristicProperties.Write)==GattWriteOption.WriteWithResponse,"write");
            bool refused=false;
            try { Radio.SelectMode(GattCharacteristicProperties.Notify); } catch(InvalidOperationException){refused=true;}
            Check(refused,"reject notify");
            using(var buf=new Windows.Storage.Streams.DataWriter())
            {
                buf.WriteBytes(neutral.Bytes());
                Check(buf.DetachBuffer().Length==9,"WinRT buffer");
            }
            using(var search=new Search()) {}
            using(var stream=new Windows.Storage.Streams.InMemoryRandomAccessStream())
            using(var buf=new Windows.Storage.Streams.DataWriter(stream))
            {
                buf.WriteBytes(neutral.Bytes());
                var stored=buf.StoreAsync().ToTask();
                Check(stored.Wait(2000) && stored.Result==9,"WinRT asynchronous completion");
            }
            report.WriteLine("PASS Windows Runtime: FFF2, write modes, buffer, async write to memory, watcher created without scanning");
            TestTelemetry(report);
            TestYaw(report);
            Check(new Frame(StreamMode.Pitch).ToString()=="telem pitch\n","Pitch request");
            for(int i=0;i<4;i++)
                Check(new Frame((StreamMode)((int)StreamMode.UseA+i)).ToString()=="pitch "+(char)('A'+i)+"\n","pitch feedback");
            string dir=AppDomain.CurrentDomain.BaseDirectory;
            Check(Frame.StartLine(2400,692,1,100).ToString()=="L096012B40064E60C\n","line CRC");
            Check(new Frame(StreamMode.Line).ToString()=="telem line\n","mode");
            var rawLine=File.ReadAllBytes(Path.Combine(dir,"line.bin"));
            var lr=new Recorder(Path.Combine(dir,"line_test"));
            lr.Receive((byte[])rawLine.Clone());
            lr.Receive(File.ReadAllBytes(Path.Combine(dir,"loop.bin")));
            rawLine[2]+=2;rawLine[3]=19;
            BitConverter.GetBytes(2220u).CopyTo(rawLine,4);
            BitConverter.GetBytes((short)2390).CopyTo(rawLine,8);
            BitConverter.GetBytes((short)10).CopyTo(rawLine,10);
            BitConverter.GetBytes((short)2400).CopyTo(rawLine,12);
            BitConverter.GetBytes((short)0x52B4).CopyTo(rawLine,14);
            BitConverter.GetBytes(Decoder.Crc(rawLine,18)).CopyTo(rawLine,18);
            lr.Receive(rawLine);lr.Dispose();
            Check(lr.Finished(3000) && lr.Mode==StreamMode.Line && lr.FileName.StartsWith("line_"),"line file");
            var dataLine=File.ReadAllLines(Path.Combine(dir,"line_test",lr.FileName));
            var loop=File.ReadAllLines(Path.Combine(dir,"line_test",lr.FileName.Replace("line_","loop_")));
            Check(loop.Length==2 && loop[1].Contains(",0.200,0.096,") && loop[1].Split(',').Length==11,"loop CSV");
            report.WriteLine("PASS loop CSV speed_sp=0.200 speed=0.096");
            var motorDir=Path.Combine(dir,"motor_test");
            var mr=new Recorder(motorDir);
            mr.Receive(File.ReadAllBytes(Path.Combine(dir,"motor.bin")));mr.Dispose();
            Check(mr.Finished(3000),"motor file closed");
            var motorFiles=Directory.GetFiles(motorDir,"motor_*.csv");
            Check(motorFiles.Length==1,"motor file");
            var motor=File.ReadAllLines(motorFiles[0]);
            Check(motor.Length==2 && motor[1].Split(',').Length==12 && motor[1].Contains(",3.00,") && motor[1].Contains(",-26.57,") && mr.DrainPose().Length==0,"motor CSV");
            report.WriteLine("PASS motor CSV wheel=3.00 rad/s, accel pitch=-26.57, no position added");
            var points=lr.DrainPose();
            Check(points.Length==2 && points[1].State==5 && points[1].Heading==0 && points[1].Mm==2400,"line payload");
            Check(dataLine.Length==3 && dataLine[0].Split(',').Length==25 && dataLine[1].Split(',').Length==25 && dataLine[2].Split(',').Length==25,"line columns");
            double err;
            var m=points[1].Mark(2.31,.08,out err).Split(',');
            Check(m.Length==31 && Math.Abs(err-Math.Sqrt(.0113))<1e-8 &&
                Math.Abs(double.Parse(m[27],System.Globalization.CultureInfo.InvariantCulture)-Math.Sqrt(.0002))<1e-8 &&
                Math.Abs(double.Parse(m[28],System.Globalization.CultureInfo.InvariantCulture)-Math.Sqrt(.0145))<1e-8,"three errors");
            report.WriteLine("PASS line command CRC, C frame, 25 CSV columns, 31 mark columns, three errors");
            var poseBytes=File.ReadAllBytes(Path.Combine(dir,"pose.bin"));
            var pd=new Decoder();
            pd.Feed(poseBytes,row=>Check(row.Split(',').Length==Position.Header.Split(',').Length,"pose columns"));
            Check(pd.Mode==StreamMode.Pose && pd.Location.Ready && pd.Location.X==0 && pd.Location.Y==0,"C frame");
            BitConverter.GetBytes(1.0f).CopyTo(poseBytes,8);
            BitConverter.GetBytes(-.5f).CopyTo(poseBytes,12);
            BitConverter.GetBytes(Decoder.Crc(poseBytes,18)).CopyTo(poseBytes,18);
            string poseDir=Path.Combine(dir,"pose_test");
            var testRec=new Recorder(poseDir);
            testRec.Receive(poseBytes);testRec.Dispose();
            Check(testRec.Finished(3000) && testRec.Mode==StreamMode.Pose && testRec.DrainPose().Length==1,"pose routing");
            string[] rowsXY=File.ReadAllLines(Path.Combine(poseDir,testRec.FileName));
            Check(rowsXY.Length==2 && rowsXY[0]==Position.Header && rowsXY[1].Contains(",1,-0.5,1.25,-0.625,"),"metres and tiles CSV");
            report.WriteLine("PASS pose CSV x_m=1 y_m=-0.5 x_tile=1.25 y_tile=-0.625");
            var pp=new Position(poseBytes,100,1,18);double distance;
            var mark=pp.Mark(.7,-.9,out distance).Split(',');
            Check(mark.Length==18 && mark[5]=="1.25" && mark[6]=="-0.625" && Math.Abs(distance-.5)<1e-8 && mark[17]=="0.625","3-4-5 triangle");
            Check(new Frame(StreamMode.Pose).ToString()=="telem pose\n" && new Frame(StreamMode.ZeroPose).ToString()=="pose zero\n","pose commands");
            report.WriteLine("PASS C pose frame, metres, tiles, dx=0.3 dy=0.4 error=0.5 m = 0.625 tile");
            byte[] pt=File.ReadAllBytes(Path.Combine(dir,"pitch.bin"));
            var decoder=new Decoder();
            var pitchRows=new List<string>();
            foreach(byte bt in pt)decoder.Feed(new[]{bt},pitchRows.Add);
            var q=decoder.Comparison;
            // 目标角随车端的平衡角设置而变，所以从数据包里读，不写死数值。
            double target=BitConverter.ToInt16(pt,16)*.01;
            Check(q!=null && q.Active==0 && q.Angles[0]==2.5 && q.Angles[1]==-26.57 && target!=0 && Math.Abs(q.Target-target)<1e-9,"Pitch signed C packet");
            var rec=new Recorder(Path.Combine(dir,"pitch_test"));
            rec.Receive(pt);
            pt=(byte[])pt.Clone();
            pt[3]=126;pt[2]=2;BitConverter.GetBytes(540u).CopyTo(pt,4);
            decoder.Feed(pt,pitchRows.Add); Check(decoder.Bad==1,"Pitch CRC");
            BitConverter.GetBytes(Decoder.Crc(pt,18)).CopyTo(pt,18);
            rec.Receive(pt);rec.Dispose();
            Check(rec.Finished(3000) && rec.Mode==StreamMode.Pitch && rec.FileName.StartsWith("pitch_"),"pitch file");
            var saved=File.ReadAllLines(Path.Combine(dir,"pitch_test",rec.FileName));
            var ui=rec.DrainPitch();
            Check(saved.Length==3 && saved[0]==PitchPoint.Header && saved[2].Split(',').Length==23 &&
                ui.Length==2 && ui[1].Active==3 && !ui[1].On && double.IsNaN(ui[1].Target),"Pitch CSV and source");
            report.WriteLine("PASS A5 5F C frame, A/B/C/D commands, CRC, feedback, standby, 23 CSV columns");
        }
        static void TestYaw(StreamWriter report)
        {
            string dir=AppDomain.CurrentDomain.BaseDirectory;
            byte[] frame=File.ReadAllBytes(Path.Combine(dir,"yaw.bin"));
            var d=new Decoder(); var rows=new List<string>();
            foreach(byte b in frame) d.Feed(new[]{b},rows.Add);
            Check(new Frame(StreamMode.Yaw).ToString()=="telem yaw\n" && d.Mode==StreamMode.Yaw &&
                d.Point.InitialBias==-.375 && rows[0].Contains(",65534,3,4294962296,") &&
                rows[0].Split(',').Length==YawPoint.Header.Split(',').Length,"yaw C frame");
            using(var r=new Recorder(Path.Combine(dir,"yaw_check"))){
                r.Receive(frame);r.Dispose();
                Check(r.Finished(3000) && r.FileName.StartsWith("yaw_") &&
                    File.ReadAllLines(Path.Combine(dir,"yaw_check",r.FileName)).Length==2,"yaw log");
            }
            var playback=new Recorder(Path.Combine(dir,"yaw_25Hz"));
            for(int i=0;i<1500;i++){
                byte[] b=(byte[])frame.Clone();
                b[2]=(byte)(i+1);
                BitConverter.GetBytes(500+40*i).CopyTo(b,4);
                BitConverter.GetBytes(-5000+i*64).CopyTo(b,8);
                BitConverter.GetBytes(Decoder.Crc(b,18)).CopyTo(b,18);
                playback.Receive(b);
                if(i%100==99) System.Threading.Thread.Sleep(25);
            }
            playback.Dispose();
            Check(playback.Finished(4000),"25 Hz writer");
            var log=File.ReadAllLines(Path.Combine(dir,"yaw_25Hz",playback.FileName));
            var tail=playback.DrainYaw();
            Check(log.Length==1501 && tail.Length==100 && Math.Abs(tail[99].Bias-.48828125)<.001,"25Hz route");
            report.WriteLine("PASS 1500 yaw records, latest 100 UI points");
            frame[10]^=1;d.Feed(frame,rows.Add);Check(d.Bad==1 && rows.Count==1,"Yaw CRC");
            var f=new YawFilter();
            f.Step(true,500,6,65534,3,4294967290u,0);
            var x=f.Step(true,540,6,1,0,2,0);
            Check(Math.Abs(x.Gyro-.00244140625)<1e-10 && Math.Abs(x.Wheel-1.2*360*1500/(22*30613))<1e-10,"rollover");
            f.Break();
            for(uint i=0;i<=1500;i++) x=f.Step(true,500+i*40,6,0,0,i*64,0);
            Check(Math.Abs(x.Bias-.48828125)<.001 && Math.Abs(x.Yaw)<.001,"bias observability");
            report.WriteLine("PASS raw25 stationary 60s trueBias=0.48828125 estimated={0:R} fused={1:R}",x.Bias,x.Yaw);
            double b0=x.Bias, before=x.Yaw;
            x=f.Step(true,60540,6,100,0,1501*64,0);
            Check(x.State=="REJECT" && x.Bias==b0 && Math.Abs(x.Yaw-before)<.001,"slip");
            x=f.Step(true,60580,6,100,0,1502*64,0);
            Check(x.State=="NO_COUNTS" && Math.Abs(x.Yaw)<.001,"rebase");
            x=f.Step(true,60620,4,100,0,0,0);
            Check(x.State=="IMU_INVALID" && f.Step(true,60660,6,100,0,0,0).State=="ORIGIN","IMU reset");
            f.Break(); f.Step(false,6000,2,0,0,0,0);
            x=f.Step(false,6500,2,225,-225,90,0);
            Check(x.Yaw==90 && x.Wheel==90 && x.Bias==0,"90 deg turn");
            Check(f.Step(false,8500,2,0,0,0,0).State=="ORIGIN","gap");
            report.WriteLine("PASS yaw packet, CSV, CRC, signed wrap, slip, recovery, IMU reset, 90 deg turn, gap");
        }
        static void TestTelemetry(StreamWriter report)
        {
            string dir=AppDomain.CurrentDomain.BaseDirectory;
            byte[] packet=File.ReadAllBytes(Path.Combine(dir,"test-frame.bin"));
            Check(packet.Length==200 && Decoder.Crc(Encoding.ASCII.GetBytes("123456789"),9)==0x29b1,"CRC vector");
            var d=new Decoder();
            var lines=new List<string>();
            var first=new List<byte>(new byte[]{0,0xa5,0x01,0x5a,0xa5});
            first.AddRange(packet);
            foreach(byte b in first) d.Feed(new byte[]{b},lines.Add);
            Check(d.Frames==1 && d.Bad==0 && d.Pitch==2.5 && d.Battery==8 && Math.Abs(d.Velocity-.096)<.000001,"C frame values");
            Check(lines[0].Split(',').Length==64 && Decoder.Header.Split(',').Length==64,"CSV columns");
            var corrupt=(byte[])packet.Clone(); corrupt[36]^=1;
            byte[] next=(byte[])packet.Clone();
            next[4]=3; next[8]=1; next[9]=3;
            ushort crc=Decoder.Crc(next,198);
            next[198]=(byte)crc; next[199]=(byte)(crc>>8);
            var blob=new List<byte>(corrupt);
            blob.AddRange(new ArraySegment<byte>(packet,0,80));
            blob.AddRange(next); blob.AddRange(next);
            d.Feed(blob.ToArray(),lines.Add);
            Check(d.Frames==2 && d.Bad==2 && d.Missing==1,"CRC resync, dropped bytes, gap and duplicate");
            using(var r=new Recorder(Path.Combine(dir,"offline_test")))
            {
                for(int i=0;i<packet.Length;i+=20) {
                    var chunk=new byte[20];
                    Array.Copy(packet,i,chunk,0,20); r.Receive(chunk);
                }
                r.Dispose();
                Check(r.Finished(3000) && r.FileName!=null,"CSV drain");
                var rows=File.ReadAllLines(Path.Combine(dir,"offline_test",r.FileName));
                Check(rows.Length==2 && rows[0]==Decoder.Header && rows[1].Split(',')[24]=="2.5","CSV values");
            }
            report.WriteLine("PASS C to Windows: 200 bytes, CRC, split/merged frames, loss, resync, 64 CSV columns");
            TestTimeout(report,dir,packet);
            TestFast(report,dir,packet);
            var wd=new Decoder();
            var wr=new List<string>();
            byte[] wheel=File.ReadAllBytes(Path.Combine(dir,"wheel.bin"));
            foreach(byte octet in wheel) wd.Feed(new[]{octet},wr.Add);
            Check(wd.Mode==StreamMode.Wheel && wr.Count==1 && wr[0].Split(',').Length==16 &&
                wr[0].Contains(",0.250,-0.500,1.000,2.000,4.000,8.00,"),"wheel fixture");
            wheel[9]^=1; wd.Feed(wheel,wr.Add);
            Check(wd.Bad==1 && wr.Count==1 && new Frame(StreamMode.Wheel).ToString()=="telem wheel\n","wheel CRC/command");
            report.WriteLine("PASS wheel CRC, command and CSV: "+wr[0]);
        }
        static void TestFast(StreamWriter report,string dir,byte[] packet)
        {
            byte[] fast=File.ReadAllBytes(Path.Combine(dir,"fast.bin"));
            var d=new Decoder();
            var lines=new List<string>();
            foreach(byte b in fast) d.Feed(new[]{b},lines.Add);
            Check(fast.Length==20 && d.Mode==StreamMode.Fast && d.Frames==1 && d.Bad==0,"C fast packet");
            var fields=lines[0].Split(',');
            Check(fields.Length==15 && fields[2]=="500" && fields[6]=="2.50" && fields[8]=="0.203" &&
                fields[9]=="0.096" && Double.IsNaN(d.Battery),"fixed-point fields");
            var bad=(byte[])fast.Clone(); bad[11]^=1;
            var merged=new List<byte>(bad);
            merged.AddRange(new ArraySegment<byte>(fast,0,8));
            var good=(byte[])fast.Clone();
            good[2]=3; BitConverter.GetBytes(580u).CopyTo(good,4);
            BitConverter.GetBytes(Decoder.Crc(good,18)).CopyTo(good,18);
            merged.AddRange(good); merged.AddRange(good);
            d.Feed(merged.ToArray(),lines.Add);
            Check(d.Frames==2 && d.Bad==2 && d.Missing==1,"fast resync and duplicate");
            var wrap=new Decoder();
            for(int i=254;i<258;i++){
                good[2]=(byte)i; BitConverter.GetBytes((uint)(i*40)).CopyTo(good,4);
                BitConverter.GetBytes(Decoder.Crc(good,18)).CopyTo(good,18);
                wrap.Feed(good,lines.Add);
            }
            Check(wrap.Frames==4 && wrap.Missing==0,"8-bit wrap");
            var mixed=new List<byte>(packet);
            mixed.AddRange(fast);
            var wh=File.ReadAllBytes(Path.Combine(dir,"wheel.bin"));
            wh[2]=2; BitConverter.GetBytes(540).CopyTo(wh,4);
            BitConverter.GetBytes(Decoder.Crc(wh,18)).CopyTo(wh,18);
            mixed.AddRange(wh);
            var tr=File.ReadAllBytes(Path.Combine(dir,"track.bin"));
            Check(new Frame(StreamMode.Track).ToString()=="telem track\n","tracking command");
            var td=new Decoder();
            var rows=new List<string>();
            foreach(byte octet in tr) td.Feed(new[]{octet},rows.Add);
            // 目标角随车端的平衡角设置而变，所以从数据包里读；实际角固定是 2.50°。
            double aim=BitConverter.ToInt16(tr,10)*.01;
            string angles=String.Format(System.Globalization.CultureInfo.InvariantCulture,"{0:F2},2.50,{1:F2}",aim,aim-2.5);
            Check(td.Mode==StreamMode.Track && rows.Count==1 && aim!=0 &&
                rows[0].Contains(",1,500,3,1,1,1,"+angles+",0.200,0.096,2.00,4.00,"),"tracking signed error");
            report.WriteLine("PASS tracking: "+rows[0]);
            tr[2]=3; BitConverter.GetBytes(580).CopyTo(tr,4);
            BitConverter.GetBytes(Decoder.Crc(tr,18)).CopyTo(tr,18);
            mixed.AddRange(tr); mixed.AddRange(packet);
            tr[3]=2; td.Feed(tr,rows.Add); Check(td.Bad==1 && rows.Count==1,"track CRC");
            BitConverter.GetBytes(Decoder.Crc(tr,18)).CopyTo(tr,18);
            td.Feed(tr,rows.Add);
            Check(rows[1].Contains(",2,0,1,0,NaN,2.50,NaN,"),"standby invalid");
            tr[2]=4; tr[3]=3; tr[12]=0; tr[13]&=248;
            tr[13]|=4; BitConverter.GetBytes((short)-125).CopyTo(tr,10);
            BitConverter.GetBytes(Decoder.Crc(tr,18)).CopyTo(tr,18);
            td.Feed(tr,rows.Add);
            Check(rows[2].Contains(",1,1,1,-1.25,2.50,-3.75,0.000,"),"zero command active tracking");
            tr[2]=5; tr[3]=1; BitConverter.GetBytes(Decoder.Crc(tr,18)).CopyTo(tr,18);
            td.Feed(tr,rows.Add);
            Check(rows[3].Contains(",1,0,0,-1.25,2.50,NaN,"),"invalid IMU");
            report.WriteLine("PASS standby, CRC, zero command, negative error, invalid IMU");
            string folder=Path.Combine(dir,"mixed");
            using(var r=new Recorder(folder))
            {
                r.Receive(mixed.ToArray()); r.Dispose();
                Check(r.Finished(3000) && r.Mode==StreamMode.Full,"switch back");
                var a=File.ReadAllLines(Directory.GetFiles(folder,"car_*.csv")[0]);
                var b=File.ReadAllLines(Directory.GetFiles(folder,"fast_*.csv")[0]);
                var w=File.ReadAllLines(Directory.GetFiles(folder,"wheel_*.csv")[0]);
                Check(w.Length==2 && w[0]==Decoder.WheelHeader && w[1].Contains(",2,540,3,1,1,0.250,-0.500,1.000,2.000,4.000,8.00,"),"wheel CSV");
                var t=File.ReadAllLines(Directory.GetFiles(folder,"track_*.csv")[0]);
                Check(t.Length==2 && t[0]==Decoder.TrackHeader && t[1].Split(',').Length==16,"track CSV");
                report.WriteLine("PASS full / fast / wheel / track / full CSV routing");
                Check(a.Length==3 && b.Length==2 && a[0]==Decoder.Header && b[0]==Decoder.FastHeader,"separate CSV");
            }
            report.WriteLine("PASS 20-byte C frame, scaling, CRC recovery, wrap, separate CSV, stop priority");
        }
        static void TestTimeout(StreamWriter report,string dir,byte[] packet)
        {
            // Observed sequence and board time only. Measurement bytes come from the C fixture.
            int[] seq={31,127,129,132,134,137,139,141,143,150,152,154,156};
            int[] tick={7855,31855,32355,33105,33605,34350,34855,35350,35855,37600,38105,38605,39105};
            var replay=new Decoder();
            for(int i=0;i<seq.Length;i++)
            {
                var f=(byte[])packet.Clone();
                BitConverter.GetBytes((ushort)seq[i]).CopyTo(f,4);
                BitConverter.GetBytes(tick[i]).CopyTo(f,8);
                BitConverter.GetBytes(Decoder.Crc(f,198)).CopyTo(f,198);
                replay.Feed(f,line=>{});
                if(i==1) Check(replay.Missing==95,"24s sequence gap");
            }
            Check(replay.Frames==13 && replay.Missing==113 && replay.Bad==0,"replay totals");
            report.WriteLine("PASS sequence replay: frames=13 missing=113 crc_bad=0 board_gap_ms=24000 missing_in_gap=95");
            Check(Recorder.Timeout(1500,0,0,0)==null,"timeout threshold");
            Check(Recorder.Timeout(1501,0,0,0).Contains("FFF1"),"no notifications");
            Check(Recorder.Timeout(24000,23999,0,0).Contains("有效新帧"),"incomplete stream");
            Check(Recorder.Timeout(24000,23999,0,1).Contains("积压"),"backlog");
            Check(Recorder.Timeout(Int32.MinValue+100,Int32.MaxValue-10,Int32.MaxValue-10,0)==null,"clock wrap");
            string logs=Path.Combine(dir,"offline_link");
            using(var r=new Recorder(logs))
            {
                r.IntervalUnits=12;
                r.Subscribed();
                bool alarm;
                System.Threading.Thread.Sleep(1700);
                Check(r.Display(out alarm).Contains("FFF1") && alarm,"silent before first frame");
                r.Receive(new byte[]{0xa5,0x5a});
                Check(!r.Display(out alarm).Contains("FFF1") && alarm,"partial header");
                var tail=new byte[198];
                Array.Copy(packet,2,tail,0,198);
                r.Receive(tail);
                r.Writes=101;
                r.EndReason="ble_disconnected";
                r.Dispose();
                Check(r.Finished(3000) && r.FileName!=null,"recovery");
                r.Display(out alarm);
                Check(!alarm,"timeout cleared");
                var stats=File.ReadAllLines(Path.Combine(logs,r.FileName.Replace("car_","link_")));
                var row=stats[stats.Length-1].Split(',');
                Check(stats.Length>=3 && row.Length==18 && row[17]=="Full" && row[15]=="101" && row[16]=="ble_disconnected" &&
                    row[4]=="15" && row[5]=="2" && row[6]=="200" &&
                    row[7]=="1" && row[8]=="1" && row[11]=="0" && row[12]=="0","trace totals");
            }
            report.WriteLine("PASS timeout: 1500 ms, silence, incomplete stream, backlog, tick wrap, recovery, link CSV");
        }

        [STAThread]
        static int Main(string[] args)
        {
            if(args.Length==1 && args[0]=="--self-test")
            {
                string file=Application.ExecutablePath;
                string log=Path.ChangeExtension(file,"test.txt");
                if(File.Exists(log)) return 2;
                using(var report=new StreamWriter(new FileStream(log,FileMode.CreateNew),Encoding.UTF8))
                {
                    try
                    {
                        Tests(report);
                        Application.EnableVisualStyles();
                        Application.SetCompatibleTextRenderingDefault(false);
                        L.En=false;
                        using(var form=new Remote())
                        {
                            form.StartPosition=FormStartPosition.Manual;
                            form.Location=new Point(-12000,-12000);
                            form.ShowInTaskbar=false;
                            form.Show();
                            Application.DoEvents();
                            using(var bmp=new Bitmap(form.Width,form.Height))
                            {
                                form.DrawToBitmap(bmp,new Rectangle(Point.Empty,bmp.Size));
                                using(var stream=new FileStream(Path.ChangeExtension(file,"preview.png"),FileMode.CreateNew))
                                    bmp.Save(stream,System.Drawing.Imaging.ImageFormat.Png);
                            }
                            // 直接查控件位置和颜色，不依赖截图（截图受系统缩放和边框影响）。
                            Control head=form.GetChildAtPoint(new Point(4,4),GetChildAtPointSkip.Invisible);
                            Control drive=form.GetChildAtPoint(new Point(868,96),GetChildAtPointSkip.Invisible);
                            Check(head!=null && head.BackColor.B<150 && drive!=null && drive.BackColor.R>240,"header and drive panel layout");
                            // 俯仰图在高级页，切过去并放到窗口上再画。
                            form.ShowPage(true);
                            var pitchPane=(PitchPanel)typeof(Remote).GetField("comparison",System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance).GetValue(form);
                            form.Controls.Add(pitchPane);pitchPane.BringToFront();
                            foreach(Control child in form.Controls)if(child is PitchPanel){
                                var pane=(PitchPanel)child;
                                var series=new List<PitchPoint>();
                                foreach(string line in File.ReadAllLines(Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"demo_pitch.txt"))){
                                    var parts=line.Split(' ');
                                    var raw=new byte[20];
                                    for(int i=0;i<4;i++)BitConverter.GetBytes(short.Parse(parts[i+1])).CopyTo(raw,8+2*i);
                                    series.Add(new PitchPoint(raw,uint.Parse(parts[0]),series.Count,int.Parse(parts[5])));
                                }
                                Check(series.Count==125,"pitch input");
                                pane.UpdatePoints(series.ToArray(),false);
                                pane.Notice="离线模拟数据 · 未连接实车";
                                pane.EnableSelect(false);
                                Check(!pane.Choices[1].Enabled,"interlock");
                                using(var pic=new Bitmap(form.Width,form.Height)){
                                    form.DrawToBitmap(pic,new Rectangle(Point.Empty,pic.Size));
                                    using(var stream=new FileStream(Path.ChangeExtension(file,"simulation.png"),FileMode.CreateNew))
                                        pic.Save(stream,System.Drawing.Imaging.ImageFormat.Png);
                                }
                                report.WriteLine("PASS Pitch chart 125 simulated samples");
                            }
                            using(var map=new PosePanel(()=>{})){
                                map.Size=new Size(364,621);map.Font=form.Font;map.SetLocked(true);
                                var demo=new byte[20];BitConverter.GetBytes(1f).CopyTo(demo,8);BitConverter.GetBytes(-.5f).CopyTo(demo,12);
                                map.UpdatePoints(new[]{new Position(demo,100,1,18)},false,"");
                                using(var pic=new Bitmap(364,621)){
                                    map.DrawToBitmap(pic,new Rectangle(0,0,364,621));
                                    pic.Save(Path.ChangeExtension(file,"map.png"));
                                }
                            }
                            var sentLine=new List<Frame>();
                            using(var panel=new LinePanel(f=>sentLine.Add(f),()=>{})){
                                panel.Size=new Size(384,334);panel.Font=form.Font;
                                var input=new byte[20];input[1]=0x61;
                                panel.UpdateData(new[]{new Position(input,100,1,19)},true,false);
                                using(var pic=new Bitmap(384,334)){
                                    panel.DrawToBitmap(pic,new Rectangle(0,0,384,334));
                                    pic.Save(Path.ChangeExtension(file,"line.png"));
                                }
                                panel.BeginTrial();
                                Check(sentLine.Count==1 && sentLine[0].ToString()=="L096012B40064E60C\n","start from UI");
                                BitConverter.GetBytes((short)2400).CopyTo(input,12);
                                BitConverter.GetBytes((short)0x12B4).CopyTo(input,14);
                                panel.UpdateData(new[]{new Position(input,140,2,19)},false,false);
                                Check(sentLine.Count==2 && sentLine[1].ToString()=="K008C\n","heartbeat after echo");
                                BitConverter.GetBytes((short)0x3AB4).CopyTo(input,14);
                                var slowPoint=new Position(input,160,3,19);
                                panel.UpdateData(new[]{slowPoint},false,false);
                                Check(panel.Active && slowPoint.Slow && slowPoint.Config==692 && slowPoint.Running,"slow warning keeps handshake");
                                report.WriteLine("PASS slow warning, same target and active heartbeat");
                                panel.Cancel();
                                panel.UpdateData(new[]{new Position(input,180,3,19)},false,false);
                                Check(sentLine.Count==2,"no automatic resume");
                                report.WriteLine("PASS UI start, matching echo, heartbeat and cancellation");
                            }
                            form.Hide();
                        }
                        RouteChecks.Run(report.WriteLine);
                        report.WriteLine("PASS offline UI render");
                        return 0;
                    }
                    catch(Exception e){ report.WriteLine(e);return 1; }
                }
            }
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new Remote());
            return 0;
        }
    }
}




