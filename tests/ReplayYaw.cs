using System;
using System.IO;
using System.Globalization;
using System.Drawing;
using System.Windows.Forms;
namespace CarRemote {
class ReplayYaw {
    [STAThread] static void Main(string[] args) {
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        Application.EnableVisualStyles();
        foreach(var file in args){
            var lines=File.ReadAllLines(file);
            var head=lines[0].Split(',');
            var filter=new YawFilter();
            using(var form=new Remote())
            using(var fs=new StreamWriter(new FileStream(Path.GetFileNameWithoutExtension(file)+"_kf.csv",FileMode.CreateNew))){
                form.StartPosition=FormStartPosition.Manual; form.Location=new Point(-12000,-12000);
                form.ShowInTaskbar=false; form.Show();
                YawPanel ui=null;foreach(Control c in form.Controls)if(c is YawPanel)ui=(YawPanel)c;
                fs.WriteLine(YawPoint.Header);
                uint t0=0,first=0; int rejects=0;double peak=0;
                for(int i=1;i<lines.Length;i++){
                    var row=lines[i].Split(',');
                    Func<string,double> get=k=>double.Parse(row[Array.IndexOf(head,k)]);
                    uint ms=(uint)get("board_ms");
                    if(i==1)t0=ms;
                    if(ms<t0+8000)continue;
                    if(first==0)first=ms;
                    int flags=(int)get("flags");
                    double l=get("pos_L_deg"),r=get("pos_R_deg"),z=get("yaw_deg");
                    var x=filter.Step(false,ms,flags,l,r,z,Double.NaN);
                    if(x.State=="REJECT")rejects++;
                    peak=Math.Max(peak,Math.Abs(x.Yaw));
                    fs.WriteLine(x.Csv((int)get("sequence"),ms,flags,l,r,z,(int)get("seq_missing"),(int)get("crc_bad")));
                    ui.ShowPoint(x,false);
                    if(ms-first>=60000){
                        Console.WriteLine("{0} ms={1} board={2:R} fused={3:R} bias={4:R} peakAbs={5:R} rejects={6}",Path.GetFileName(file),ms-first,x.Gyro,x.Yaw,x.Bias,peak,rejects);
                        using(var bmp=new Bitmap(ui.Width,ui.Height)){
                            ui.DrawToBitmap(bmp,new Rectangle(Point.Empty,bmp.Size));
                            using(var output=File.Open(Path.GetFileNameWithoutExtension(file)+"_panel.png",FileMode.CreateNew))
                                bmp.Save(output,System.Drawing.Imaging.ImageFormat.Png);
                        }
                        break;
                    }
                }
                form.Hide();
            }
        }
    }
}}

