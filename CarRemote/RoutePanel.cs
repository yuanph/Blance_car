using System;
using System.Drawing;
using System.Windows.Forms;
namespace CarRemote {
    // 主页右下角“路线”一栏。这里只摆控件，流程在 RouteSession 里。
    sealed class RoutePanel:Panel {
        static readonly Color Ink=Color.FromArgb(21,43,60),Muted=Color.FromArgb(73,98,117);
        public readonly Face Record=new Face(),Draw=new Face(),Run=new Face();
        public readonly ComboBox Speed=new ComboBox();
        public readonly Label Summary=new Label(),Status=new Label();
        static Font Make(float size,bool bold){
            return new Font("Microsoft YaHei UI",size,bold?FontStyle.Bold:FontStyle.Regular,GraphicsUnit.Pixel);
        }
        void Add(Control c,int x,int y,int w,int h,int size,bool bold,Color color){
            c.Bounds=new Rectangle(x,y,w,h);c.Font=Make(size,bold);c.ForeColor=color;Controls.Add(c);
        }
        public RoutePanel(){
            BackColor=Color.White;
            var title=new Label{UseMnemonic=false};
            Add(title,16,8,328,30,18,true,Ink);L.Bind(title,"路线","Route");
            Add(Record,16,42,164,40,15,true,Color.White);Record.BackColor=Remote.Teal;
            Add(Draw,188,42,156,40,15,true,Ink);Draw.BackColor=Color.FromArgb(234,242,246);
            L.Bind(Draw,"✎ 画一条线","✎ Draw a line");
            Add(Summary,16,86,328,38,14,true,Ink);
            var speedLabel=new Label{TextAlign=ContentAlignment.MiddleLeft};
            Add(speedLabel,16,126,180,28,14,false,Muted);L.Bind(speedLabel,"行驶速度 (m/s)","Driving speed (m/s)");
            Add(Speed,244,127,100,28,15,false,Ink);
            Speed.DropDownStyle=ComboBoxStyle.DropDownList;
            Speed.Items.AddRange(new[]{"0.05","0.10","0.15","0.20"});Speed.SelectedIndex=2;
            Add(Run,16,160,328,42,17,true,Color.White);Run.BackColor=Remote.Teal;
            Add(Status,16,206,328,58,13,false,Muted);Status.UseMnemonic=false;
        }
    }
}
