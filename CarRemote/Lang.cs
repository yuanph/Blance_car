using System;
using System.IO;
using System.Windows.Forms;
using System.Collections.Generic;
namespace CarRemote {
    // 界面中英切换。固定不变的文字用 Bind 登记一次；会变化的文字每次用 T 取当前语言。
    static class L {
        public static bool En;
        public static string T(string zh,string en){return En?en:zh;}
        sealed class Item {public Control Target;public string Zh,En;}
        static readonly List<Item> items=new List<Item>();
        public static void Bind(Control target,string zh,string en){
            items.Add(new Item{Target=target,Zh=zh,En=en});
            target.Text=T(zh,en);
        }
        public static void Apply(){
            items.RemoveAll(x=>x.Target.IsDisposed);
            foreach(var x in items){x.Target.Text=T(x.Zh,x.En);x.Target.Invalidate();}
        }
        // 记住上次选的语言。读写失败不影响使用。
        static string PathName {get{return Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"language.txt");}}
        public static void Load(){
            try{if(File.Exists(PathName))En=File.ReadAllText(PathName).Trim()=="en";}
            catch(IOException){}catch(UnauthorizedAccessException){}
        }
        public static void Save(){
            try{File.WriteAllText(PathName,En?"en":"zh");}
            catch(IOException){}catch(UnauthorizedAccessException){}
        }
    }
}
