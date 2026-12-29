using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Threading;

namespace Gongxun.Host
{
    // One archive per window. The serial worker only timestamps and enqueues.
    internal sealed class RoadSessionLog : IDisposable
    {
        private readonly BlockingCollection<Action<StreamWriter>> queue =
            new BlockingCollection<Action<StreamWriter>>();
        private readonly object gate = new object();
        private readonly Thread worker;
        private readonly List<string> files = new List<string>();
        private readonly Dictionary<string,string> snapshots = new Dictionary<string,string>();
        private readonly string folder;
        private bool closed;
        private volatile string failure;
        public string Failure { get { return failure; } }
        public string Folder { get { return folder; } }
        public string Archive { get { return folder+".zip"; } }

        public RoadSessionLog(string root)
        {
            var now=DateTime.Now;
            folder=Path.Combine(root,"Logs",now.ToString("yyyyMMdd",CultureInfo.InvariantCulture),
                now.ToString("HHmmss-fff",CultureInfo.InvariantCulture)+"-"+Guid.NewGuid().ToString("N").Substring(0,8));
            worker=new Thread(Write) { IsBackground=true,Name="RoadDesk log" };
            worker.Start();
            Line("SESSION  "+now.ToString("o")+"  host="+typeof(RoadSessionLog).Module.ModuleVersionId);
        }

        private void Add(string text, string file=null, string[] contents=null)
        {
            lock(gate) {
                if(closed || failure!=null)return;
                string line=DateTime.Now.ToString("HH:mm:ss.fff",CultureInfo.InvariantCulture)+"   "+text;
                queue.Add(w=>{
                    if(file!=null) {
                        using(var stream=new FileStream(Path.Combine(folder,file),FileMode.CreateNew,FileAccess.Write))
                        using(var target=new StreamWriter(stream,Encoding.UTF8))
                            foreach(string row in contents)target.WriteLine(row);
                        files.Add(file);
                    }
                    w.WriteLine(line);
                });
            }
        }
        public void Line(string text) { Add(text); }

        // Called on the UI thread. Include camera settings, which are outside p.Hash.
        public void Snapshot(string reason,RaceProfile p,IEnumerable<string> extra)
        {
            if(failure!=null)return;
            if(p.Invalid.Count!=0) {Line("PROFILE  "+reason+" · 参数未通过校验");return;}
            var lines=p.ExportLines();
            lines.AddRange(extra);
            string key=String.Join("\n",lines);
            string name;
            bool known=snapshots.TryGetValue(key,out name);
            if(!known) {
                name=String.Format(CultureInfo.InvariantCulture,"{0:000}-{1}.gx2",snapshots.Count+1,p.Hash);
                snapshots.Add(key,name);
            }
            Add("PROFILE  "+name+"  "+reason,known?null:name,known?null:lines.ToArray());
        }

        private void Write()
        {
            try {
                Directory.CreateDirectory(folder);
                files.Add("session.log");
                using(var stream=new FileStream(Path.Combine(folder,files[0]),FileMode.CreateNew,FileAccess.Write,FileShare.Read))
                using(var w=new StreamWriter(stream,new UTF8Encoding(false)) {AutoFlush=true})
                    foreach(var item in queue.GetConsumingEnumerable())item(w);
                Compress();
            } catch(Exception e) { failure=e.Message; }
        }

        // Never prune other runs. A crash, locked file or failed archive leaves the raw session on disk.
        private void Compress()
        {
            string tmp=Archive+".part";
            using(var stream=new FileStream(tmp,FileMode.CreateNew,FileAccess.ReadWrite,FileShare.None))
            using(var zip=new ZipArchive(stream,ZipArchiveMode.Create)) {
                foreach(string file in files) {
                    using(var input=File.OpenRead(Path.Combine(folder,file)))
                    using(var output=zip.CreateEntry(file,CompressionLevel.Fastest).Open())
                        input.CopyTo(output);
                }
            }
            using(var stream=File.OpenRead(tmp))
            using(var zip=new ZipArchive(stream,ZipArchiveMode.Read))
            using(var hash=SHA256.Create()) {
                foreach(string file in files) {
                    using(var source=File.OpenRead(Path.Combine(folder,file)))
                    using(var copy=zip.GetEntry(file).Open())
                        if(!hash.ComputeHash(source).SequenceEqual(hash.ComputeHash(copy)))
                            throw new IOException("日志压缩校验失败，原文件已保留");
                }
            }
            File.Move(tmp,Archive);
            foreach(string file in files)File.Delete(Path.Combine(folder,file));
            if(!Directory.EnumerateFileSystemEntries(folder).Any())Directory.Delete(folder);
        }

        public void Dispose()
        {
            lock(gate) {
                if(closed)return;
                Line("SESSION  关闭");
                closed=true;
                queue.CompleteAdding();
            }
            worker.Join();
            queue.Dispose();
        }
    }
}
