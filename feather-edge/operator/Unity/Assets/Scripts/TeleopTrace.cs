using System;
using System.Collections.Concurrent;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

// Bounded tracing with formatting and disk I/O off the Unity/render thread.
public sealed class TeleopTrace : IDisposable {
    struct Row {public string Event,Detail;public long Id;public double Time,A,B;public MediaStatsSnapshot Media;}
    readonly ConcurrentQueue<Row> rows=new ConcurrentQueue<Row>();
    readonly ConcurrentQueue<DiagnosticSnapshot> diagnostics=new ConcurrentQueue<DiagnosticSnapshot>();
    readonly CancellationTokenSource stop=new CancellationTokenSource();
    readonly Task writer;
    int count,diagnosticCount,dropped;
    public volatile bool Faulted;
    public int Dropped=>Volatile.Read(ref dropped);
    public Task Completion=>writer;
    public sealed class WireSnapshot {
        public readonly string Json,Epoch;public readonly double Time;public readonly byte[] Bytes;
        public readonly byte[][] Packets;
        public WireSnapshot(string json,string epoch,double time){
            Json=json;Epoch=epoch;Time=time;
            using(var memory=new MemoryStream()){
                memory.Write(new byte[]{70,81,68,49},0,4);
                using(var gzip=new GZipStream(memory,System.IO.Compression.CompressionLevel.Fastest,true)){
                    var raw=System.Text.Encoding.UTF8.GetBytes(json);gzip.Write(raw,0,raw.Length);
                }
                Bytes=memory.ToArray();
            }
            if(Bytes.Length<=1300)Packets=new[]{Bytes};
            else {
                const int payload=1286;int count=(Bytes.Length+payload-1)/payload;Packets=new byte[count][];
                var identity=BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(time));
                for(int i=0;i<count;i++){
                    int size=Math.Min(payload,Bytes.Length-i*payload);var packet=new byte[size+14];
                    packet[0]=70;packet[1]=81;packet[2]=68;packet[3]=50;
                    Buffer.BlockCopy(identity,0,packet,4,8);packet[12]=(byte)i;packet[13]=(byte)count;
                    Buffer.BlockCopy(Bytes,i*payload,packet,14,size);Packets[i]=packet;
                }
            }
        }
    }
    WireSnapshot latest;
    public WireSnapshot Latest=>Volatile.Read(ref latest);
    public TeleopTrace(string directory,long partBytes=8388608,int parts=32) {
        string session=DateTime.UtcNow.ToString("yyyyMMddTHHmmss")+"-"+Guid.NewGuid().ToString("N").Substring(0,8);
        writer=Task.Run(()=>{
          try {
            using(var output=new RollingTraceFile(directory,session,"timing","csv","event,id,client_monotonic_s,a,b,detail",partBytes,parts))
            using(var snapshots=new RollingTraceFile(directory,session,"diagnostics","jsonl",null,partBytes,parts)) {
                while(!stop.IsCancellationRequested||!rows.IsEmpty||!diagnostics.IsEmpty) {
                    while(rows.TryDequeue(out var row)) {
                        Interlocked.Decrement(ref count);
                        string detail=row.Media==null?row.Detail:JsonUtility.ToJson(row.Media);
                        output.WriteLine(string.Format(CultureInfo.InvariantCulture,"{0},{1},{2:R},{3:R},{4:R},\"{5}\"",row.Event,row.Id,row.Time,row.A,row.B,(detail??"").Replace("\"","\"\"").Replace("\n"," ").Replace("\r"," ")));
                    }
                    DiagnosticSnapshot last=null;string lastJson=null;
                    while(diagnostics.TryDequeue(out var snapshot)) {
                        Interlocked.Decrement(ref diagnosticCount);
                        string json=JsonUtility.ToJson(snapshot);snapshots.WriteLine(json);
                        last=snapshot;lastJson=json;
                    }
                    if(last!=null)Interlocked.Exchange(ref latest,new WireSnapshot(lastJson,last.client_epoch,last.client_time_s));
                    output.Flush();snapshots.Flush();stop.Token.WaitHandle.WaitOne(100);
                }
                output.WriteLine("dropped,"+Dropped+",0,0,0,\"\"");
            }
          }catch(Exception){Faulted=true;}
        });
    }
    public void Record(string name,long id,double now,double a=0,double b=0,string detail=null) {
        if(Faulted||stop.IsCancellationRequested)return;
        if(Interlocked.Increment(ref count)>8192){Interlocked.Decrement(ref count);Interlocked.Increment(ref dropped);return;}
        rows.Enqueue(new Row{Event=name,Id=id,Time=now,A=a,B=b,Detail=detail});
    }
    public void RecordDiagnostic(DiagnosticSnapshot snapshot) {
        if(Faulted||stop.IsCancellationRequested)return;
        if(Interlocked.Increment(ref diagnosticCount)>256){Interlocked.Decrement(ref diagnosticCount);Interlocked.Increment(ref dropped);return;}
        diagnostics.Enqueue(snapshot);
    }
    public void RecordMedia(MediaStatsSnapshot snapshot) {
        if(snapshot==null||Faulted||stop.IsCancellationRequested)return;
        if(Interlocked.Increment(ref count)>8192){Interlocked.Decrement(ref count);Interlocked.Increment(ref dropped);return;}
        rows.Enqueue(new Row{Event="media_stats",Id=snapshot.frame_id,Time=snapshot.client_time_s,A=snapshot.query_ms,Media=snapshot.ValueCopy()});
    }
    public void Dispose(){stop.Cancel();}
}
