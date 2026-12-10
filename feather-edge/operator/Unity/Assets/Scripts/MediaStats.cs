using System;
using System.Collections;
using System.Collections.Generic;
using LiveKit.Proto;
using UnityEngine;

// Plain values only. No SDK objects, addresses, certificates, track names or tokens.
[Serializable] public sealed class MediaStatsSnapshot {
    public long generation,ssrc,frame_id;
    public long frame_width=-1,frame_height=-1;
    public double client_time_s,query_ms;
    public long frames_decoded=-1,frames_dropped=-1,frames_received=-1,frames_assembled=-1,freezes=-1;
    public long jitter_emitted=-1,bytes_received=-1,packets_received=-1;
    public bool packets_lost_known;
    public long packets_lost;
    public double decode_s=-1,jitter_buffer_s=-1,jitter_target_s=-1,jitter_minimum_s=-1;
    public double processing_s=-1,assembly_s=-1,freeze_s=-1,network_jitter_s=-1;
    public string decoder="";
    public MediaStatsSnapshot ValueCopy()=>(MediaStatsSnapshot)MemberwiseClone();
}

public static class MediaStats {
    public sealed class Query {
        public Func<bool> Ready,Failed;
        public Func<RtcStats[]> Results;
    }
    static double Number(bool known,double value)=>known&&!double.IsNaN(value)&&!double.IsInfinity(value)&&value>=0?value:-1;
    static long Count(bool known,ulong value)=>known&&value<=long.MaxValue?(long)value:-1;
    public static IEnumerable<MediaStatsSnapshot> Copy(RtcStats[] rows,long generation,long frame,double now,double queryMs) {
        int emitted=0;
        if(rows==null)yield break;
        foreach(var row in rows) {
            var value=row?.InboundRtp;
            var s=value?.Inbound;var received=value?.Received;
            if(value?.Stream?.Kind!="video"||s==null)continue;
            if(emitted++==8)yield break;
            string decoder=s.HasDecoderImplementation?s.DecoderImplementation:"";
            if(decoder.Length>64)decoder=decoder.Substring(0,64);
            yield return new MediaStatsSnapshot{generation=generation,ssrc=Count(value.Stream.HasSsrc,value.Stream.Ssrc),frame_id=frame,client_time_s=now,query_ms=queryMs,
                frame_width=Count(s.HasFrameWidth,s.FrameWidth),frame_height=Count(s.HasFrameHeight,s.FrameHeight),
                frames_decoded=Count(s.HasFramesDecoded,s.FramesDecoded),frames_dropped=Count(s.HasFramesDropped,s.FramesDropped),
                frames_received=Count(s.HasFramesReceived,s.FramesReceived),freezes=Count(s.HasFreezeCount,s.FreezeCount),
                frames_assembled=Count(s.HasFramesAssembledFromMultiplePackets,s.FramesAssembledFromMultiplePackets),
                jitter_emitted=Count(s.HasJitterBufferEmittedCount,s.JitterBufferEmittedCount),bytes_received=Count(s.HasBytesReceived,s.BytesReceived),
                packets_received=Count(received?.HasPacketsReceived==true,received?.PacketsReceived??0),
                packets_lost_known=received?.HasPacketsLost==true,packets_lost=received?.PacketsLost??0,
                decode_s=Number(s.HasTotalDecodeTime,s.TotalDecodeTime),jitter_buffer_s=Number(s.HasJitterBufferDelay,s.JitterBufferDelay),
                jitter_target_s=Number(s.HasJitterBufferTargetDelay,s.JitterBufferTargetDelay),jitter_minimum_s=Number(s.HasJitterBufferMinimumDelay,s.JitterBufferMinimumDelay),
                processing_s=Number(s.HasTotalProcessingDelay,s.TotalProcessingDelay),assembly_s=Number(s.HasTotalAssemblyTime,s.TotalAssemblyTime),
                freeze_s=Number(s.HasTotalFreezeDuration,s.TotalFreezeDuration),network_jitter_s=Number(received?.HasJitter==true,received?.Jitter??0),decoder=decoder};
        }
    }
    // One async request at a time. Retirement invalidates late replies; a timeout
    // stops further polling, while SDK disconnect owns pending callback cleanup.
    public static IEnumerator Poll(Func<Query> request,Func<bool> current,Func<bool> available,Func<double> clock,
                                   Func<long> frame,long generation,TeleopTrace trace) {
        while(current()) {
            yield return new WaitForSecondsRealtime(2);
            if(!current())yield break;
            if(!available())continue;
            double started=clock();Query query=null;
            try{query=request();}catch(Exception){trace?.Record("media_stats_unavailable",generation,clock());}
            if(query==null)yield break;
            while(current()&&!query.Ready()&&clock()-started<3)yield return null;
            if(!current())yield break;
            if(!query.Ready()||query.Failed()){trace?.Record("media_stats_unavailable",generation,clock());yield break;}
            if(!available())continue;
            double now=clock();
            foreach(var snapshot in Copy(query.Results(),generation,frame(),now,(now-started)*1000))trace?.RecordMedia(snapshot);
        }
    }
}
