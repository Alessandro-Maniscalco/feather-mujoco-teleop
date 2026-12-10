using System;

[Serializable] public class ClockReply {
    public string id,epoch,server_epoch;
    public double t1,t2,t3;
}

// Robot-minus-client offset bounds, without assuming equal uplink/downlink.
public sealed class ClockBounds {
    public sealed class Proof {
        public readonly string Id,ServerEpoch;
        public readonly double ReceivedAt,Lower,Upper;
        public Proof(string id,string epoch,double at,double lower,double upper){Id=id;ServerEpoch=epoch;ReceivedAt=at;Lower=lower;Upper=upper;}
        public bool Ready(double now)=>now>=ReceivedAt&&now-ReceivedAt<8;
    }
    Proof current,recent;
    public Proof Current=>System.Threading.Volatile.Read(ref current);
    public string Id=>Current?.Id;
    public double ReceivedAt=>Current?.ReceivedAt??0;
    public double Lower=>Current?.Lower??0;
    public double Upper=>Current?.Upper??0;
    public Proof Get(double now) {
        var value=Current;if(value?.Ready(now)==true)return value;
        var fallback=System.Threading.Volatile.Read(ref recent);
        if(fallback?.Ready(now)!=true||value!=null&&fallback.ServerEpoch!=value.ServerEpoch)return null;
        System.Threading.Interlocked.CompareExchange(ref current,fallback,value);return Current;
    }
    public bool Ready(double now)=>Get(now)?.Ready(now)==true;
    public void Reset(){System.Threading.Interlocked.Exchange(ref current,null);System.Threading.Interlocked.Exchange(ref recent,null);}
    static bool Finite(double value)=>!double.IsNaN(value)&&!double.IsInfinity(value);
    public bool Observe(ClockReply reply,string epoch,double now) {
        if(reply==null||reply.epoch!=epoch||string.IsNullOrEmpty(reply.id)||
            !Finite(reply.t1)||!Finite(reply.t2)||!Finite(reply.t3)||!Finite(now)||
            reply.t1<0||reply.t1>now||reply.t3<reply.t2||now-reply.t1>2)return false;
        double low=reply.t3-now,high=reply.t2-reply.t1;
        if(low>high+.001)return false;
        var previous=Current;
        if(previous!=null&&previous.ServerEpoch!=reply.server_epoch){Reset();previous=null;}
        var candidate=new Proof(reply.id,reply.server_epoch,now,low,high);
        System.Threading.Interlocked.Exchange(ref recent,candidate);
        // A congested exchange must not replace a still-valid better proof.
        // Expand both old bounds for drift; never renew its original lifetime.
        if(previous?.Ready(now)==true&&high-low>=previous.Upper-previous.Lower+2*(now-previous.ReceivedAt)*.0002)return true;
        System.Threading.Interlocked.Exchange(ref current,candidate);
        return true;
    }
    public double AgeUpper(double robotTime,double now) {
        var value=Get(now);
        return value?.Ready(now)==true&&Finite(robotTime)&&robotTime>0?
            Math.Max(0,now-robotTime+value.Upper+(now-value.ReceivedAt)*.0002):double.PositiveInfinity;
    }
}
