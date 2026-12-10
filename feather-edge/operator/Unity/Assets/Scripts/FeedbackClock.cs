using System;

// Best observed receipt minus robot monotonic issue time includes nonnegative
// transit. Age is therefore a lower bound while this clock offset is stable,
// not a synchronized clock or a measured one-way delay.
public sealed class FeedbackClock {
    double offset=double.PositiveInfinity;
    static bool Finite(double value)=>!double.IsNaN(value)&&!double.IsInfinity(value);
    public void Reset()=>offset=double.PositiveInfinity;
    public bool Observe(double issuedAt,double receivedAt) {
        if(!Finite(issuedAt)||!Finite(receivedAt)||issuedAt<0||receivedAt<0)return false;
        offset=Math.Min(offset,receivedAt-issuedAt);return true;
    }
    public double AgeLowerBound(double issuedAt,double now) {
        if(!Finite(offset)||!Finite(issuedAt)||!Finite(now)||issuedAt<0||now<0)return double.PositiveInfinity;
        return Math.Max(0,now-issuedAt-offset);
    }
}
