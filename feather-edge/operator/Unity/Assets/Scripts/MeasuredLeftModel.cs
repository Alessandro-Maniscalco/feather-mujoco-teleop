using System;
using UnityEngine;
// Physical encoder FK in the LEFT arm base frame. No camera registration claim.
public sealed class MeasuredLeftModel {
    [Serializable] public class Joint { public string name;public float[] xyz,axis; }
    [Serializable] public class Visual { public int chain;public float[] xyz; }
    [Serializable] public class Chain { public string revision;public float[] base_xyz;public Joint[] joints;public Visual[] visuals; }
    readonly Chain chain;
    public MeasuredLeftModel(string resource="MeasuredLeftChain"){chain=JsonUtility.FromJson<Chain>(Resources.Load<TextAsset>(resource).text);}
    public Matrix4x4[] Frames(float[] angles){
        if(angles.Length!=7)throw new ArgumentException("Seven measured joints required");
        var frames=new Matrix4x4[8];frames[0]=Matrix4x4.Translate(chain.base_xyz==null?Vector3.zero:NativeRobotScene.Position(chain.base_xyz));
        for(int i=0;i<7;i++){
            if(!LimitedPitchRollTrial.Finite(angles[i]))throw new ArgumentException("Finite measurements required");
            var j=chain.joints[i];frames[i+1]=frames[i]*Matrix4x4.TRS(NativeRobotScene.Position(j.xyz),Quaternion.AngleAxis(-angles[i]*Mathf.Rad2Deg,NativeRobotScene.Position(j.axis)),Vector3.one);
        }
        return frames;
    }
    public Vector3 Wrist(float[] angles)=>Frames(angles)[7].MultiplyPoint3x4(Vector3.zero);
    public WristStatus WristState(float[] angles){var m=Frames(angles)[7];var p=m.MultiplyPoint3x4(Vector3.zero);var q=m.rotation;
        return new WristStatus{position=new[]{p.z,-p.x,p.y},rotation_xyzw=new[]{-q.z,q.x,-q.y,q.w},target=new[]{p.z,-p.x,p.y},target_rotation_xyzw=new[]{-q.z,q.x,-q.y,q.w}};
    }
    public MeasuredScene Scene(float[] angles){
        var frames=Frames(angles);var poses=new float[chain.visuals.Length*7];
        for(int i=0;i<chain.visuals.Length;i++){
            var v=chain.visuals[i];var m=frames[v.chain];var p=m.MultiplyPoint3x4(NativeRobotScene.Position(v.xyz));var q=m.rotation;
            int o=i*7;poses[o]=p.z;poses[o+1]=-p.x;poses[o+2]=p.y;poses[o+3]=-q.z;poses[o+4]=q.x;poses[o+5]=-q.y;poses[o+6]=q.w;
        }
        return new MeasuredScene{revision=chain.revision,poses=poses};
    }
    // Only the two previously tested axes participate; passive five stay measured.
    public Vector2 ProjectPitchRoll(float[] measured,Vector3 wanted,float baselinePitch,float baselineRoll){
        var q=(float[])measured.Clone();const float epsilon=.001f;
        for(int k=0;k<8;k++){
            var p=Wrist(q);var error=wanted-p;var a=(float[])q.Clone();var b=(float[])q.Clone();a[0]+=epsilon;b[1]+=epsilon;
            var j0=(Wrist(a)-p)/epsilon;var j1=(Wrist(b)-p)/epsilon;
            float aa=Vector3.Dot(j0,j0)+.0001f,bb=Vector3.Dot(j1,j1)+.0001f,ab=Vector3.Dot(j0,j1);
            float e0=Vector3.Dot(j0,error),e1=Vector3.Dot(j1,error),det=aa*bb-ab*ab;
            q[0]=Mathf.Clamp(q[0]+Mathf.Clamp((bb*e0-ab*e1)/det,-.02f,.02f),baselinePitch-5*Mathf.Deg2Rad,baselinePitch+5*Mathf.Deg2Rad);
            q[1]=Mathf.Clamp(q[1]+Mathf.Clamp((aa*e1-ab*e0)/det,-.02f,.02f),baselineRoll-5*Mathf.Deg2Rad,baselineRoll+5*Mathf.Deg2Rad);
        }
        return new Vector2((q[0]-baselinePitch)*Mathf.Rad2Deg,(q[1]-baselineRoll)*Mathf.Rad2Deg);
    }
}
