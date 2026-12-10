using System;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;

// Value copies only: no mutable input arrays, Unity objects, login or lease data.
[Serializable] public struct DiagnosticPose {
    public float x,y,z,qx,qy,qz,qw;
    public bool valid,tracked,clutch;
    public static DiagnosticPose Copy(float[] p,float[] q,bool tracked=false,bool clutch=false) {
        bool valid=p?.Length==3&&q?.Length==4;
        if(valid){for(int i=0;i<3;i++)if(float.IsNaN(p[i])||float.IsInfinity(p[i]))valid=false;
            for(int i=0;i<4;i++)if(float.IsNaN(q[i])||float.IsInfinity(q[i]))valid=false;}
        return valid?new DiagnosticPose{x=p[0],y=p[1],z=p[2],qx=q[0],qy=q[1],qz=q[2],qw=q[3],valid=true,tracked=tracked,clutch=clutch}:default;
    }
    public static DiagnosticPose Copy(TrackedPose p)=>Copy(p?.position,p?.rotation_xyzw,p?.tracked==true,p?.clutch==true);
    public static DiagnosticPose Copy(WristStatus p)=>Copy(p?.position,p?.rotation_xyzw,p!=null);
    public static DiagnosticPose World(Transform t) {
        var p=t.position;var q=t.rotation;
        return new DiagnosticPose{x=p.x,y=p.y,z=p.z,qx=q.x,qy=q.y,qz=q.z,qw=q.w,valid=true};
    }
}
[Serializable] public sealed class DiagnosticSnapshot {
    public int schema_version=2;
    public string build,source_kind,client_epoch,robot_reason,connection_reason,motion_mode;
    public int unity_frame_count,video_width,video_height;
    public float app_frame_ms;
    public bool trace_faulted;
    public long diagnostic_id,control_sequence,state_sequence,frame_id;
    public double client_time_s,target_sample_time_s,capture_time_s,observation_time_s,clock_lower_s,clock_upper_s;
    public double camera_age_ms,state_age_ms,video_gap_ms,state_gap_ms,pair_gap_ms,rtt_ms,recovery_seconds;
    public double left_recovery_s,right_recovery_s;
    public int readiness,failure_mask,left_grip_flags,right_grip_flags,left_tracking_state,right_tracking_state,head_tracking_state;
    public int trace_dropped;
    public bool connected,focused,paused,curved,clock_ready,collision_blocked,head_blocked,ik_converged;
    public bool planner_known,planner_accepted,planner_compute_limited;
    public string planner_reason,bounds_backend;
    public float planner_compute_ms;
    public float torso_input,torso_actual_m,torso_target_m;
    public float left_closure_input,right_closure_input,left_closure_actual,right_closure_actual;
    public float gain,feedback_speed,camera_x,camera_y,base_x,base_y,left_error_m,right_error_m,left_error_deg,right_error_deg;
    public DiagnosticPose left,right,head,left_target,right_target,left_actual,right_actual,left_cube,right_cube;
    public static double Number(double value)=>double.IsNaN(value)||double.IsInfinity(value)?-1:value;
    public static int GripFlags(WristGrabTarget target,bool grip)=>(target.Held?1:0)|(target.CanMove?2:0)|(target.Recovering?4:0)|(target.NeedsRegrab?8:0)|(target.Armed?16:0)|(target.Near?32:0)|(grip?64:0);
}

// Called only by the background writer. Rotate only this logging generation,
// preserving earlier quest traces, exported evidence and source checkpoints.
public sealed class RollingTraceFile : IDisposable {
    readonly string directory,session,kind,extension,header;
    readonly long maxBytes;
    readonly int maxFiles;
    StreamWriter output;
    long bytes;
    int part;
    public string CurrentPath {get;private set;}
    public RollingTraceFile(string directory,string session,string kind,string extension,string header=null,long maxBytes=8388608,int maxFiles=32) {
        this.directory=directory;this.session=session;this.kind=kind;this.extension=extension;this.header=header;this.maxBytes=maxBytes;this.maxFiles=maxFiles;
        Directory.CreateDirectory(directory);Open();
    }
    void Open() {
        CurrentPath=Path.Combine(directory,$"quest09-{session}-{kind}-{part++:D4}.{extension}");
        output=new StreamWriter(new FileStream(CurrentPath,FileMode.CreateNew,FileAccess.Write,FileShare.Read),new UTF8Encoding(false),262144);bytes=0;
        if(header!=null){output.WriteLine(header);bytes=Encoding.UTF8.GetByteCount(header)+1;}
        var old=Directory.GetFiles(directory,$"quest09-*-{kind}-*.{extension}").Where(p=>p!=CurrentPath).OrderBy(p=>File.GetLastWriteTimeUtc(p)).ToArray();
        for(int i=0;i<old.Length-maxFiles+1;i++)File.Delete(old[i]);
    }
    public void WriteLine(string line) {
        long size=Encoding.UTF8.GetByteCount(line)+1;
        if(bytes+size>maxBytes&&bytes>0){output.Dispose();Open();}
        output.WriteLine(line);bytes+=size;
    }
    public void Flush()=>output.Flush();
    public void Dispose()=>output?.Dispose();
}
