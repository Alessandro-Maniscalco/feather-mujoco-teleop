using System;
using System.Collections.Generic;
using FeatherTeleop.Protobuf;
using UnityEngine;

[Serializable] public class PhysicalCapabilities {
    public int version;
    public bool owner_qualified,path_qualified,stop_qualified,measured_feedback,wrist_goals,wrist_goal_control,calibration,camera_registration;
    public bool head_control,base_control,torso_control,gripper_control;
}
[Serializable] public class PhysicalCameraRegistration {
    public int version;
    public string runtime_epoch,registration_epoch,model_sha256,mount_sha256;
    public double sample_before_s,sample_after_s;
    public CameraFrame frame;
}
[Serializable] public class PhysicalRegistrationBinding {
    public int version;
    public string runtime_epoch,registration_epoch,model_sha256,mount_sha256;
}

// Registration arrives ahead of the delayed video. Retain only a bounded
// source-epoch/frame cache, never substitute the newest proof for older pixels.
public sealed class PhysicalRegistrationCache {
    readonly Dictionary<long,PhysicalCameraRegistration> records=new Dictionary<long,PhysicalCameraRegistration>();
    readonly Queue<long> order=new Queue<long>();
    readonly int capacity;
    long latest;
    string bindingKey;
    public int Count=>records.Count;
    public PhysicalRegistrationCache(int capacity=32){if(capacity<2||capacity>120)throw new ArgumentOutOfRangeException(nameof(capacity));this.capacity=capacity;}
    public void Clear(){records.Clear();order.Clear();latest=0;bindingKey=null;}
    public bool Accept(PhysicalCameraRegistration proof,PhysicalRegistrationBinding binding,double sourceNowUpper) {
        if(!PhysicalSourceGate.BindingMatches(binding,proof)||proof.frame==null||proof.frame.frame_id<=0||
            double.IsNaN(sourceNowUpper)||double.IsInfinity(sourceNowUpper)||
            proof.frame.capture_time_s>sourceNowUpper||sourceNowUpper-proof.sample_before_s>.5)return false;
        string key=binding.runtime_epoch+"/"+binding.registration_epoch+"/"+binding.model_sha256+"/"+binding.mount_sha256;
        if(bindingKey!=key){Clear();bindingKey=key;}
        if(proof.frame.frame_id<=latest)return false;
        latest=proof.frame.frame_id;records[latest]=proof;order.Enqueue(latest);
        while(order.Count>capacity)records.Remove(order.Dequeue());
        return true;
    }
    public PhysicalCameraRegistration Get(long frameId,double sourceNowUpper) {
        if(!records.TryGetValue(frameId,out var proof)||sourceNowUpper-proof.sample_before_s>.5)return null;
        return proof;
    }
}

// Declared runtime capability is necessary but does not replace source-timed
// measurements or exact pixel/pose registration. No motor lifecycle occurs here.
public static class PhysicalSourceGate {
    static bool Finite(double value)=>!double.IsNaN(value)&&!double.IsInfinity(value);
    static bool Values(float[] values,int count){if(values?.Length!=count)return false;foreach(var value in values)if(!Finite(value))return false;return true;}
    static bool Rotation(float[] q){if(!Values(q,4))return false;double norm=0;foreach(float v in q)norm+=v*v;return Math.Abs(norm-1)<.02;}
    static bool Hash(string value){if(value?.Length!=64)return false;foreach(char c in value)if(!Uri.IsHexDigit(c))return false;return true;}
    public static bool BindingMatches(PhysicalRegistrationBinding binding,PhysicalCameraRegistration proof)=>
        binding?.version==1&&proof?.version==1&&!string.IsNullOrEmpty(binding.registration_epoch)&&
        !string.IsNullOrEmpty(binding.runtime_epoch)&&Hash(binding.model_sha256)&&Hash(binding.mount_sha256)&&
        binding.runtime_epoch==proof.runtime_epoch&&binding.registration_epoch==proof.registration_epoch&&
        binding.model_sha256==proof.model_sha256&&binding.mount_sha256==proof.mount_sha256;
    public static bool ValidState(StateMessage state,ServerStatus value)=>
        state!=null&&!state.SimulationOnly&&value?.source_kind=="physical_robot"&&value.protocol_version==2&&
        !string.IsNullOrWhiteSpace(value.runtime_epoch)&&value.runtime_epoch.Length<=128&&value.capabilities?.version==1&&
        (!state.ControlActive||value.enabled&&value.control_eligible)&&(!value.enabled||state.ActuatorEnabled);
    static bool Wrist(WristStatus value)=>value!=null&&Values(value.position,3)&&Rotation(value.rotation_xyzw)&&
        Finite(value.observed_s)&&value.observed_s>0&&Finite(value.age_upper_s)&&value.age_upper_s>=0&&value.age_upper_s<=.25;
    public static bool HasMeasuredWrists(ServerStatus value)=>value?.measured_robot_feedback_qualified==true&&
        Wrist(value.hands?.left)&&Wrist(value.hands?.right);
    public static bool Qualified(ServerStatus value) {
        var c=value?.capabilities;
        return value?.source_kind=="physical_robot"&&value.protocol_version==2&&!string.IsNullOrEmpty(value.runtime_epoch)&&value.control_eligible&&Hash(value.model_sha256)&&
            c?.version==1&&c.owner_qualified&&c.path_qualified&&c.stop_qualified&&c.measured_feedback&&
            c.wrist_goals&&c.wrist_goal_control&&c.calibration&&c.camera_registration&&
            value.physical_extrinsics_qualified&&HasMeasuredWrists(value);
    }
    public static bool CanAction(ServerStatus value,string action,bool registered) {
        if(value?.source_kind!="physical_robot"||string.IsNullOrEmpty(value.runtime_epoch))return false;
        if(action=="hold"||action=="stop"||action=="release_left"||action=="release_right")return true;
        if(!Qualified(value)||!registered)return false;
        if(action=="calibrate"||action=="calibrate_grip"||action=="grip_prepare")return true;
        return action=="toggle_camera_control"&&value.capabilities.head_control;
    }
    public static bool TryRegister(ServerStatus value,CameraFrame pixels,out CameraFrame registered)=>TryRegister(value,pixels,value?.camera_registration,out registered);
    public static bool TryRegister(ServerStatus value,CameraFrame pixels,PhysicalCameraRegistration proof,out CameraFrame registered) {
        registered=null;var pose=proof?.frame;
        if(!Qualified(value)||pixels==null||proof?.version!=1||proof.runtime_epoch!=value.runtime_epoch||
            !BindingMatches(value.registration_binding,proof)||
            proof.model_sha256!=value.model_sha256||!Hash(proof.mount_sha256)||pose?.frame_id!=pixels.frame_id||
            !Finite(pose.capture_time_s)||Math.Abs(pose.capture_time_s-pixels.capture_time_s)>1e-6||
            !Finite(proof.sample_before_s)||!Finite(proof.sample_after_s)||proof.sample_before_s<=0||
            proof.sample_after_s<proof.sample_before_s||proof.sample_after_s-proof.sample_before_s>.05||
            pixels.capture_time_s<proof.sample_before_s||pixels.capture_time_s>proof.sample_after_s||
            !Values(pose.camera?.position,3)||!Values(pose.camera?.forward,3)||!Values(pose.camera?.up,3)||
            !Values(pose.left?.position,3)||!Rotation(pose.left?.rotation_xyzw)||
            !Values(pose.right?.position,3)||!Rotation(pose.right?.rotation_xyzw))return false;
        var f=new Vector3(pose.camera.forward[0],pose.camera.forward[1],pose.camera.forward[2]);
        var u=new Vector3(pose.camera.up[0],pose.camera.up[1],pose.camera.up[2]);
        if(Mathf.Abs(f.sqrMagnitude-1)>.02f||Mathf.Abs(u.sqrMagnitude-1)>.02f||Mathf.Abs(Vector3.Dot(f,u))>.02f)return false;
        // The decoder supplies the authoritative raster/lenses. Registration
        // supplies only matching base-frame measured camera/wrist geometry.
        registered=pixels.Copy();registered.camera=pose.camera;registered.left=pose.left;registered.right=pose.right;
        return true;
    }
    public static void RestrictPacket(PosePacket packet,ServerStatus status,bool registered) {
        bool qualified=Qualified(status)&&registered;
        if(!qualified){packet.left.clutch=packet.right.clutch=false;packet.left_grab_id=packet.right_grab_id=0;
            packet.wrist_targets_robot_frame=packet.wrist_targets_base_frame=false;}
        var c=status?.capabilities;
        if(!qualified||c?.head_control!=true){packet.camera_teleop=false;packet.camera_yaw_axis=packet.camera_pitch_axis=0;}
        if(!qualified||c?.base_control!=true)packet.base_forward_axis=packet.base_turn_axis=0;
        if(!qualified||c?.torso_control!=true)packet.torso_lift_axis=0;
        if(!qualified||c?.gripper_control!=true){packet.hand_control_enabled=false;packet.left_closure=packet.right_closure=0;}
        if(!CanAction(status,packet.action,registered))packet.action="";
    }
}
