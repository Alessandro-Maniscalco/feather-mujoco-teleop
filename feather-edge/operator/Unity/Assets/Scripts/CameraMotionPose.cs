using System;
using UnityEngine;
// IMU gives gravity-referenced rotation. CAD supplies unqualified mount position.
// No headset pitch, commanded angles, or identity fallback are camera feedback.
public static class CameraMotionPose {
    [Serializable] public class Row { public uint frame_id;public double capture_time_s,sensor_time_s,image_sensor_delta_s;public float[] imu_orientation_xyzw; }
    [Serializable] public class Data { public string schema,coordinate_system;public bool available,physical_extrinsics_qualified,translation_measured;public float[] imu_to_left_camera_rotation_xyzw;public Row[] history; }
    static bool QuaternionValue(float[] v,out Quaternion q){
        q=Quaternion.identity;if(v?.Length!=4)return false;
        float n=0;foreach(var f in v){if(float.IsNaN(f)||float.IsInfinity(f))return false;n+=f*f;}
        if(Mathf.Abs(n-1)>.025f)return false;
        // IMAGE right/down/forward to Unity right/up/forward, reflection of Y.
        q=new Quaternion(-v[0],v[1],-v[2],v[3]).normalized;return true;
    }
    static float[] Robot(Vector3 v)=>new[]{v.z,-v.x,v.y};
    public static bool TryPose(Data data,CameraFrame frame,double source,float elapsed,float[] mount,out FrameCameraPose pose,float maxCaptureAge=.25f){
        pose=null;
        if(data?.available!=true||data.schema!="zed-image-imu-v1"||data.coordinate_system!="IMAGE_X_RIGHT_Y_DOWN_Z_FORWARD"||data.history==null||frame==null||mount?.Length!=3||
            double.IsNaN(source)||double.IsInfinity(source)||float.IsNaN(elapsed)||float.IsInfinity(elapsed)||elapsed<0||
            source-frame.capture_time_s<-.005||source-frame.capture_time_s+elapsed>maxCaptureAge||!QuaternionValue(data.imu_to_left_camera_rotation_xyzw,out var factory))return false;
        Row found=null;foreach(var row in data.history)if(row!=null&&row.frame_id==frame.frame_id&&Math.Abs(row.capture_time_s-frame.capture_time_s)<.00001)found=row;
        if(found==null||double.IsNaN(found.image_sensor_delta_s)||Math.Abs(found.image_sensor_delta_s)>.02||!QuaternionValue(found.imu_orientation_xyzw,out var imu))return false;
        var camera=imu*Quaternion.Inverse(factory);
        // Neck yaw and pitch pivots in the same URDF left-base frame. Only the
        // static mount offset is assumed. World/body yaw is still unqualified.
        var home=NativeRobotScene.Position(mount);
        var offset=NativeRobotScene.Position(new float[]{0,-.031315f,.0556f});
        var yawToPitch=NativeRobotScene.Position(new float[]{0,.0305f,.0298f});
        var yawPivot=home-offset-yawToPitch;
        var right=camera*Vector3.right;
        if(right.x*right.x+right.z*right.z<.01f)return false;
        var yaw=Quaternion.Euler(0,Mathf.Atan2(-right.z,right.x)*Mathf.Rad2Deg,0);
        var position=yawPivot+yaw*yawToPitch+camera*offset;
        pose=new FrameCameraPose{position=Robot(position),forward=Robot(camera*Vector3.forward),up=Robot(camera*Vector3.up)};
        return true;
    }
}
