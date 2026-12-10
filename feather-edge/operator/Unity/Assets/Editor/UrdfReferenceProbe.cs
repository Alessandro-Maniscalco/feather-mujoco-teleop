using System;
using UnityEngine;
public static class UrdfReferenceProbe {
    static void Require(bool value,string label){if(!value)throw new Exception("URDF reference probe: "+label);}
    public static void RunAll(){Run();LimitedPitchRollProbe.RunAll();}
    public static void Run(){
        var mount=JsonUtility.FromJson<UrdfWristReference.Mount>(Resources.Load<TextAsset>("UrdfCameraReference").text);
        Require(mount.provenance=="cad_reference"&&!mount.physical_extrinsics_qualified,"CAD reference never asserts physical qualification");
        Require(Vector3.Distance(NativeRobotScene.Position(mount.position),new Vector3(.080415f,.279253f,.168028f))<1e-6,"URDF relative camera origin");
        var model=new MeasuredLeftModel();var angles=new float[7];angles[0]=Mathf.PI/2;var wrist=model.WristState(angles);
        var root=new GameObject("URDF reference probe");var scene=root.AddComponent<NativeRobotScene>();scene.Load("MeasuredLeftScene","MeasuredLeftGeometry");
        Require(scene.Model.revision==mount.revision,"camera and left chain same exact URDF");
        var frame=new CameraFrame{frame_id=17,view="robot",width=1280,height=720,capture_time_s=12,
            camera=new FrameCameraPose{position=mount.position,forward=mount.forward,up=mount.up},
            left=new HandScreenBox{position=wrist.position,rotation_xyzw=wrist.rotation_xyzw},right=new HandScreenBox{position=wrist.position,rotation_xyzw=wrist.rotation_xyzw},
            intrinsics=new CameraIntrinsics{width=1280,height=720,fx=640,fy=640,cx=640,cy=360,projection="rectified_pinhole",pixel_coordinates="continuous_image_edges",eye="mono"}};
        var origin=new Vector3(2,1,-3);var rotation=Quaternion.Euler(20,35,0);
        var alignment=new SceneAlignment{head_origin=new[]{origin.x,origin.y,origin.z},head_rotation_xyzw=new[]{rotation.x,rotation.y,rotation.z,rotation.w},motion_scale=2,calibration_sequence=1};
        Require(scene.ApplyCamera(frame,alignment,new TrackedPose{position=alignment.head_origin,rotation_xyzw=alignment.head_rotation_xyzw,tracked=true},true,false),"reference uses captured camera projection");
        var marker=new GameObject("registered wrist").transform;scene.Place(marker,wrist.position,wrist.rotation_xyzw);
        Require(Vector3.Distance(marker.position,origin+rotation*(NativeRobotScene.Position(wrist.position)-NativeRobotScene.Position(mount.position))/2)<1e-5,"measured wrist exactly camera-relative, independent of view yaw");
        var before=scene.TargetPose(marker);marker.position+=rotation*Vector3.right*.01f;var after=scene.TargetPose(marker);
        Require(Mathf.Abs(after.position[1]-before.position[1]+.02f)<1e-5,"registered frame retains gain two");
        Require(Shader.Find("Feather/URDF Reference Rings")!=null,"stereo registration shader present");
        string row="{\"position_rad\":0,\"age_upper_s\":0.02,\"interpolation_gap_s\":0.05}";
        var value=JsonUtility.FromJson<UrdfWristReference.Observation>("{\"schema\":\"urdf-wrist-observation-v1\",\"owner_pid\":123,\"capture_time_s\":12,\"measured\":{\"SpL\":"+row+",\"SrL\":"+row+",\"SwL\":"+row+",\"EpL\":"+row+",\"WwL\":"+row+",\"WrL\":"+row+",\"WpL\":"+row+"}}");
        Require(UrdfWristReference.Valid(value,12,.02f),"seven capture-bracketed measurements accepted");
        Require(!UrdfWristReference.Valid(value,13,.02f),"different displayed capture rejected");
        Require(!UrdfWristReference.Valid(value,double.NaN,.02f),"invalid capture timestamp rejected");
        Require(!UrdfWristReference.Valid(value,12,.25f),"network delay cannot freshen measurements");
        value.control_eligible=true;Require(!UrdfWristReference.Valid(value,12,.02f),"motor authority rejected by read-only app");
        value.control_eligible=false;value.source_time_s=12.1;var lo=new UrdfWristReference.Measurements();var hi=new UrdfWristReference.Measurements();
        lo.SpL=lo.SrL=lo.SwL=lo.EpL=lo.WwL=lo.WrL=lo.WpL=new UrdfWristReference.Sample{position_rad=0,position_time_s=11.98};
        hi.SpL=hi.SrL=hi.SwL=hi.EpL=hi.WwL=hi.WrL=hi.WpL=new UrdfWristReference.Sample{position_rad=.1f,position_time_s=12.03};
        value.history=new[]{new UrdfWristReference.Snapshot{measured=lo},new UrdfWristReference.Snapshot{measured=hi}};
        Require(UrdfWristReference.FreshHistory(value,.02f)&&!UrdfWristReference.AtCapture(value,12.05,.02f,out _),"fresh history is cached without admitting unbracketed current image");
        Require(!UrdfWristReference.FreshHistory(value,.25f),"history admission retains network plus source freshness bound");
        value.control_eligible=true;Require(!UrdfWristReference.FreshHistory(value,.02f),"history cache rejects motor authority");value.control_eligible=false;
        Require(UrdfWristReference.AtCapture(value,12,.02f,out var interpolated)&&Mathf.Abs(interpolated[0]-.04f)<1e-5,"local exact-capture interpolation survives video advancing during HTTP");
        Require(!UrdfWristReference.AtCapture(value,12.05,.02f,out _),"unbracketed capture rejected");
        Require(!UrdfWristReference.AtCapture(value,12,.15f,out _),"cached history cannot freshen old source");
        Require(!UrdfWristReference.CanPresent(new CameraFrame{capture_time_s=12}),"presentation waits for observer bootstrap");
        var observerObject=new GameObject("reference presentation probe");observerObject.SetActive(false);
        var observer=observerObject.AddComponent<UrdfWristReference>();
        var fields=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        typeof(UrdfWristReference).GetField("activeReference",System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Static).SetValue(null,observer);
        typeof(UrdfWristReference).GetField("observed",fields).SetValue(observer,value);
        typeof(UrdfWristReference).GetField("observedAt",fields).SetValue(observer,Time.realtimeSinceStartupAsDouble);
        typeof(UrdfWristReference).GetField("roundTrip",fields).SetValue(observer,.02f);
        Require(UrdfWristReference.CanPresent(new CameraFrame{capture_time_s=12}),"presentation admits capture with original encoder brackets");
        Require(!UrdfWristReference.CanPresent(new CameraFrame{capture_time_s=12.05}),"presentation preserves previous pixels while new capture is unbracketed");
        typeof(UrdfWristReference).GetField("observedAt",fields).SetValue(observer,Time.realtimeSinceStartupAsDouble-.16);
        Require(!UrdfWristReference.CanPresent(new CameraFrame{capture_time_s=12}),"presentation does not re-use expired observation cache");
        UnityEngine.Object.DestroyImmediate(observerObject);
        Require(!UrdfWristReference.CanPresent(new CameraFrame{capture_time_s=12}),"presentation clears destroyed reference");
        scene.ResetAlignment();var recentered=Quaternion.Euler(0,65,0);alignment.head_rotation_xyzw=new[]{recentered.x,recentered.y,recentered.z,recentered.w};
        scene.ApplyCamera(frame,alignment,new TrackedPose{position=alignment.head_origin,rotation_xyzw=alignment.head_rotation_xyzw,tracked=true},true,false);scene.Place(marker,wrist.position,wrist.rotation_xyzw);
        Require(Vector3.Distance(marker.position,origin+recentered*(NativeRobotScene.Position(wrist.position)-NativeRobotScene.Position(mount.position))/2)<1e-5,"recenter updates camera and wrist together");
        UnityEngine.Object.DestroyImmediate(marker.gameObject);UnityEngine.Object.DestroyImmediate(root);
        Debug.Log("URDF_REFERENCE_PROBE_PASSED 24");
    }
}
