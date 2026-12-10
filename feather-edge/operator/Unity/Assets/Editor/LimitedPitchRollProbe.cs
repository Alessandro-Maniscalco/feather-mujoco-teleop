using System;
using UnityEngine;
public static class LimitedPitchRollProbe {
    static void Require(bool value,string label){if(!value)throw new Exception("Limited trial probe: "+label);}
    public static void RunAll(){Run();PhysicalControlProbe.Run();StereoPreviewProbe.Run();QuestBuild.FeedbackValidation();}
    public static void Run(){
        Require(LimitedPitchRollTrial.GrabGoal(1,0)==1,"grab starts at measured offset");
        Require(LimitedPitchRollTrial.GrabGoal(0,.1f)==5,"10 cm maps to 5 degrees");
        Require(LimitedPitchRollTrial.GrabGoal(0,-.1f)==-5,"negative displacement");
        Require(LimitedPitchRollTrial.GrabGoal(3,1)==5,"upper bound");
        Require(LimitedPitchRollTrial.GrabGoal(-3,-1)==-5,"lower bound");
        Require(LimitedPitchRollTrial.GrabGoal(1,float.NaN)==1,"nonfinite hand motion rejected");
        Require(Math.Abs(LimitedPitchRollTrial.NextGoal(0,5,.05f)-.0285f)<1e-6,"slow goal rate");
        Require(Math.Abs(LimitedPitchRollTrial.NextGoal(0,5,10)-.0285f)<1e-6,"frame gap cannot jump");
        Require(LimitedPitchRollTrial.NextGoal(1,float.NaN,.05f)==1,"nonfinite goal");
        Require(LimitedPitchRollTrial.NextGoal(1,5,float.NaN)==1,"nonfinite time");
        Require(LimitedPitchRollTrial.CanGrab(true,true,false,.09f),"fresh grip near handle");
        Require(!LimitedPitchRollTrial.CanGrab(true,true,true,.09f),"held grip cannot acquire");
        Require(!LimitedPitchRollTrial.CanGrab(true,true,false,.11f),"distant grip cannot acquire");
        Require(!LimitedPitchRollTrial.CanGrab(false,true,false,.09f),"unavailable cannot acquire");
        Require(!LimitedPitchRollTrial.CanGrab(true,true,false,float.NaN),"invalid distance");
        var state=JsonUtility.FromJson<LimitedPitchRollTrial.State>("{\"status\":\"running\",\"baseline_rad\":{\"SpL\":0.1,\"SrL\":-0.2},\"measured\":{\"SpL\":{\"position_rad\":0.1}}}");
        Require(state.baseline_rad.SpL==.1f&&state.baseline_rad.SrL==-.2f&&state.measured.SpL.position_rad==.1f,"measured baseline wire");
        var model=new MeasuredLeftModel();var zero=new float[7];
        Require(Vector3.Distance(model.Wrist(zero),new Vector3(-.169697f,-.802492f,.112693f))<.00001f,"URDF zero FK in left-base frame");
        var desired=new float[7];desired[0]=2*Mathf.Deg2Rad;desired[1]=-Mathf.Deg2Rad;
        var solved=model.ProjectPitchRoll(zero,model.Wrist(desired),0,0);
        Require(Mathf.Abs(solved.x-2)<.01f&&Mathf.Abs(solved.y+1)<.01f,"two-axis FK roundtrip");
        var extreme=model.ProjectPitchRoll(zero,Vector3.one*10,0,0);
        Require(Mathf.Abs(extreme.x)<=5&&Mathf.Abs(extreme.y)<=5,"Cartesian projection cannot widen joint bounds");
        Require(model.Scene(zero).poses.Length==56,"eight measured CAD poses");
        Require(QuestTeleop.DefaultGain==2,"original default gain retained");
        var root=new GameObject("Measured model probe");var scene=root.AddComponent<NativeRobotScene>();scene.Load("MeasuredLeftScene","MeasuredLeftGeometry");
        var alignment=new SceneAlignment{head_origin=new[]{0f,0f,0f},robot_eye=new[]{0f,0f,0f},yaw_rad=0,motion_scale=2};
        Require(scene.Apply(model.Scene(zero),alignment,new TrackedPose{tracked=true},true),"measured CAD model revision matches");
        var target=new GameObject("Measured wrist probe").transform;var wrist=model.WristState(zero);scene.Place(target,wrist.position,wrist.rotation_xyzw);
        Require(Vector3.Distance(target.position,model.Wrist(zero)/2)<.00001f,"measured wrist placement at gain two");
        target.position+=Vector3.right*.01f;var goal=scene.TargetPose(target);
        Require(Mathf.Abs(goal.position[1]-wrist.position[1]+.02f)<.00001f,"one centimetre controller delta gives two centimetres goal");
        UnityEngine.Object.DestroyImmediate(target.gameObject);UnityEngine.Object.DestroyImmediate(root);
        Debug.Log("LIMITED_MEASURED_SIM_RING_PROBE_PASSED 24");
    }
}
