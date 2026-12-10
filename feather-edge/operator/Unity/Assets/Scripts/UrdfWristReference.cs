using System;
using System.Collections;
using System.IO;
using UnityEngine;
using UnityEngine.Networking;
using UnityEngine.UI;
using UnityEngine.XR;

// Same Sim acquisition and Cartesian goal. Observation-only during speed trials.
public sealed class UrdfWristReference : MonoBehaviour {
    static UrdfWristReference activeReference;
    bool rightSide;string Side=>rightSide?"RIGHT":"LEFT";
    bool controlFresh,currentFeedbackFresh;
    public static bool CurrentFeedbackFresh=>activeReference?.currentFeedbackFresh==true&&rightReference?.currentFeedbackFresh==true;
    public static bool ControlFresh=>activeReference?.controlFresh==true&&rightReference?.controlFresh==true;
    public static TrackedPose LeftRequest=>activeReference?.controlFresh==true&&activeReference.target.Held?activeReference.Requested:null;
    static UrdfWristReference rightReference;
    public static TrackedPose RightRequest=>rightReference?.controlFresh==true&&rightReference.target.Held?rightReference.Requested:null;
    [Serializable] public class Settings { public bool urdf_reference_only,bounded_dual_teleop;public string robot_id,urdf_observation_url,urdf_observation_token; }
    [Serializable] public class Mount { public string revision,provenance;public bool physical_extrinsics_qualified;public float[] position,forward,up; }
    [Serializable] public class Sample { public float position_rad,age_upper_s,interpolation_gap_s;public double position_time_s; }
    [Serializable] public class Measurements { public Sample SpL,SrL,SwL,EpL,WwL,WrL,WpL,SpR,SrR,SwR,EpR,WwR,WrR,WpR; }
    [Serializable] public class Snapshot { public Measurements measured; }
    [Serializable] public class Observation { public string schema,status,reason;public int owner_pid;public bool control_eligible;public double capture_time_s,source_time_s;public Measurements measured;public Snapshot[] history;public CameraMotionPose.Data camera_motion; }
    Settings settings;Mount mount;Observation observed;double observedAt;float roundTrip;
    QuestTeleop app;NativeRobotScene scene;MeasuredLeftModel model;WristGrabTarget target;Transform hand;Text label;
    bool focused=true,paused,previousX=true,previousB=true;int ownerPid;
    Material rings;WristStatus pairedWrist;long pairedId;double pairedCapture,pairedAt;
    string pollStatus="starting",matchStatus="no observation";long httpCode;int historyCount;double nextDiagnostic;int evaluatedFrames,matchedFrames;double latestSource,historyMin,historyMax;
    Transform requestedMarker,measuredMarker;Material requestedMaterial;
    public TrackedPose Requested {get;private set;}
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Install(){new GameObject("URDF LEFT wrist reference").AddComponent<UrdfWristReference>();new GameObject("URDF RIGHT wrist reference").AddComponent<UrdfWristReference>().rightSide=true;}
    static string ConfigPath(){
#if UNITY_ANDROID && !UNITY_EDITOR
        using(var unity=new AndroidJavaClass("com.unity3d.player.UnityPlayer"))
        using(var activity=unity.GetStatic<AndroidJavaObject>("currentActivity"))
        using(var files=activity.Call<AndroidJavaObject>("getFilesDir"))return Path.Combine(files.Call<string>("getAbsolutePath"),"connection.json");
#else
        return Path.Combine(Application.persistentDataPath,"connection.json");
#endif
    }
    public static int ControllerLayer(bool right)=>right?2:1;
    public static Transform CreateRequestedMarker(Material material){
        var root=new GameObject("Requested wrist crosshair").transform;
        for(int axis=0;axis<3;axis++){
            var bar=GameObject.CreatePrimitive(PrimitiveType.Cube);bar.name="Goal axis "+axis;bar.transform.SetParent(root,false);
            bar.transform.localScale=new Vector3(axis==0?.014f:.0014f,axis==1?.014f:.0014f,axis==2?.014f:.0014f);
            var collider=bar.GetComponent<Collider>();if(Application.isPlaying)Destroy(collider);else DestroyImmediate(collider);
            bar.GetComponent<Renderer>().sharedMaterial=material;bar.GetComponent<Renderer>().localBounds=new Bounds(Vector3.zero,Vector3.one*1000);
        }
        root.gameObject.SetActive(false);return root;
    }
    IEnumerator Start(){
        try{settings=JsonUtility.FromJson<Settings>(File.ReadAllText(ConfigPath()));}catch{Destroy(gameObject);yield break;}
        if(settings?.urdf_reference_only!=true){Destroy(gameObject);yield break;}
        if(settings.robot_id!="carm-preview"||settings.urdf_observation_url!="http://127.0.0.1:9001"||string.IsNullOrEmpty(settings.urdf_observation_token)){
            Debug.LogError("URDF observation configuration rejected");Destroy(gameObject);yield break;
        }
        while(Camera.main==null||(app=FindFirstObjectByType<QuestTeleop>())==null)yield return null;
        mount=JsonUtility.FromJson<Mount>(Resources.Load<TextAsset>("UrdfCameraReference").text);
        model=new MeasuredLeftModel(rightSide?"MeasuredRightChain":"MeasuredLeftChain");scene=new GameObject("URDF camera wrist frame").AddComponent<NativeRobotScene>();
        scene.Load("MeasuredLeftScene","MeasuredLeftGeometry");
        if(mount.revision!=scene.Model.revision||mount.provenance!="cad_reference"||mount.physical_extrinsics_qualified){
            Debug.LogError("URDF camera reference binding rejected");Destroy(gameObject);yield break;
        }
        target=WristGrabTarget.Create("URDF "+Side,rightSide?new Color(1,.55f,.25f):new Color(.3f,.8f,1),ControllerLayer(rightSide));
        scene.CameraWorldAnchored=true;scene.ReferenceOutsideImage=true; // Local preview only; no motor acquisition authority.
        rings=new Material(Shader.Find("Feather/URDF Reference Rings"));target.GetComponent<Renderer>().sharedMaterial=rings;
        // Shader vertices are reprojected onto a1.5m image surface; Unity must
        // not cull them against the smaller original wrist's CPU bounds.
        target.GetComponent<Renderer>().localBounds=new Bounds(Vector3.zero,Vector3.one*100);
        var measured=new GameObject("Measured wrist while gripping",typeof(MeshFilter),typeof(MeshRenderer));
        measured.GetComponent<MeshFilter>().sharedMesh=target.GetComponent<MeshFilter>().sharedMesh;
        measured.GetComponent<MeshRenderer>().sharedMaterial=rings;measured.GetComponent<MeshRenderer>().localBounds=new Bounds(Vector3.zero,Vector3.one*100);measuredMarker=measured.transform;measuredMarker.localScale=Vector3.one*.09f;measured.SetActive(false);
        requestedMaterial=new Material(rings){color=new Color(1,.8f,.15f,1)};
        requestedMarker=CreateRequestedMarker(requestedMaterial);
        hand=new GameObject("URDF tracked grip").transform;
        var panel=new GameObject("URDF reference status",typeof(Canvas),typeof(CanvasScaler));panel.transform.SetParent(Camera.main.transform,false);
        panel.GetComponent<Canvas>().renderMode=RenderMode.WorldSpace;panel.transform.localPosition=new Vector3(0,rightSide?-.39f:-.24f,.85f);panel.transform.localScale=Vector3.one*.0012f;
        panel.GetComponent<RectTransform>().sizeDelta=new Vector2(670,120);
        var text=new GameObject("Text",typeof(RectTransform),typeof(Text));text.transform.SetParent(panel.transform,false);
        label=text.GetComponent<Text>();label.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");label.fontSize=19;label.color=Color.white;label.alignment=TextAnchor.MiddleCenter;label.raycastTarget=false;
        var rect=text.GetComponent<RectTransform>();rect.anchorMin=Vector2.zero;rect.anchorMax=Vector2.one;rect.offsetMin=rect.offsetMax=Vector2.zero;
        if(rightSide)rightReference=this;else {activeReference=this;StartCoroutine(Poll());}
    }
    public static bool Valid(Observation value,double capture,float networkSeconds){
        if(double.IsNaN(capture)||double.IsInfinity(capture)||value==null||double.IsNaN(value.capture_time_s)||double.IsInfinity(value.capture_time_s)||value.schema!="urdf-wrist-observation-v1"||value.control_eligible||value.owner_pid<=0||
            Math.Abs(value.capture_time_s-capture)>1e-6||!LimitedPitchRollTrial.Finite(networkSeconds)||networkSeconds<0)return false;
        var m=value.measured;if(m==null)return false;
        foreach(var s in new[]{m.SpL,m.SrL,m.SwL,m.EpL,m.WwL,m.WrL,m.WpL})
            if(s==null||!LimitedPitchRollTrial.Finite(s.position_rad)||!LimitedPitchRollTrial.Finite(s.age_upper_s)||s.age_upper_s<0||
                s.age_upper_s+networkSeconds>.25f||!LimitedPitchRollTrial.Finite(s.interpolation_gap_s)||s.interpolation_gap_s<0||s.interpolation_gap_s>.10f)return false;
        return true;
    }
    static Sample[] Rows(Measurements m,bool right=false)=>m==null?null:right?new[]{m.SpR,m.SrR,m.SwR,m.EpR,m.WwR,m.WrR,m.WpR}:new[]{m.SpL,m.SrL,m.SwL,m.EpL,m.WwL,m.WrL,m.WpL};
    public static bool FreshHistory(Observation value,float elapsed,bool right=false){
        if(value==null||value.schema!="urdf-wrist-observation-v1"||value.control_eligible||value.owner_pid<=0||value.history==null||value.history.Length==0||
            double.IsNaN(value.source_time_s)||double.IsInfinity(value.source_time_s)||value.source_time_s<=0||!LimitedPitchRollTrial.Finite(elapsed)||elapsed<0)return false;
        var rows=Rows(value.measured,right);if(rows==null)return false;
        foreach(var row in rows)if(row==null||!LimitedPitchRollTrial.Finite(row.position_rad)||!LimitedPitchRollTrial.Finite(row.age_upper_s)||row.age_upper_s<0||row.age_upper_s+elapsed>.25)return false;
        return true;
    }
    public static bool AtCapture(Observation value,double capture,float elapsed,out float[] angles){
        return AtCapture(value,capture,elapsed,out angles,out _);
    }
    public static bool AtCapture(Observation value,double capture,float elapsed,out float[] angles,out string reason,bool right=false,float maxCaptureAge=.25f){
        angles=null;reason="source contract/capture age";
        if(value==null||value.schema!="urdf-wrist-observation-v1"||value.control_eligible||value.owner_pid<=0||value.history==null||
            double.IsNaN(capture)||double.IsInfinity(capture)||double.IsNaN(value.source_time_s)||double.IsInfinity(value.source_time_s)||
            !LimitedPitchRollTrial.Finite(elapsed)||elapsed<0||capture<=0||value.source_time_s-capture+elapsed>maxCaptureAge)return false;
        reason="current measurements missing";var current=Rows(value.measured,right);if(current==null)return false;
        reason="current measurement age";foreach(var s in current)if(s==null||!LimitedPitchRollTrial.Finite(s.age_upper_s)||s.age_upper_s<0||s.age_upper_s+elapsed>.25)return false;
        var result=new float[7];
        for(int j=0;j<7;j++){
            Sample lo=null,hi=null;
            foreach(var snapshot in value.history){
                var rows=Rows(snapshot.measured,right);var s=rows?[j];
                if(s==null||!LimitedPitchRollTrial.Finite(s.position_rad)||double.IsNaN(s.position_time_s)||double.IsInfinity(s.position_time_s)||s.position_time_s<=0)continue;
                if(s.position_time_s<=capture&&(lo==null||s.position_time_s>lo.position_time_s))lo=s;
                if(s.position_time_s>=capture&&(hi==null||s.position_time_s<hi.position_time_s))hi=s;
            }
            if(lo==null||hi==null){reason="joint "+j+" capture unbracketed";return false;}
            double gap=hi.position_time_s-lo.position_time_s;
            if(gap>.10||value.source_time_s-lo.position_time_s+elapsed>maxCaptureAge||value.source_time_s<hi.position_time_s){reason="joint "+j+" bracket gap/age";return false;}
            float mix=gap==0?0:(float)((capture-lo.position_time_s)/gap);result[j]=Mathf.Lerp(lo.position_rad,hi.position_rad,mix);
        }
        angles=result;reason="matched";return true;
    }
    public static bool TryReferenceFrame(CameraFrame frame,out CameraFrame reference){
        reference=frame;if(frame==null||activeReference?.mount==null)return false;
        var current=activeReference;reference=frame.Copy();
        float elapsed=current.roundTrip+(float)(Time.realtimeSinceStartupAsDouble-current.observedAt);
        if(!CameraMotionPose.TryPose(current.observed?.camera_motion,frame,current.observed?.source_time_s??0,elapsed,current.mount.position,out var pose,current.settings.bounded_dual_teleop ? BoundedDisplayAge : .25f))return false;
        var baseline=frame.intrinsics?.stereo_baseline_m??0;
        var cameraRight=Vector3.Cross(NativeRobotScene.Position(pose.up),NativeRobotScene.Position(pose.forward)).normalized;
        var center=NativeRobotScene.Position(pose.position)+cameraRight*(baseline*.5f);
        pose.position=new[]{center.z,-center.x,center.y};reference.camera=pose;
        return true;
    }
    public static bool SameVisualPair(CameraFrame frame,long id,double capture,double elapsed,bool active){
        return active&&frame!=null&&frame.frame_id==id&&!double.IsNaN(capture)&&!double.IsInfinity(capture)&&Math.Abs(frame.capture_time_s-capture)<.00001&&elapsed>=0&&elapsed<=WristGrabTarget.RecoverySeconds;
    }
    public const float BoundedDisplayAge=.5f;
    public static bool CameraPresentationEligible(Observation value,CameraFrame frame,float elapsed,float[] mount,float budget){
        if(value==null||value.schema!="urdf-wrist-observation-v1"||value.control_eligible||value.owner_pid<=0||frame==null||mount==null||!LimitedPitchRollTrial.Finite(elapsed)||elapsed<0)return false;
        // Exact image/IMU geometry remains required. Wrist groups are admitted
        // separately by AtCapture; their absence cannot freeze live video.
        return CameraMotionPose.TryPose(value.camera_motion,frame,value.source_time_s,elapsed,mount,out _,budget);
    }
    public static bool CanPresent(CameraFrame frame){
        var current=activeReference;if(current==null||frame==null||current.observed==null)return false;
        float elapsed=(float)(Time.realtimeSinceStartupAsDouble-current.observedAt);
        return elapsed>=0&&elapsed<.15f&&CameraPresentationEligible(current.observed,frame,current.roundTrip+elapsed,current.mount?.position,current.settings.bounded_dual_teleop?BoundedDisplayAge:.25f)&&TryReferenceFrame(frame,out _);
    }
    IEnumerator Poll(){while(true){
        if(focused&&!paused){
            double began=Time.realtimeSinceStartupAsDouble;
            using(var request=UnityWebRequest.Get(settings.urdf_observation_url+"/state")){
                request.SetRequestHeader("X-Observation-Token",settings.urdf_observation_token);request.timeout=1;yield return request.SendWebRequest();
                roundTrip=(float)(Time.realtimeSinceStartupAsDouble-began);httpCode=request.responseCode;pollStatus=request.result.ToString();Observation next=null;
                if(request.result==UnityWebRequest.Result.Success)try{next=JsonUtility.FromJson<Observation>(request.downloadHandler.text);}catch{}
                historyCount=next?.history?.Length??0;
                latestSource=next?.source_time_s??0;historyMin=double.PositiveInfinity;historyMax=0;
                if(next?.history!=null)foreach(var snapshot in next.history){var sample=snapshot?.measured?.SpL;if(sample!=null){historyMin=Math.Min(historyMin,sample.position_time_s);historyMax=Math.Max(historyMax,sample.position_time_s);}}
                // Observation must continue before the first image is admitted,
                // and during stale-image holds, so presentation cannot deadlock.
                if(FreshHistory(next,roundTrip,rightSide)){
                    if(ownerPid!=next.owner_pid){target.ResetSelection();Requested=null;pairedWrist=null;ownerPid=next.owner_pid;}
                    observed=next;observedAt=Time.realtimeSinceStartupAsDouble;
                }else observed=null;
            }
        }else observed=null;
        yield return null;
    }}

    void Update(){
        if(target==null||label==null)return;
        if(rightSide){observed=activeReference?.observed;observedAt=activeReference?.observedAt??0;roundTrip=activeReference?.roundTrip??0;int pid=observed?.owner_pid??0;if(pid!=ownerPid){target.ResetSelection();Requested=null;pairedWrist=null;ownerPid=pid;}}
        app.ReadUrdfInputs(out var leftPose,out var rightPose,out var headPose,out bool x,out bool b,out _);
        var pose=rightSide?rightPose:leftPose;
        bool tracking=focused&&!paused&&pose?.tracked==true&&headPose?.tracked==true;
        bool grip=pose?.clutch==true;
        if(x){target.ResetSelection();scene.ResetAlignment();if(!rightSide)app.RecenterUrdfPreview();Requested=null;}
        if(b){target.ResetSelection();Requested=null;}
        if(pose?.position?.Length==3&&pose.rotation_xyzw?.Length==4){
            var p=new Vector3(pose.position[0],pose.position[1],pose.position[2]);var q=new Quaternion(pose.rotation_xyzw[0],pose.rotation_xyzw[1],pose.rotation_xyzw[2],pose.rotation_xyzw[3]);
            var parent=Camera.main.transform.parent;hand.SetPositionAndRotation(parent==null?p:parent.TransformPoint(p),parent==null?q:parent.rotation*q);
        }else tracking=false;
        bool cameraReady=app.TryGetUrdfPreview(out var frame,out var origin,out var rotation,out double cameraAge);
        float[] angles=null;
        bool fresh=observed!=null&&Time.realtimeSinceStartupAsDouble-observedAt<.15&&cameraReady&&
            // Evaluate the exact displayed frame against original measured history.
            AtCapture(observed,frame.capture_time_s,roundTrip+(float)(Time.realtimeSinceStartupAsDouble-observedAt),out angles,out matchStatus,rightSide,settings.bounded_dual_teleop?BoundedDisplayAge:.25f)&&TryReferenceFrame(frame,out _);
        float currentElapsed=roundTrip+(float)(Time.realtimeSinceStartupAsDouble-observedAt);
        bool currentFresh=FreshHistory(observed,currentElapsed,rightSide);
        // Encoder freshness admits head input independently of controller
        // visibility. Each wrist still requires its own fresh tracked grip.
        currentFeedbackFresh=currentFresh;
        controlFresh=fresh&&tracking&&currentFeedbackFresh;evaluatedFrames++;if(fresh)matchedFrames++;
        bool heldImagePair=!fresh&&pairedWrist!=null&&SameVisualPair(frame,pairedId,pairedCapture,Time.realtimeSinceStartupAsDouble-pairedAt,focused&&!paused);
        WristStatus wrist=heldImagePair?pairedWrist:null;
        if(fresh){
            wrist=model.WristState(angles);pairedWrist=wrist;pairedId=frame.frame_id;pairedCapture=frame.capture_time_s;pairedAt=Time.realtimeSinceStartupAsDouble;
            TryReferenceFrame(frame,out var reference);
            reference.left=new HandScreenBox{position=wrist.position,rotation_xyzw=wrist.rotation_xyzw};reference.right=reference.left;
            var headCamera=Camera.main.transform;
            var alignment=new SceneAlignment{head_origin=new[]{headCamera.position.x,headCamera.position.y,headCamera.position.z},head_rotation_xyzw=new[]{headCamera.rotation.x,headCamera.rotation.y,headCamera.rotation.z,headCamera.rotation.w},motion_scale=QuestTeleop.DefaultGain,calibration_sequence=1};
            app.ShareUrdfAnchor(scene);
            scene.ApplyCamera(reference,alignment,new TrackedPose{tracked=tracking,position=alignment.head_origin,rotation_xyzw=alignment.head_rotation_xyzw},true,false);
            foreach(var material in new[]{rings,requestedMaterial}){
                material.SetVector("_ReferenceOrigin",origin);material.SetVector("_ReferenceRight",rotation*Vector3.right);
                material.SetVector("_ReferenceUp",rotation*Vector3.up);
                material.SetVector("_ReferenceForward",rotation*Vector3.forward);
                material.SetFloat("_ProjectSurface",1);
                material.SetFloat("_CurvedSurface",app.UrdfCurved?1:0);
                material.SetFloat("_HalfBaseline",(frame.intrinsics?.stereo_baseline_m??0)/(2*QuestTeleop.DefaultGain));
            }
        }else scene.gameObject.SetActive(heldImagePair);
        // A frame's short interpolation wait retains the Sim local selection.
        // Stale data cannot acquire a ring or publish any request to hardware.
        var currentRows=Rows(observed?.measured,rightSide);
        WristStatus currentWrist=null;if(currentFresh&&currentRows!=null){var currentAngles=new float[7];for(int i=0;i<7;i++)currentAngles[i]=currentRows[i].position_rad;currentWrist=model.WristState(currentAngles);}
        bool held=target.Step(scene,wrist,hand,tracking,grip,controlFresh,current:currentWrist,recoverable:true);
        if(held){Requested=target.Goal(scene);scene.Place(requestedMarker,Requested.position,Requested.rotation_xyzw);}
        requestedMarker.gameObject.SetActive(held&&fresh);
        measuredMarker.gameObject.SetActive(target.Held&&(fresh||heldImagePair));
        if(target.Held&&(fresh||heldImagePair))scene.Place(measuredMarker,wrist.position,wrist.rotation_xyzw);
        bool onImage=false;
        if(fresh&&TryReferenceFrame(frame,out var currentFrame)&&CameraLens.TryCreate(frame,out var lens))
            onImage=lens.Visible(Quaternion.Inverse(Quaternion.LookRotation(NativeRobotScene.Position(currentFrame.camera.forward),NativeRobotScene.Position(currentFrame.camera.up)))*(NativeRobotScene.Position(wrist.position)-NativeRobotScene.Position(currentFrame.camera.position)));
        string status=!fresh?(heldImagePair?"Image and wrist frozen · Waiting for fresh feedback":"Waiting for matching camera and measured wrist"):target.ReadyToGrab?"Grip "+Side+" wrist ring":held?"Requested wrist goal":onImage?"Move "+Side+" controller to wrist ring":"Wrist outside camera image · Look down toward the measured ring";
        if(Time.realtimeSinceStartupAsDouble>=nextDiagnostic){
            nextDiagnostic=Time.realtimeSinceStartupAsDouble+2;
            Debug.Log($"QUEST_URDF side={Side} fresh={fresh} camera={cameraReady} camera_age_ms={cameraAge*1000:F1} capture_s={frame?.capture_time_s:F6} source_s={latestSource:F6} history_lo_s={historyMin:F6} history_hi_s={historyMax:F6} matched_frames={matchedFrames}/{evaluatedFrames} http={httpCode} result={pollStatus} rtt_ms={roundTrip*1000:F1} history={historyCount} match={matchStatus} tracked={tracking} grip={grip} near={target.Near} ready={target.ReadyToGrab} held={target.Held} scene={scene.Ready} visual_pair_held={heldImagePair} on_image={onImage} ring_enabled={target.GetComponent<Renderer>().enabled} ring_world={target.transform.position} origin={origin} optical_forward={rotation*Vector3.forward}");matchedFrames=evaluatedFrames=0;
        }
        label.text="URDF "+Side+" WRIST · GAIN 2\n"+status+"\nIMU orientation · CAD mount unverified · Measured wrist / requested goal · X: recenter · B: release";
    }
    void OnDestroy(){if(activeReference==this)activeReference=null;if(rightReference==this)rightReference=null;}
    void OnApplicationFocus(bool value){focused=value;if(!value)target?.ResetSelection();}
    void OnApplicationPause(bool value){paused=value;if(value)target?.ResetSelection();}
}
