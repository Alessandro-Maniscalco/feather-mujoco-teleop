using System;
using System.Collections;
using System.IO;
using System.Text;
using UnityEngine;
using UnityEngine.Networking;
using UnityEngine.UI;
using UnityEngine.XR;

// Separate attended joint trial. Never asserts PhysicalSourceGate qualifications
// or publishes full-arm/Cartesian commands. Existing preview remains separate.
public sealed class LimitedPitchRollTrial : MonoBehaviour {
    [Serializable] public class Settings { public bool urdf_reference_only;public string robot_id,limited_control_url,limited_control_token; }
    [Serializable] public class Offsets { public float SpL,SrL; }
    [Serializable] public class Input { public string ticket;public long sequence;public Offsets offsets; }
    [Serializable] public class Measurement { public float position_rad,velocity_rad_s,effort_nm; }
    [Serializable] public class Measurements { public Measurement SpL,SrL,SwL,EpL,WwL,WrL,WpL; }
    [Serializable] public class State { public string status,reason,input_ticket;public bool can_start;public Measurements measured;public Offsets baseline_rad; }
    Settings settings;State state;Text label;float pitch,roll;double stateAt;long sequence;
    bool prevA=true,prevB=true,prevGrip=true,prevX=true,clutched,busy,focused=true,paused,stopped,handlePlaced;
    NativeRobotScene measuredScene;MeasuredLeftModel measuredModel;WristGrabTarget wristTarget;Transform controller;SceneAlignment alignment;
    public const float GrabRadius=.10f;
    string note="Connecting, no motion enabled";

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Install(){new GameObject("LimitedPitchRollTrial").AddComponent<LimitedPitchRollTrial>();}
    static string ConfigPath(){
#if UNITY_ANDROID && !UNITY_EDITOR
        using(var unity=new AndroidJavaClass("com.unity3d.player.UnityPlayer"))
        using(var activity=unity.GetStatic<AndroidJavaObject>("currentActivity"))
        using(var files=activity.Call<AndroidJavaObject>("getFilesDir"))
            return Path.Combine(files.Call<string>("getAbsolutePath"),"connection.json");
#else
        return Path.Combine(Application.persistentDataPath,"connection.json");
#endif
    }
    IEnumerator Start(){
        try{settings=JsonUtility.FromJson<Settings>(File.ReadAllText(ConfigPath()));}catch{Destroy(gameObject);yield break;}
        if(settings==null||settings.urdf_reference_only||string.IsNullOrEmpty(settings.limited_control_url)){Destroy(gameObject);yield break;}
        // The ordinary app MUST stay on camera preview, with no full control path.
        if(settings.robot_id!="carm-preview"||settings.limited_control_url!="http://127.0.0.1:8990"||string.IsNullOrEmpty(settings.limited_control_token)){
            Debug.LogError("Limited trial configuration rejected");Destroy(gameObject);yield break;
        }
        while(Camera.main==null)yield return null;
        var panel=new GameObject("LimitedTrialStatus",typeof(Canvas),typeof(CanvasScaler),typeof(Image));
        var canvas=panel.GetComponent<Canvas>();canvas.renderMode=RenderMode.WorldSpace;
        var background=panel.GetComponent<Image>();background.color=new Color(0,0,0,.8f);background.raycastTarget=false;
        panel.transform.SetParent(Camera.main.transform,false);panel.transform.localPosition=new Vector3(0,-.24f,.85f);
        panel.transform.localScale=Vector3.one*.0012f;
        var rect=panel.GetComponent<RectTransform>();rect.sizeDelta=new Vector2(620,175);
        var text=new GameObject("Text",typeof(RectTransform),typeof(Text));text.transform.SetParent(panel.transform,false);
        label=text.GetComponent<Text>();label.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");label.fontSize=20;label.color=Color.white;
        label.alignment=TextAnchor.MiddleCenter;var rt=text.GetComponent<RectTransform>();rt.anchorMin=Vector2.zero;rt.anchorMax=Vector2.one;rt.offsetMin=rt.offsetMax=Vector2.zero;
        CreateHandle();DontDestroyOnLoad(gameObject);StartCoroutine(Heartbeat());StartCoroutine(Poll());
    }
    public static bool Finite(float value){return !float.IsNaN(value)&&!float.IsInfinity(value);}
    public static float GrabGoal(float initial,float displacement){
        return Finite(initial)&&Finite(displacement)?Mathf.Clamp(initial+displacement*50,-5,5):initial;
    }
    public static float NextGoal(float current,float wanted,float dt){
        if(!Finite(current)||!Finite(wanted)||!Finite(dt))return current;
        return Mathf.MoveTowards(current,Mathf.Clamp(wanted,-5,5),.57f*Mathf.Clamp(dt,0,.05f));
    }
    public static bool CanGrab(bool eligible,bool grip,bool previousGrip,float distance){
        return eligible&&grip&&!previousGrip&&Finite(distance)&&distance>=0&&distance<=GrabRadius;
    }
    void CreateHandle(){
        measuredScene=new GameObject("Measured LEFT arm CAD").AddComponent<NativeRobotScene>();
        measuredScene.Load("MeasuredLeftScene","MeasuredLeftGeometry");measuredModel=new MeasuredLeftModel();
        wristTarget=WristGrabTarget.Create("MEASURED LEFT",new Color(.3f,.8f,1),1);
        controller=new GameObject("Measured trial controller").transform;
    }
    void PlaceHandle(){
        var c=Camera.main.transform;var yaw=Quaternion.Euler(0,c.eulerAngles.y,0);
        // View placement only. This CAD reference is not camera registration.
        alignment=new SceneAlignment{head_origin=new[]{c.position.x,c.position.y,c.position.z},
            robot_eye=new[]{-.70f,-.15f,.45f},yaw_rad=c.eulerAngles.y*Mathf.Deg2Rad,motion_scale=QuestTeleop.DefaultGain};
        handlePlaced=true;
    }
    float[] MeasuredAngles(){
        var m=state?.measured;
        if(m?.SpL==null||m.SrL==null||m.SwL==null||m.EpL==null||m.WwL==null||m.WrL==null||m.WpL==null)return null;
        return new[]{m.SpL.position_rad,m.SrL.position_rad,m.SwL.position_rad,m.EpL.position_rad,m.WwL.position_rad,m.WrL.position_rad,m.WpL.position_rad};
    }
    bool ControllerPoint(InputDevice device,out Vector3 point){
        point=Vector3.zero;
        if(!Tracked(device)||!device.TryGetFeatureValue(CommonUsages.devicePosition,out Vector3 local)||!Finite(local.x)||!Finite(local.y)||!Finite(local.z))return false;
        var parent=Camera.main.transform.parent;point=parent==null?local:parent.TransformPoint(local);return true;
    }
    bool MeasuredOffsets(out float p,out float r){
        p=r=0;
        if(state?.baseline_rad==null||state.measured?.SpL==null||state.measured.SrL==null)return false;
        p=(state.measured.SpL.position_rad-state.baseline_rad.SpL)*Mathf.Rad2Deg;
        r=(state.measured.SrL.position_rad-state.baseline_rad.SrL)*Mathf.Rad2Deg;
        return Finite(p)&&Finite(r)&&Mathf.Abs(p)<=5&&Mathf.Abs(r)<=5;
    }
    static bool Tracked(InputDevice d){return d.isValid&&d.TryGetFeatureValue(CommonUsages.isTracked,out bool t)&&t;}
    bool ReadyTracking(){return focused&&!paused&&Tracked(InputDevices.GetDeviceAtXRNode(XRNode.Head))&&Tracked(InputDevices.GetDeviceAtXRNode(XRNode.LeftHand))&&Tracked(InputDevices.GetDeviceAtXRNode(XRNode.RightHand));}
    void Update(){
        if(settings==null||label==null)return;
        var left=InputDevices.GetDeviceAtXRNode(XRNode.LeftHand);var right=InputDevices.GetDeviceAtXRNode(XRNode.RightHand);
        right.TryGetFeatureValue(CommonUsages.primaryButton,out bool a);right.TryGetFeatureValue(CommonUsages.secondaryButton,out bool b);
        left.TryGetFeatureValue(CommonUsages.gripButton,out bool grip);
        bool tracked=ReadyTracking()&&ControllerPoint(left,out Vector3 handPoint);
        ControllerPoint(left,out handPoint);controller.position=handPoint;
        if(left.TryGetFeatureValue(CommonUsages.deviceRotation,out Quaternion handRotation))controller.rotation=handRotation;
        if(focused&&!paused&&Tracked(InputDevices.GetDeviceAtXRNode(XRNode.Head))&&!handlePlaced)PlaceHandle();
        if(b&&!prevB)StopTrial("B Freeze");
        if(a&&!prevA&&tracked&&state!=null&&state.can_start&&!stopped){pitch=roll=0;PlaceHandle();StartCoroutine(Post("start",null));}
        // Original X is deliberate view recenter, never clears a physical Stop.
        left.TryGetFeatureValue(CommonUsages.primaryButton,out bool x);
        if(x&&!prevX&&tracked&&!grip){wristTarget.ResetSelection();PlaceHandle();}
        prevX=x;prevA=a;prevB=b;
        bool fresh=Time.realtimeSinceStartupAsDouble-stateAt<.15;
        bool eligible=tracked&&fresh&&!stopped&&state!=null&&state.status=="running";
        var angles=MeasuredAngles();bool moving=false;
        if(handlePlaced&&angles!=null){
            measuredScene.Apply(measuredModel.Scene(angles),alignment,new TrackedPose{tracked=true},true);
            var wrist=measuredModel.WristState(angles);
            moving=wristTarget.Step(measuredScene,wrist,controller,tracked,grip,eligible);
        }
        if(clutched&&!moving){
            if(!tracked||!fresh)StopTrial("Tracking or feedback unavailable");
            else if(!stopped&&state?.status=="running")StartCoroutine(Post("hold_live",null));
        }
        if(moving&&!clutched){
            if(MeasuredOffsets(out float p,out float r)){pitch=p;roll=r;}
            else {moving=false;wristTarget.ResetSelection();}
        }
        clutched=moving;prevGrip=grip;
        if(moving){
            var goal=wristTarget.Goal(measuredScene);
            var offsets=measuredModel.ProjectPitchRoll(angles,NativeRobotScene.Position(goal.position),state.baseline_rad.SpL,state.baseline_rad.SrL);
            pitch=NextGoal(pitch,offsets.x,Time.unscaledDeltaTime);roll=NextGoal(roll,offsets.y,Time.unscaledDeltaTime);
            if(!busy&&!string.IsNullOrEmpty(state.input_ticket)){
                var packet=new Input{ticket=state.input_ticket,sequence=sequence++,offsets=new Offsets{SpL=pitch,SrL=roll}};
                state.input_ticket=null;StartCoroutine(SendTarget(JsonUtility.ToJson(packet)));
            }
        }
        string actual=state?.measured?.SpL==null?"":$"Measured pitch {state.measured.SpL.position_rad*Mathf.Rad2Deg:F1}° / roll {state.measured.SrL.position_rad*Mathf.Rad2Deg:F1}°";
        label.text="LIMITED LEFT PITCH / ROLL ONLY · OTHER JOINTS HELD\nA: Start · LEFT grip: measured wrist ring · X: view recenter · B: FREEZE\nSIM WRIST RINGS · GAIN 2 · pitch/roll projection ±5° · ≤0.57°/s\n"+(tracked?"Tracking ready":"Tracking unavailable")+" · "+(state==null?note:state.status+": "+state.reason)+"\n"+actual;
    }
    IEnumerator SendTarget(string body){busy=true;yield return Post("remote_target",body);busy=false;if(!clutched&&!stopped)yield return Post("hold_live",null);}
    IEnumerator Post(string route,string body){
        using(var r=new UnityWebRequest(settings.limited_control_url+"/"+route,"POST")){
            if(body!=null){r.uploadHandler=new UploadHandlerRaw(Encoding.UTF8.GetBytes(body));r.SetRequestHeader("Content-Type","application/json");}
            r.downloadHandler=new DownloadHandlerBuffer();r.SetRequestHeader("X-Check-Token",settings.limited_control_token);r.timeout=1;
            yield return r.SendWebRequest();
            if(r.result!=UnityWebRequest.Result.Success){note="Control unavailable";if(route=="remote_target"||route=="start"){stopped=true;clutched=false;StartCoroutine(Post("freeze",null));}}
        }
    }
    IEnumerator Heartbeat(){while(true){if(ReadyTracking()&&!stopped)yield return Post("heartbeat",null);yield return new WaitForSecondsRealtime(.05f);}}
    IEnumerator Poll(){while(true){
        using(var r=UnityWebRequest.Get(settings.limited_control_url+"/state")){
            r.SetRequestHeader("X-Check-Token",settings.limited_control_token);r.timeout=1;yield return r.SendWebRequest();
            if(r.result==UnityWebRequest.Result.Success){
                State next=null;try{next=JsonUtility.FromJson<State>(r.downloadHandler.text);}catch{}
                if(next!=null){state=next;stateAt=Time.realtimeSinceStartupAsDouble;if(state.status=="holding"||state.status=="blocked")stopped=true;}
            }
        }
        yield return new WaitForSecondsRealtime(.025f);
    }}
    void StopTrial(string reason){if(stopped)return;wristTarget?.ResetSelection();stopped=true;clutched=false;note=reason;if(settings!=null)StartCoroutine(Post("freeze",null));}
    void OnApplicationFocus(bool value){focused=value;if(!value&&state!=null&&state.status=="running")StopTrial("Focus lost");}
    void OnApplicationPause(bool value){paused=value;if(value&&state!=null&&state.status=="running")StopTrial("Paused");}
    void OnDestroy(){if(settings!=null&&state!=null&&state.status=="running")StopTrial("Client closed");}
}
