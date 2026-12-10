using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.Networking;
using UnityEngine.XR;
using UnityEngine.UI;
// Explicit opt-in physical client. The camera display still uses measured IMU.
public sealed class BoundedDualTeleop:MonoBehaviour {
 [Serializable] public class Settings {public bool bounded_dual_teleop;public string dual_teleop_url,dual_teleop_token;}
 [Serializable] public class State {public string schema,status,reason,input_ticket,run_id;public double input_ticket_issued_s;public bool head_control,can_start,motors_enabled;public float speed_cap_rad_s;}
 [Serializable] public class HeadGoal {public float yaw_rad,pitch_rad;}
 [Serializable] public class Packet {public string ticket;public long sequence;public TrackedPose left,right;public HeadGoal head;}
 [Serializable] public class InputEvidence {public long sequence;public double ticket_issued_s;public TrackedPose controller_left,controller_right,head,requested_left,requested_right;public HeadGoal requested_head;}
 bool wifiLockHeld;
#if UNITY_ANDROID && !UNITY_EDITOR
 AndroidJavaObject wifiLock;
#endif
 void SetWifiLock(bool active){
#if UNITY_ANDROID && !UNITY_EDITOR
  try{
   if(active&&wifiLock==null){using(var unity=new AndroidJavaClass("com.unity3d.player.UnityPlayer"))using(var activity=unity.GetStatic<AndroidJavaObject>("currentActivity"))using(var context=activity.Call<AndroidJavaObject>("getApplicationContext"))using(var manager=context.Call<AndroidJavaObject>("getSystemService","wifi"))using(var cls=new AndroidJavaClass("android.net.wifi.WifiManager")){wifiLock=manager.Call<AndroidJavaObject>("createWifiLock",cls.GetStatic<int>("WIFI_MODE_FULL_HIGH_PERF"),"feather-attended-teleop");wifiLock.Call("setReferenceCounted",false);}}
   if(wifiLock!=null){bool held=wifiLock.Call<bool>("isHeld");if(active&&!held)wifiLock.Call("acquire");if(!active&&held)wifiLock.Call("release");wifiLockHeld=wifiLock.Call<bool>("isHeld");}
   Debug.Log($"BOUNDED_WIFI requested={active} held={wifiLockHeld}");
  }catch(Exception e){wifiLockHeld=false;Debug.Log("BOUNDED_WIFI error="+e.GetType().Name+" "+e.Message);}
#endif
 }
 Settings config;State state;QuestTeleop app;Text label;bool focused=true,paused,previousA=true,previousB=true,previousX=true;bool wantedStop,startPending;long sequence=100000;Quaternion headOrigin;bool headOriginSet;bool stateFresh;double stateAt;string transport="Connecting";double nextDiagnostic,startRequestedUntil,nextPreviewTrace;string lastUsedTicket;double lastPulseRtt,lastInputRtt;long pulseCompleted,pulseExpired,inputAccepted;
 [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]static void Install(){new GameObject("Bounded dual teleop").AddComponent<BoundedDualTeleop>();}
 static string ConfigPath(){
#if UNITY_ANDROID && !UNITY_EDITOR
 using(var unity=new AndroidJavaClass("com.unity3d.player.UnityPlayer"))using(var activity=unity.GetStatic<AndroidJavaObject>("currentActivity"))using(var files=activity.Call<AndroidJavaObject>("getFilesDir"))return Path.Combine(files.Call<string>("getAbsolutePath"),"connection.json");
#else
 return Path.Combine(Application.persistentDataPath,"connection.json");
#endif
 }
 IEnumerator Start(){
  try{config=JsonUtility.FromJson<Settings>(File.ReadAllText(ConfigPath()));}catch{Destroy(gameObject);yield break;}
  if(config?.bounded_dual_teleop!=true){Destroy(gameObject);yield break;}
  if(config.dual_teleop_url!="http://127.0.0.1:9002"||string.IsNullOrEmpty(config.dual_teleop_token)){Destroy(gameObject);yield break;}
  while(Camera.main==null||(app=FindFirstObjectByType<QuestTeleop>())==null)yield return null;app.HideDualPreviewHud();
  var panel=new GameObject("Dual physical controls",typeof(Canvas));panel.transform.SetParent(Camera.main.transform,false);panel.GetComponent<Canvas>().renderMode=RenderMode.WorldSpace;panel.transform.localPosition=new Vector3(0,.22f,.85f);panel.transform.localScale=Vector3.one*.0012f;panel.GetComponent<RectTransform>().sizeDelta=new Vector2(720,130);
  var go=new GameObject("Text",typeof(RectTransform),typeof(Text));go.transform.SetParent(panel.transform,false);label=go.GetComponent<Text>();label.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");label.fontSize=20;label.alignment=TextAnchor.MiddleCenter;label.raycastTarget=false;var rect=go.GetComponent<RectTransform>();rect.anchorMin=Vector2.zero;rect.anchorMax=Vector2.one;rect.offsetMin=rect.offsetMax=Vector2.zero;
  SetWifiLock(focused&&!paused);StartCoroutine(Pulse());StartCoroutine(PollState());StartCoroutine(Control());
 }
 UnityWebRequest Request(string path,string body=null){var r=body==null?UnityWebRequest.Get(config.dual_teleop_url+path):new UnityWebRequest(config.dual_teleop_url+path,"POST"){uploadHandler=new UploadHandlerRaw(System.Text.Encoding.UTF8.GetBytes(body)),downloadHandler=new DownloadHandlerBuffer()};r.SetRequestHeader("X-Dual-Token",config.dual_teleop_token);r.SetRequestHeader("Content-Type","application/json");r.timeout=1;return r;}
 sealed class PendingPulse {public UnityWebRequest request;public double sent;}
 IEnumerator Pulse(){var pending=new List<PendingPulse>();double nextSend=0;while(true){
  double now=Time.realtimeSinceStartupAsDouble;
  for(int i=pending.Count-1;i>=0;i--){var p=pending[i];if(!focused||paused||p.request.isDone||now-p.sent>=.15){
   if(p.request.isDone){lastPulseRtt=(now-p.sent)*1000;if(p.request.result==UnityWebRequest.Result.Success)pulseCompleted++;}
   else {p.request.Abort();pulseExpired++;}p.request.Dispose();pending.RemoveAt(i);
  }}
  // A slow response must not postpone the next independently scheduled pulse.
  if(focused&&!paused&&now>=nextSend&&pending.Count<2){var r=Request("/heartbeat","{}");r.SendWebRequest();pending.Add(new PendingPulse{request=r,sent=now});nextSend=now+.05;}
  yield return null;
 }}
 void ReadState(UnityWebRequest r,double began){
  transport=r.result.ToString();if(r.result!=UnityWebRequest.Result.Success||Time.realtimeSinceStartupAsDouble-began>=.15)return;
  State candidate=null;try{candidate=JsonUtility.FromJson<State>(r.downloadHandler.text);}catch{}
  if(candidate?.schema!="bounded-dual-owner-v1")return;
  if(state!=null&&candidate.run_id==state.run_id&&candidate.input_ticket_issued_s<=state.input_ticket_issued_s)return;
  state=candidate;stateAt=Time.realtimeSinceStartupAsDouble;stateFresh=true;
 }
 IEnumerator PollState(){while(true){if(focused&&!paused){double began=Time.realtimeSinceStartupAsDouble;using(var r=Request("/state")){yield return r.SendWebRequest();ReadState(r,began);}}yield return new WaitForSecondsRealtime(.02f);}}
 static Vector2 HeadAngles(Quaternion q){var right=q*Vector3.right;float yaw=Mathf.Atan2(-right.z,right.x)*Mathf.Rad2Deg;var forward=Quaternion.Inverse(Quaternion.AngleAxis(yaw,Vector3.up))*q*Vector3.forward;return new Vector2(yaw,Mathf.Atan2(-forward.y,forward.z)*Mathf.Rad2Deg);}
 public static HeadGoal RelativeHead(Quaternion origin,Quaternion current){var a=HeadAngles(origin);var b=HeadAngles(current);return new HeadGoal{yaw_rad=Mathf.Clamp(Mathf.DeltaAngle(a.x,b.x)*Mathf.Deg2Rad,-180*Mathf.Deg2Rad,180*Mathf.Deg2Rad),pitch_rad=Mathf.Clamp(Mathf.DeltaAngle(a.y,b.y)*Mathf.Deg2Rad,-180*Mathf.Deg2Rad,180*Mathf.Deg2Rad)};}
 IEnumerator Control(){while(true){
  if(wantedStop){wantedStop=false;using(var r=Request("/stop","{}")){yield return r.SendWebRequest();}startPending=false;}
  if(focused&&!paused){
   stateFresh=state!=null&&Time.realtimeSinceStartupAsDouble-stateAt<.1;
   if(state!=null&&state.schema=="bounded-dual-owner-v1"&&Mathf.Abs(state.speed_cap_rad_s-30*Mathf.Deg2Rad)<.00001f){
    if(startPending&&state.can_start&&headOriginSet){startPending=false;using(var r=Request("/start","{}")){yield return r.SendWebRequest();}}
    else if(state.status=="running"&&stateFresh&&state.input_ticket!=lastUsedTicket&&Time.realtimeSinceStartupAsDouble-stateAt<.1&&headOriginSet){
     app.ReadUrdfInputs(out var rawLeft,out var rawRight,out var head,out _,out _,out _);bool tracked=head?.tracked==true;Quaternion q=tracked?new Quaternion(head.rotation_xyzw[0],head.rotation_xyzw[1],head.rotation_xyzw[2],head.rotation_xyzw[3]):Quaternion.identity;
     if(tracked){lastUsedTicket=state.input_ticket;var packet=new Packet{ticket=state.input_ticket,sequence=++sequence,left=UrdfWristReference.LeftRequest,right=UrdfWristReference.RightRequest,head=state.head_control?RelativeHead(headOrigin,q):null};using(var r=Request("/input",("{\"ticket\":\""+packet.ticket+"\",\"sequence\":"+packet.sequence+",\"left\":"+(packet.left==null?"null":JsonUtility.ToJson(packet.left))+",\"right\":"+(packet.right==null?"null":JsonUtility.ToJson(packet.right))+",\"head\":"+(packet.head==null?"null":JsonUtility.ToJson(packet.head))+"}"))){app.RecordBoundedEvent("bounded_input_send",packet.sequence,JsonUtility.ToJson(new InputEvidence{sequence=packet.sequence,ticket_issued_s=state.input_ticket_issued_s,controller_left=rawLeft,controller_right=rawRight,head=head,requested_left=packet.left,requested_right=packet.right,requested_head=packet.head}));double inputBegan=Time.realtimeSinceStartupAsDouble;yield return r.SendWebRequest();lastInputRtt=(Time.realtimeSinceStartupAsDouble-inputBegan)*1000;app.RecordBoundedEvent("bounded_input_reply",packet.sequence,$"result={r.result} rtt_ms={lastInputRtt:F1} response_code={r.responseCode}");if(r.result!=UnityWebRequest.Result.Success){wantedStop=true;transport="Input rejected; stopped";}else{inputAccepted++;ReadState(r,inputBegan);}}}
     else wantedStop=true;
    }
   }
  }
  yield return new WaitForSecondsRealtime(.02f);
 }}
 void Update(){if(label==null)return;app.ReadUrdfInputs(out var rawLeft,out var rawRight,out var head,out bool x,out bool b,out bool a);
  if(Time.realtimeSinceStartupAsDouble>=nextPreviewTrace){nextPreviewTrace=Time.realtimeSinceStartupAsDouble+.1;app.RecordBoundedEvent("bounded_preview",sequence,JsonUtility.ToJson(new InputEvidence{sequence=sequence,ticket_issued_s=state?.input_ticket_issued_s??0,controller_left=rawLeft,controller_right=rawRight,head=head,requested_left=UrdfWristReference.LeftRequest,requested_right=UrdfWristReference.RightRequest}));}
  if(a&&focused&&!paused&&state?.can_start==true)startRequestedUntil=Time.realtimeSinceStartupAsDouble+.2;
  if(startRequestedUntil>Time.realtimeSinceStartupAsDouble&&focused&&!paused&&state?.can_start==true&&UrdfWristReference.ControlFresh){startRequestedUntil=0;headOriginSet=head?.tracked==true;if(headOriginSet){headOrigin=new Quaternion(head.rotation_xyzw[0],head.rotation_xyzw[1],head.rotation_xyzw[2],head.rotation_xyzw[3]);startPending=true;}}
  if(b)wantedStop=true;
  // X is visual recenter only. It must not silently rebase active head goals.

  if(Time.realtimeSinceStartupAsDouble>=nextDiagnostic){nextDiagnostic=Time.realtimeSinceStartupAsDouble+2;Debug.Log($"BOUNDED_DUAL state={state?.status} can_start={state?.can_start} enabled={state?.motors_enabled} head_control={state?.head_control} source_fresh={stateFresh} wrist_fresh={UrdfWristReference.ControlFresh} left_selected={UrdfWristReference.LeftRequest!=null} right_selected={UrdfWristReference.RightRequest!=null} transport={transport} pulse_ok={pulseCompleted} pulse_expired={pulseExpired} pulse_rtt_ms={lastPulseRtt:F1} input_ok={inputAccepted} input_rtt_ms={lastInputRtt:F1} head_origin={headOriginSet} focused={focused} paused={paused} wifi_lock={wifiLockHeld}");}
  label.color=state?.status=="holding"?Color.red:Color.white;label.text="PHYSICAL TELEOP · 30°/s CEILING · CALIBRATED RANGE\n"+(state?.reason??transport)+"\nA: Enable from measured pose · Grips: wrist rings · B: STOP · X: image recenter";
 }
 void OnApplicationFocus(bool value){focused=value;if(!value)wantedStop=true;if(config?.bounded_dual_teleop==true)SetWifiLock(focused&&!paused);}
 void OnApplicationPause(bool value){paused=value;if(value)wantedStop=true;if(config?.bounded_dual_teleop==true)SetWifiLock(focused&&!paused);}
 void OnDestroy(){SetWifiLock(false);
#if UNITY_ANDROID && !UNITY_EDITOR
  wifiLock?.Dispose();wifiLock=null;
#endif
 }
}
