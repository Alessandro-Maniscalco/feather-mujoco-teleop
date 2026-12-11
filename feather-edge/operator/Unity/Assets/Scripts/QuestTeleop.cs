using System;
using System.Collections;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using LiveKit;
using Google.Protobuf;
using FeatherTeleop.Protobuf;
using System.IO;
using System.IO.Compression;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.UI;
using UnityEngine.Networking;
using UnityEngine.EventSystems;
using UnityEngine.XR;
using UnityEngine.XR.Interaction.Toolkit;
using UnityEngine.XR.Interaction.Toolkit.Interactors;
using UnityEngine.XR.Interaction.Toolkit.Interactors.Visuals;
using UnityEngine.XR.Interaction.Toolkit.Inputs.Readers;
using UnityEngine.XR.Interaction.Toolkit.UI;
using Debug = UnityEngine.Debug;

[Serializable] public class TrackedPose {
    public float[] position;
    public float[] rotation_xyzw;
    public bool tracked;
    public bool clutch;
    public string device;
}
[Serializable] public class PosePacket {
    public string session, lease, action, source = "quest-controller";
    public string convention = "unity-left-handed-xyz-metres-xyzw-v1";
    public long sequence;
    public double sample_time_s;
    public TrackedPose left, right, head,left_target,right_target;
    public bool wrist_targets_robot_frame;
    public float motion_scale = 1;
    public float camera_yaw_axis,camera_pitch_axis,base_forward_axis,base_turn_axis,torso_lift_axis,left_closure,right_closure;
    public bool hand_control_enabled;
    public bool camera_teleop=true,wrist_targets_base_frame;
    public ulong action_id,control_generation,calibration_revision,left_grab_id,right_grab_id;
}
[Serializable] public class WristStatus {
    public bool tracked, clutch;
    public ulong grab_id;
    public float recovery_scale=1;
    public float[] position,rotation_xyzw,target,target_rotation_xyzw;
    public float position_error_m, orientation_error_deg;
    public double observed_s,age_upper_s;
}
[Serializable] public class HandsStatus { public WristStatus left, right; }
[Serializable] public class FiniteMotionStatus { public bool accepted,compute_limited;public string reason,bounds_backend;public float compute_ms; }
[Serializable] public class IKStatus { public string backend; public bool converged, collision_blocked, head_blocked; public float solve_ms;public FiniteMotionStatus finite_motion; }
[Serializable] public class GripperStatus { public string model;public bool simulated;public float requested_closure,actual_closure; }
[Serializable] public class GrippersStatus { public GripperStatus left,right; }
[Serializable] public class TorsoStatus { public bool supported;public float actual_m,target_m,axis; }
[Serializable] public class ServerStatus {
    public string source_kind,camera_model,timestamp_semantics;
    public bool control_eligible,physical_extrinsics_qualified,measured_robot_feedback_qualified;
    public string runtime_epoch,model_sha256;
    public PhysicalCapabilities capabilities;
    public PhysicalCameraRegistration camera_registration;
    public PhysicalRegistrationBinding registration_binding;
    public string lease, reason, view,camera_control;
    public bool enabled, calibrated, collision_blocked,grip_mode,stop_latched;
    public long sequence;
    public float processing_ms;
    public double server_time_s;
    public double observation_time_s;
    public ulong action_ack_id,control_generation;
    public string client_epoch;
    public int protocol_version;
    public string motion_mode;
    public HandsStatus hands;
    public TorsoStatus torso;
    public bool has_grippers;public GrippersStatus grippers;
    public MeasuredScene scene;
    public SceneAlignment alignment;
    public float motion_scale;
    public IKStatus ik;
}
[Serializable] public class LeaseNotice { public string session_id,lease; public long sequence; public double server_time_s; }

[DefaultExecutionOrder(-200)]
public class QuestTeleop : MonoBehaviour {
    public string endpoint = "ws://127.0.0.1:8791/ws";
    public bool connectAutomatically = true;
    PosePacket outgoing;
    readonly ClockBounds clockBounds=new ClockBounds();
    string clientEpoch,pendingAction;
    ulong pendingActionId,nextActionId,controlGeneration;
    double nextActionSend,nextClockSend;
    bool sentLeftClutch,sentRightClutch,registeredVideo;
    float feedbackSpeed=1;
    TeleopTrace trace;
    double nextDiagnostic,lastTargetSample,diagnosticCameraAge,diagnosticStateAge;
    long diagnosticId;
    int diagnosticFailure,previousGripTrace=-1;
    DiagnosticPose lastLeftTarget,lastRightTarget;
    WristStatus measuredLeft,measuredRight;
    long embeddedFrames;
    sealed class StateReceipt {
        public readonly ServerStatus Value; public readonly double ReceivedAt;
        public StateReceipt(ServerStatus value,double at){Value=value;ReceivedAt=at;}
    }
    StateReceipt pendingState;
    readonly FeedbackClock feedbackClock=new FeedbackClock();
    readonly ConcurrentDictionary<long,double> sentSamples = new ConcurrentDictionary<long,double>();
    readonly ConcurrentDictionary<long,CameraFrame> cameraFrames = new ConcurrentDictionary<long,CameraFrame>();
    sealed class BufferIdentity : IEqualityComparer<LiveKit.Proto.VideoBufferInfo> {
        public bool Equals(LiveKit.Proto.VideoBufferInfo a,LiveKit.Proto.VideoBufferInfo b)=>ReferenceEquals(a,b);
        public int GetHashCode(LiveKit.Proto.VideoBufferInfo value)=>System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(value);
    }
    readonly ConcurrentDictionary<LiveKit.Proto.VideoBufferInfo,long> decodedFrames=new ConcurrentDictionary<LiveKit.Proto.VideoBufferInfo,long>(new BufferIdentity());
    readonly ConcurrentQueue<LiveKit.Proto.VideoBufferInfo> decodedOrder=new ConcurrentQueue<LiveKit.Proto.VideoBufferInfo>();
    static readonly System.Reflection.FieldInfo frameInfo=typeof(LiveKit.VideoFrame).GetField("_info",System.Reflection.BindingFlags.Instance|System.Reflection.BindingFlags.NonPublic);
    long receivedFrameId,displayFrameId,lastCameraPacketId;
    double lastCameraCaptureTime;
    volatile bool videoPairReset;
    WristGrabTarget leftTarget,rightTarget;
    NativeRobotScene nativeScene;
    CameraFrame displayCameraFrame;
    double lastCameraMatch;
    Transform cameraImage;
    ImmersiveCameraView immersiveView;
    Vector2 cameraStick,baseStick;
    readonly RightStickRouter rightStickRouter=new RightStickRouter();
    float torsoLift;
    public const float DefaultGain=2f,MinimumGain=.5f,MaximumGain=3f;
    float selectedGain=DefaultGain,gainDraft=DefaultGain,gainOriginY,gainOriginValue;
    bool gainAdjusting;
    Text gainText;
    Button gainControl;
    TrackedPose sampleLeft,sampleRight,sampleHead;
    bool sampleAllowed;
    float videoFov=95;
    readonly Queue<string> actions = new Queue<string>();
    readonly List<InputAction> allActions = new List<InputAction>();
    InputActionAsset inputAsset;
    InputActionMap inputMap;
    InputAction lp, lr, lt, ls, lg, rp, rr, rt, rs, rg, hp, hr, ht, hs;
    InputAction calibrate, stop, surfaceToggle, switchView,gainToggle;
    InputAction aimPosition, aimRotation, leftAimPosition, leftAimRotation, leftSelect;
    InputAction rightStick,leftStick,leftTrigger,rightTrigger;
    CancellationTokenSource lifetime;
    Room room;
    VideoStream videoStream;
    long mediaStatsGeneration;
    string robotIdentity;
    volatile bool connected;
    volatile string connectionMessage = "Connecting to LiveKit...";
    volatile string lease = "";
    double leaseIssuedAt=double.NegativeInfinity;
    double stateIssuedAt=double.NegativeInfinity;
    readonly Stopwatch timer = Stopwatch.StartNew();
    long sequence;
    string session;
    double nextSample, lastAck, roundTripMs;
    double joinedAt,lastClockReply;
    Camera cameraView;
    Transform panel, leftMarker, rightMarker;
    Text statusText, connectionText, leftText, rightText, detailText, videoText,titleText;
    readonly List<GameObject> motionButtons=new List<GameObject>();
    Image panelBackground,hudBackdrop;
    readonly List<RectTransform> menuRects=new List<RectTransform>();
    Transform rightAim, leftAim;
    RawImage robotView;
    GameObject ground;
    UnityWebRequest videoRequest;
    Texture videoTexture;
    RenderTexture pairedTexture;
    long pairedFrameId;
    double lastVideo;
    string videoMessage="SIMULATION VIDEO WAITING";
    ServerStatus status;
    bool previewMode;
    bool urdfReferenceMode;
    bool limitedJointTrial;
    bool physicalMode,physicalCameraRegistered;
    string physicalRuntimeEpoch;
    string physicalModelHash,physicalMountHash;
    string physicalRegistrationEpoch;
    readonly PhysicalRegistrationCache physicalRegistrations=new PhysicalRegistrationCache();
    public static bool ValidPreviewState(StateMessage state,ServerStatus value) =>
        state!=null&&!state.SimulationOnly&&!state.ControlActive&&!state.ActuatorEnabled&&
        value?.source_kind=="physical_preview"&&!value.control_eligible&&!value.enabled;
    bool focused = true, paused, panelPlaced;
    bool robotMode,videoStopRequested,localStopLatched;
    double nextGripAction;
    float lastLog;
    bool originChanged;
    long calibrationSequence;
    int previousTracking=-1;
    int previousReadiness=-1;
    readonly List<XRInputSubsystem> trackingSubsystems=new List<XRInputSubsystem>();

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Bootstrap() { if (FindFirstObjectByType<QuestTeleop>() == null) new GameObject("QuestTeleoperation").AddComponent<QuestTeleop>(); }

    InputAction Bind(string name, string path, string type = "Value") {
        var a = inputMap.AddAction(name, type == "Button" ? InputActionType.Button : InputActionType.Value, path);
        allActions.Add(a); return a;
    }
    void Start() {
        Screen.sleepTimeout=SleepTimeout.NeverSleep;
        inputAsset=ScriptableObject.CreateInstance<InputActionAsset>();
        inputMap=new InputActionMap("Feather Teleoperation");inputAsset.AddActionMap(inputMap);
        session = Guid.NewGuid().ToString("N");
        lp=Bind("LeftPosition","<XRController>{LeftHand}/devicePosition");
        lr=Bind("LeftRotation","<XRController>{LeftHand}/deviceRotation");
        lt=Bind("LeftTracked","<XRController>{LeftHand}/isTracked");
        ls=Bind("LeftTrackingState","<XRController>{LeftHand}/trackingState");
        lg=Bind("LeftGrip","<XRController>{LeftHand}/gripPressed","Button");
        rp=Bind("RightPosition","<XRController>{RightHand}/devicePosition");
        rr=Bind("RightRotation","<XRController>{RightHand}/deviceRotation");
        rt=Bind("RightTracked","<XRController>{RightHand}/isTracked");
        rs=Bind("RightTrackingState","<XRController>{RightHand}/trackingState");
        rg=Bind("RightGrip","<XRController>{RightHand}/gripPressed","Button");
        hp=Bind("HeadPosition","<XRHMD>/centerEyePosition");
        hr=Bind("HeadRotation","<XRHMD>/centerEyeRotation");
        ht=Bind("HeadTracked","<XRHMD>/isTracked");
        hs=Bind("HeadTrackingState","<XRHMD>/trackingState");
        calibrate=Bind("CalibrateX","<XRController>{LeftHand}/primaryButton","Button");
        stop=Bind("StopB","<XRController>{RightHand}/secondaryButton","Button");
        surfaceToggle=Bind("ToggleSurfaceRightStick","<XRController>{RightHand}/thumbstickClicked","Button");
        switchView=Bind("SwitchViewA","<XRController>{RightHand}/primaryButton","Button");
        aimPosition=Bind("RightAimPosition","<XRController>{RightHand}/pointerPosition");
        aimRotation=Bind("RightAimRotation","<XRController>{RightHand}/pointerRotation");
        leftAimPosition=Bind("LeftAimPosition","<XRController>{LeftHand}/pointerPosition");
        leftAimRotation=Bind("LeftAimRotation","<XRController>{LeftHand}/pointerRotation");
        leftSelect=Bind("SelectMenuY","<XRController>{LeftHand}/secondaryButton","Button");
        gainToggle=Bind("AdjustGainLeftStick","<XRController>{LeftHand}/thumbstickClicked","Button");
        rightStick=Bind("CameraStick","<XRController>{RightHand}/thumbstick");
        leftStick=Bind("DriveStick","<XRController>{LeftHand}/thumbstick");
        leftTrigger=Bind("LeftHandClosure","<XRController>{LeftHand}/trigger");
        rightTrigger=Bind("RightHandClosure","<XRController>{RightHand}/trigger");
        inputAsset.Enable();
        BuildScene();
        if(Application.isPlaying){trace=new TeleopTrace(Path.Combine(Application.persistentDataPath,"timing"));Application.onBeforeRender+=BeforeRender;}
        lifetime = new CancellationTokenSource();
        if(connectAutomatically){StartCoroutine(NetworkLoop());StartCoroutine(DiagnosticLoop());}
    }
    TrackedPose ReadPose(InputAction p, InputAction r, InputAction tracked, InputAction tracking, InputAction grip=null) {
        var v=p.ReadValue<Vector3>(); var q=r.ReadValue<Quaternion>();
        bool valid=focused && !paused && tracked.ReadValue<float>()>.5f && (tracking.ReadValue<int>() & 3)==3;
        if(Quaternion.Dot(q,q)<.1f){q=Quaternion.identity;valid=false;}
        return new TrackedPose {position=new[]{v.x,v.y,v.z},rotation_xyzw=new[]{q.x,q.y,q.z,q.w},tracked=valid,
            clutch=valid && grip!=null && grip.IsPressed(),device=p.activeControl?.device.displayName??"Unavailable"};
    }
    void Update() {
        RefreshVideoTargets();
        var received=Interlocked.Exchange(ref pendingState,null);
        if(received!=null){
            if(physicalMode&&(physicalRuntimeEpoch!=received.Value.runtime_epoch||physicalModelHash!=received.Value.model_sha256||
                physicalMountHash!=received.Value.registration_binding?.mount_sha256||
                physicalRegistrationEpoch!=received.Value.registration_binding?.registration_epoch)){
                physicalRuntimeEpoch=received.Value.runtime_epoch;physicalModelHash=received.Value.model_sha256;
                physicalMountHash=received.Value.registration_binding?.mount_sha256;
                physicalRegistrationEpoch=received.Value.registration_binding?.registration_epoch;physicalRegistrations.Clear();
                leftTarget.ResetSelection();rightTarget.ResetSelection();
                CancelGainCalibration();nativeScene.ResetAlignment();originChanged=true;calibrationSequence=0;
                actions.Clear();pendingAction=null;Interlocked.Exchange(ref outgoing,null);
                trace?.Record("physical_runtime",0,timer.Elapsed.TotalSeconds,detail:physicalRuntimeEpoch);
            }
            status=received.Value;lastAck=received.ReceivedAt;
            if(calibrationSequence>0&&status.calibrated&&status.alignment?.calibration_sequence>=calibrationSequence)originChanged=false;}
        physicalCameraRegistered=false;
        if(physicalMode&&cameraFrames.TryGetValue(displayFrameId,out var decoded)){
            var proof=clockBounds.Get(timer.Elapsed.TotalSeconds);
            var registration=proof==null?null:physicalRegistrations.Get(displayFrameId,timer.Elapsed.TotalSeconds+proof.Upper);
            physicalCameraRegistered=PhysicalSourceGate.TryRegister(status,decoded,registration,out var registered);
            displayCameraFrame=physicalCameraRegistered?registered:decoded;
        }
        bool motionSource=!previewMode&&(!physicalMode||PhysicalSourceGate.Qualified(status)&&physicalCameraRegistered);
        bool requestedRobot=true;
        if(requestedRobot!=robotMode){
            robotMode=requestedRobot;panelPlaced=false;
            ground.SetActive(false);
            SizeVideo();
            robotView.rectTransform.anchoredPosition=robotMode?Vector2.zero:new Vector2(0,95);
        }
        if(motionSource&&calibrate.WasPressedThisFrame()) QueueAction("calibrate");
        if(!previewMode&&stop.WasPressedThisFrame()) QueueAction("stop");
        if(motionSource&&(!physicalMode||status.capabilities.head_control)&&switchView.WasPressedThisFrame()) QueueAction("toggle_camera_control");
        var head=ReadPose(hp,hr,ht,hs);
        var left=ReadPose(lp,lr,lt,ls,lg); var right=ReadPose(rp,rr,rt,rs,rg);
        if(gainAdjusting&&(!left.tracked||!right.tracked||!head.tracked||lg.IsPressed()||rg.IsPressed()||leftTrigger.ReadValue<float>()>.15f||rightTrigger.ReadValue<float>()>.15f))CancelGainCalibration();
        if(motionSource&&gainToggle.WasPressedThisFrame())ToggleGainCalibration();
        if(gainAdjusting){float previous=gainDraft;gainDraft=GainFromHeight(gainOriginValue,left.position[1]-gainOriginY);
            if(gainDraft!=previous)trace?.Record("gain_preview",0,timer.Elapsed.TotalSeconds,gainDraft);}

        int trackingBits=(left.tracked?1:0)|(right.tracked?2:0)|(head.tracked?4:0);
        if(trackingBits!=previousTracking){
            previousTracking=trackingBits;
            string trackingDetail=$"left={left.tracked} right={right.tracked} head={head.tracked} focused={focused} paused={paused} left_raw={lt.ReadValue<float>()} right_raw={rt.ReadValue<float>()} head_raw={ht.ReadValue<float>()} left_state={ls.ReadValue<int>()} right_state={rs.ReadValue<int>()} head_state={hs.ReadValue<int>()} left_runtime={RuntimeTracking(XRNode.LeftHand)} right_runtime={RuntimeTracking(XRNode.RightHand)} left_device={left.device} right_device={right.device}";
            Debug.Log("QUEST_TRACKING "+trackingDetail);
            trace?.Record("tracking",trackingBits,timer.Elapsed.TotalSeconds,detail:trackingDetail);
        }
        var hpos=hp.ReadValue<Vector3>(); var hrot=hr.ReadValue<Quaternion>();
        if(head.tracked){cameraView.transform.SetPositionAndRotation(hpos,hrot);PlacePanel();panelPlaced=true;}
        rightStickRouter.Route(rightStick.ReadValue<Vector2>(),surfaceToggle.IsPressed(),right.tracked&&focused&&!paused&&!gainAdjusting,timer.Elapsed.TotalSeconds,out cameraStick,out torsoLift,out bool changeSurface);
        if(changeSurface)ToggleCameraSurface();
        baseStick=Vector2.ClampMagnitude(leftStick.ReadValue<Vector2>(),1);
        if(gainAdjusting){cameraStick=Vector2.zero;baseStick=Vector2.zero;}
        SetMarker(leftMarker,left);SetMarker(rightMarker,right);
        leftMarker.GetComponent<Renderer>().enabled=true;rightMarker.GetComponent<Renderer>().enabled=true;
        // Grip poses drive robot wrists. Aim poses drive two color-coded UI rays.
        var aim=ReadPose(aimPosition,aimRotation,rt,rs);
        var leftPointer=ReadPose(leftAimPosition,leftAimRotation,lt,ls);
        SetMarker(rightAim,aim);SetMarker(leftAim,leftPointer);
        double now=timer.Elapsed.TotalSeconds;
        bool videoFresh=videoTexture!=null&&now-lastVideo<.5;
        bool sceneReady=ApplyDisplayCamera(head);
        if(sceneReady){nativeScene.PlaceImage(cameraImage);videoFov=nativeScene.DisplayFovy;SizeVideo();}
        bool cameraFresh=displayCameraFrame!=null&&now-lastCameraMatch<.5&&feedbackClock.AgeLowerBound(displayCameraFrame.capture_time_s,now)<.5;
        bool modern=status?.protocol_version==2;
        double cameraAge=modern?clockBounds.AgeUpper(displayCameraFrame?.capture_time_s??0,now):feedbackClock.AgeLowerBound(displayCameraFrame?.capture_time_s??double.NaN,now);
        if(modern)cameraFresh=cameraFresh&&registeredVideo&&cameraAge<.5;
        double observed=status?.observation_time_s>0?status.observation_time_s:status?.server_time_s??double.NaN;
        double stateAge=Math.Max(now-lastAck,modern?clockBounds.AgeUpper(observed,now):feedbackClock.AgeLowerBound(observed,now));
        bool stateFresh=connected&&stateAge<(physicalMode?.25:modern?.5:.25);
        if(physicalMode&&PhysicalSourceGate.HasMeasuredWrists(status))stateFresh=stateFresh&&
            clockBounds.AgeUpper(status.hands.left.observed_s,now)<.25&&clockBounds.AgeUpper(status.hands.right.observed_s,now)<.25;
        feedbackSpeed=modern?Mathf.Clamp01((float)((.5-Math.Max(cameraAge,stateAge))/.25)):1;
        bool feedbackUsable=sceneReady&&stateFresh&&videoFresh&&cameraFresh&&head.tracked&&left.tracked&&right.tracked&&(!physicalMode||motionSource);
        if(gainAdjusting&&!feedbackUsable)CancelGainCalibration();
        if(feedbackUsable)videoStopRequested=false;
        else if(status?.enabled==true&&!videoStopRequested){
            Debug.Log($"QUEST_FEEDBACK_HOLD state_age_ms={stateAge*1000:F1} pair_age_ms={(now-lastCameraMatch)*1000:F1} capture_age_lower_bound_ms={feedbackClock.AgeLowerBound(displayCameraFrame?.capture_time_s??double.NaN,now)*1000:F1} video_age_ms={(now-lastVideo)*1000:F1} ready={sceneReady} head={head.tracked} left={left.tracked} right={right.tracked}");
            QueueAction("hold");videoStopRequested=true;
        }
        // A rejected/expired grab is cancelled locally, not retained as a
        // transient feedback gap. The operator must release before reacquiring.
        if(modern&&GrabRejected(status?.reason)){leftTarget.ResetSelection();rightTarget.ResetSelection();}
        bool latched=localStopLatched||status?.stop_latched==true;
        bool neutral=cameraStick.sqrMagnitude<.0225f&&baseStick.sqrMagnitude<.0225f&&Mathf.Abs(torsoLift)<.15f;
        if(motionSource&&!gainAdjusting&&feedbackUsable&&!latched&&neutral&&now>=nextGripAction&&actions.Count==0&&pendingAction==null) {
            if(status?.calibrated!=true||originChanged) {QueueAction("calibrate_grip");nextGripAction=now+.5;}
            else if(status?.enabled!=true||status?.grip_mode!=true) {QueueAction("grip_prepare");nextGripAction=now+.5;}
        }
        bool allowed=motionSource&&!gainAdjusting&&feedbackUsable&&!latched&&!originChanged&&nativeScene.Aligned&&status?.enabled==true&&status?.grip_mode==true&&(!modern||status.motion_mode=="live");
        bool recoverable=!latched&&focused&&!paused&&head.tracked&&left.tracked&&right.tracked&&(!physicalMode||motionSource);
        double feedbackAge=0;
        if(!stateFresh)feedbackAge=RecoveryAge(now-lastAck,feedbackClock.AgeLowerBound(status?.server_time_s??double.NaN,now));
        if(!cameraFresh)feedbackAge=Math.Max(feedbackAge,RecoveryAge(now-lastCameraMatch,feedbackClock.AgeLowerBound(displayCameraFrame?.capture_time_s??double.NaN,now)));
        if(!videoFresh)feedbackAge=Math.Max(feedbackAge,now-lastVideo);
        var capturedLeft=FrameWrist(displayCameraFrame?.left);var capturedRight=FrameWrist(displayCameraFrame?.right);
        measuredLeft=physicalMode?status?.hands?.left:NativeRobotScene.BaseWrist(status?.hands?.left,status?.scene);
        measuredRight=physicalMode?status?.hands?.right:NativeRobotScene.BaseWrist(status?.hands?.right,status?.scene);
        left.clutch=leftTarget.Step(nativeScene,capturedLeft,leftMarker,left.tracked,lg.IsPressed(),allowed,measuredLeft,recoverable,now,feedbackAge);
        right.clutch=rightTarget.Step(nativeScene,capturedRight,rightMarker,right.tracked,rg.IsPressed(),allowed,measuredRight,recoverable,now,feedbackAge);
        if(previewMode||physicalMode&&!motionSource){leftTarget.ResetSelection();rightTarget.ResetSelection();leftTarget.gameObject.SetActive(false);rightTarget.gameObject.SetActive(false);}
        else{leftTarget.gameObject.SetActive(true);rightTarget.gameObject.SetActive(true);}
        int readiness=(head.tracked?1:0)|(left.tracked?2:0)|(right.tracked?4:0)|(videoFresh?8:0)|
            (cameraFresh?16:0)|(stateFresh?32:0)|(sceneReady?64:0)|(nativeScene.Aligned?128:0)|
            (status?.enabled==true?256:0)|(status?.motion_mode=="live"?512:0)|(latched?1024:0)|
            (originChanged?2048:0)|(lg.IsPressed()?4096:0)|(rg.IsPressed()?8192:0)|
            (leftTarget.Held?16384:0)|(rightTarget.Held?32768:0)|(allowed?65536:0);
        if(readiness!=previousReadiness){previousReadiness=readiness;trace?.Record("readiness",readiness,now,cameraAge,stateAge);}
        diagnosticCameraAge=cameraAge;diagnosticStateAge=stateAge;
        diagnosticFailure=(!connected?1:0)|(!stateFresh?2:0)|(!cameraFresh?4:0)|(!videoFresh?8:0)|(!sceneReady?16:0)|
            (!head.tracked?32:0)|(!left.tracked?64:0)|(!right.tracked?128:0)|(!nativeScene.Aligned?256:0)|(latched?512:0)|
            (originChanged?1024:0)|(!neutral?2048:0)|(status?.enabled!=true?4096:0)|(status?.grip_mode!=true?8192:0)|(modern&&status.motion_mode!="live"?16384:0);
        int gripTrace=DiagnosticSnapshot.GripFlags(leftTarget,lg.IsPressed())|(DiagnosticSnapshot.GripFlags(rightTarget,rg.IsPressed())<<8);
        if(gripTrace!=previousGripTrace){previousGripTrace=gripTrace;trace?.Record("grip",gripTrace,now,leftTarget.RecoveryRemaining(now),rightTarget.RecoveryRemaining(now));}
        sampleLeft=left;sampleRight=right;sampleHead=head;sampleAllowed=allowed;
        bool ackFresh=connected && stateAge<(physicalMode?.25:.5);
        if(gainControl!=null)gainControl.interactable=ackFresh&&!leftTarget.Held&&!rightTarget.Held;
        if(gainText!=null)gainText.text=gainAdjusting?$"GAIN {gainDraft:F2}\nL3 APPLY":$"GAIN {selectedGain:F2}\nL3 ADJUST";
        connectionText.text=ackFresh?"<color=#79DCC4>CONNECTED</color>  ·  LIVEKIT SIMULATION":connected?"<color=#FBC486>STATE DELAYED</color>  ·  HOLDING":"<color=#FBC486>RECONNECTING</color>  ·  HOLDING";
        string acquisition=allowed?nativeScene.AcquisitionHint(capturedLeft?.position,capturedRight?.position,leftTarget.Held,rightTarget.Held,status?.camera_control=="head"):null;
        statusText.text=gainAdjusting?$"GAIN {gainDraft:F2} · Raise/lower LEFT controller. Rings preview wrist alignment.\nL3 applies · Robot held · Gripping cancels.":latched?"STOPPED · Press X Recenter to resume.":ackFresh&&(!head.tracked||!left.tracked||!right.tracked)?"Wake both controllers. Waiting for tracked poses.":!feedbackUsable?"HOLD · Under 2 s keeps grip; longer gaps return rings to the hands.":!neutral&&status?.enabled!=true?"Release sticks to resume.":(leftTarget.NeedsRegrab||rightTarget.NeedsRegrab)?"GRIP RESET · Release grip, then grip the ring at the robot hand.":!allowed?"Aligning automatically. Keep controllers tracked.":acquisition??"READY · Grip a wrist ring and hold its side grip. Release holds.";
        leftText.text=HandLabel("LEFT",left,status?.hands?.left,leftTarget,"#84CFFE");
        rightText.text=HandLabel("RIGHT",right,status?.hands?.right,rightTarget,"#FBC486");
        string ikState=status?.ik==null?"IK waiting":!status.enabled?"IK idle":status.ik.collision_blocked?"COLLISION HOLD":status.ik.converged?"IK solved":"IK unresolved";
        if(status?.enabled==true&&status.ik?.finite_motion?.accepted==false&&status.ik.finite_motion.compute_limited)ikState="PLANNER BUDGET HOLD";
        string headState=status?.ik?.head_blocked==true?"HEAD COLLISION HOLD":status?.camera_control=="head"?"HEAD CAMERA · MOTOR RESPONSE":"RIGHT STICK CAMERA · MOTOR RESPONSE";
        detailText.text=$"GREEN ring: grip here · Video ball: delayed goal · L3: gain · Y: menu · B: Stop\nTriggers: hand closure · R3 + stick: lift · R3 tap: view · A: camera · {ikState} · {(trace!=null&&!trace.Faulted?"LOG ON":"LOG UNAVAILABLE")}";
        videoText.text=videoFresh?$"{(immersiveView.Curved?"CURVED 1.5 m":"LARGE FLAT")} · MONO · {(registeredVideo?headState:"REGISTRATION WAITING")} · GAIN {(gainAdjusting?gainDraft:selectedGain):F2}":"CAMERA PAUSED · HOLDING";
        robotView.color=videoFresh?Color.white:new Color(.35f,.35f,.35f);
        immersiveView.SetTint(robotView.color);
        titleText.text=previewMode?(immersiveView.Stereo?"FEATHER   /   STEREO 28":"FEATHER   /   PREVIEW 27"):"FEATHER   /   GRIPPER 25";
        foreach(var button in motionButtons)button.SetActive(!previewMode&&(!physicalMode||
            button.name=="STOP (B)"||motionSource&&(button.name!="CAMERA (A)"||status?.capabilities?.head_control==true)));
        if(gainControl!=null)gainControl.gameObject.SetActive(motionSource);
        if(previewMode){
            connectionText.text=ackFresh?"<color=#79DCC4>ROBOT CAMERA CONNECTED</color>":"<color=#FBC486>PREVIEW RECONNECTING</color>";
            statusText.text=urdfReferenceMode?"WRIST GOAL PREVIEW · Motion controlled separately.":limitedJointTrial?"FULL WRIST TELEOP OFF · Limited pitch/roll controls below.":"ROBOT CONTROLS OFF · Camera preview only.";
            leftText.text="LEFT · controller tracking only";rightText.text="RIGHT · controller tracking only";
            detailText.text=immersiveView.Stereo?"Real ZED 2i LEFT/RIGHT · Each eye receives its camera · R3 tap: flat/curved":"Real ZED 2i LEFT image · R3 tap: flat/curved · Physical wrist registration unavailable";
            videoText.text=$"{(immersiveView.Curved?"CURVED 1.5 m":"LARGE FLAT")} · ZED 2i {(immersiveView.Stereo?"STEREO":"MONO")} · {(videoFresh?"LIVE CAMERA":"CAMERA PAUSED")}";
            if(gainControl!=null)gainControl.interactable=false;
        }
        if(physicalMode){
            titleText.text="FEATHER   /   ROBOT";
            connectionText.text=ackFresh?"<color=#79DCC4>PHYSICAL ROBOT STATE</color>":"<color=#FBC486>ROBOT FEEDBACK DELAYED</color>";
            if(!motionSource){
                statusText.text="ROBOT CONTROL LOCKED · Qualified owner, feedback and camera registration required.";
                leftText.text=PhysicalSourceGate.HasMeasuredWrists(status)?$"LEFT · measured feedback {status.hands.left.age_upper_s*1000:F0} ms":"LEFT · measured feedback unavailable";
                rightText.text=PhysicalSourceGate.HasMeasuredWrists(status)?$"RIGHT · measured feedback {status.hands.right.age_upper_s*1000:F0} ms":"RIGHT · measured feedback unavailable";
            }
            detailText.text="Side grips: qualified wrists · X: recenter · B: bounded stop · R3 tap: flat/curved";
            videoText.text=$"{(immersiveView.Curved?"CURVED 1.5 m":"LARGE FLAT")} · ACTUAL CAMERA {(immersiveView.Stereo?"STEREO":"MONO")} · {(physicalCameraRegistered?"PHYSICAL REGISTRATION":"CAMERA REGISTRATION UNAVAILABLE")}";
        }
        if(Time.unscaledTime-lastLog>2f){lastLog=Time.unscaledTime;Debug.Log($"QUEST_TELEOP connected={ackFresh} enabled={status?.enabled} left={left.tracked} right={right.tracked} left_device={left.device} right_device={right.device} left_aim={leftPointer.tracked} right_aim={aim.tracked} aim_grip_angle_deg={Vector3.Angle(rightMarker.forward,rightAim.forward):F1} video_fresh={videoFresh} video_size={videoTexture?.width}x{videoTexture?.height} frame={displayFrameId} embedded_frames={embeddedFrames} registered={registeredVideo} clock_ready={clockBounds.Ready(now)} camera_age_upper_ms={cameraAge*1000:F1} state_age_upper_ms={stateAge*1000:F1} speed_scale={feedbackSpeed:F2} curved={immersiveView.Curved} scene_ready={sceneReady} aligned={nativeScene.Aligned} gain={selectedGain:F2} left_near={leftTarget.Near} right_near={rightTarget.Near} left_held={leftTarget.Held} right_held={rightTarget.Held} RTT_ms={roundTripMs:F1} reason={status?.reason}");}
    }
    void LateUpdate() {
        double now=timer.Elapsed.TotalSeconds;
        if(sampleLeft==null)return;
        if(previewMode){Interlocked.Exchange(ref outgoing,null);actions.Clear();pendingAction=null;CollectDiagnostic(now);return;}
        if(!connected||now<nextSample){CollectDiagnostic(now);return;}
        nextSample=Math.Max(nextSample+1.0/60.0,now);
        if(pendingAction!=null&&ActionAcknowledged(status,pendingActionId,controlGeneration,clientEpoch))pendingAction=null;
        if(physicalMode&&pendingAction!=null&&!PhysicalSourceGate.CanAction(status,pendingAction,physicalCameraRegistered))pendingAction=null;
        if(pendingAction==null&&actions.Count>0){pendingAction=actions.Dequeue();pendingActionId=++nextActionId;controlGeneration=pendingActionId;nextActionSend=0;if(pendingAction=="calibrate"||pendingAction=="calibrate_grip")calibrationSequence=0;}
        bool allow=sampleAllowed&&!gainAdjusting&&!originChanged&&focused&&!paused;
        bool driveAllowed=!gainAdjusting&&(sampleAllowed||status?.enabled!=true);
        sampleLeft.clutch=allow&&leftTarget.CanMove;sampleRight.clutch=allow&&rightTarget.CanMove;
        if(sentLeftClutch&&!leftTarget.Held)QueueAction("release_left");
        if(sentRightClutch&&!rightTarget.Held)QueueAction("release_right");
        sentLeftClutch=leftTarget.Held;sentRightClutch=rightTarget.Held;
        var packet=new PosePacket {session=session,lease=lease,sequence=++sequence,sample_time_s=now,
            left=sampleLeft,right=sampleRight,head=sampleHead,motion_scale=selectedGain,
            wrist_targets_robot_frame=nativeScene.Ready&&nativeScene.Aligned,
            wrist_targets_base_frame=nativeScene.Ready&&nativeScene.Aligned,
            left_target=leftTarget.Goal(nativeScene),right_target=rightTarget.Goal(nativeScene),
            left_grab_id=leftTarget.GrabId,right_grab_id=rightTarget.GrabId,
            camera_yaw_axis=driveAllowed?cameraStick.x:0,camera_pitch_axis=driveAllowed?cameraStick.y:0,
            base_forward_axis=driveAllowed?baseStick.y:0,base_turn_axis=driveAllowed?baseStick.x:0,
            torso_lift_axis=allow&&status?.torso?.supported==true?torsoLift:0,
            left_closure=Closure(leftTrigger.ReadValue<float>()),right_closure=Closure(rightTrigger.ReadValue<float>()),
            hand_control_enabled=allow&&status?.has_grippers==true&&ValidClosure(leftTrigger.ReadValue<float>())&&ValidClosure(rightTrigger.ReadValue<float>()),
            action=pendingAction!=null&&now>=nextActionSend?pendingAction:"",
            action_id=pendingActionId,control_generation=controlGeneration,
            calibration_revision=(ulong)Math.Max(0,status?.alignment?.calibration_sequence??0)};
        if(physicalMode)PhysicalSourceGate.RestrictPacket(packet,status,physicalCameraRegistered);
        if(packet.action!="")nextActionSend=now+.08;
        if((packet.action=="calibrate"||packet.action=="calibrate_grip")&&calibrationSequence==0)calibrationSequence=sequence;
        sentSamples[sequence]=now;Interlocked.Exchange(ref outgoing,packet);
        foreach(var key in sentSamples.Keys)if(key<sequence-240)sentSamples.TryRemove(key,out _);
        trace?.Record("sample",sequence,now,packet.left.clutch?1:0,packet.right.clutch?1:0);
        lastTargetSample=now;lastLeftTarget=DiagnosticPose.Copy(packet.left_target);lastRightTarget=DiagnosticPose.Copy(packet.right_target);
        CollectDiagnostic(now);
    }
    public static bool GrabRejected(string reason)=>reason=="Grab exceeded calibrated workspace. Release and re-grab."||
        reason=="Grab target too far from measured wrist. Re-grab."||reason=="Grab identity expired. Release and re-grab.";
    public static bool ValidClosure(float trigger)=>!float.IsNaN(trigger)&&!float.IsInfinity(trigger)&&trigger>=0&&trigger<=1;
    public static float Closure(float trigger)=>float.IsNaN(trigger)||float.IsInfinity(trigger)?0:Mathf.Clamp01(trigger);
    public static float TorsoAxis(float down,float up) {
        if(float.IsNaN(down)||float.IsNaN(up)||float.IsInfinity(down)||float.IsInfinity(up))return 0;
        return Mathf.Clamp((up>.15f?up:0)-(down>.15f?down:0),-1,1);
    }
    public static bool DataPathExpired(double now,double joined,double stateAt,double clockAt)=>
        now>=joined+6&&now-Math.Max(stateAt,clockAt)>=2;
    public static string DecodeState(StateMessage state) {
        if(state.SimulationStatusGzip.Length==0)return state.SimulationStatusJson;
        if(!state.SimulationOnly||state.SimulationStatusGzip.Length<18||state.SimulationStatusGzip.Length>1300||
           state.SimulationStatusGzip[0]!=0x1f||state.SimulationStatusGzip[1]!=0x8b)throw new InvalidDataException("Invalid compressed state");
        using(var input=new MemoryStream(state.SimulationStatusGzip.ToByteArray()))
        using(var gzip=new GZipStream(input,CompressionMode.Decompress))
        using(var result=new MemoryStream()) {
            var buffer=new byte[1024];int count;
            while((count=gzip.Read(buffer,0,buffer.Length))>0) {
                if(result.Length+count>8192)throw new InvalidDataException("State expansion exceeds bound");
                result.Write(buffer,0,count);
            }
            return Encoding.UTF8.GetString(result.ToArray());
        }
    }
    void CollectDiagnostic(double now) {
        if(trace==null||now<nextDiagnostic)return;
        nextDiagnostic=Math.Max(nextDiagnostic+1.0/60,now);
        var proof=clockBounds.Current;
        trace.RecordDiagnostic(new DiagnosticSnapshot{
            build=Application.identifier+"/"+Application.version,source_kind=status?.source_kind??"unavailable",
            unity_frame_count=Time.frameCount,app_frame_ms=Time.unscaledDeltaTime*1000,
            video_width=videoTexture!=null?videoTexture.width:0,video_height=videoTexture!=null?videoTexture.height:0,
            trace_faulted=trace.Faulted,
            diagnostic_id=++diagnosticId,client_epoch=clientEpoch??"",client_time_s=now,control_sequence=sequence,state_sequence=status?.sequence??-1,frame_id=displayFrameId,
            target_sample_time_s=lastTargetSample,capture_time_s=displayCameraFrame?.capture_time_s??0,observation_time_s=status?.observation_time_s??0,
            clock_ready=clockBounds.Ready(now),clock_lower_s=DiagnosticSnapshot.Number(proof?.Lower??double.NaN),clock_upper_s=DiagnosticSnapshot.Number(proof?.Upper??double.NaN),
            camera_age_ms=DiagnosticSnapshot.Number(diagnosticCameraAge*1000),state_age_ms=DiagnosticSnapshot.Number(diagnosticStateAge*1000),
            video_gap_ms=DiagnosticSnapshot.Number((now-lastVideo)*1000),state_gap_ms=DiagnosticSnapshot.Number((now-lastAck)*1000),pair_gap_ms=DiagnosticSnapshot.Number((now-lastCameraMatch)*1000),
            rtt_ms=DiagnosticSnapshot.Number(roundTripMs),readiness=previousReadiness,failure_mask=diagnosticFailure,
            left_grip_flags=DiagnosticSnapshot.GripFlags(leftTarget,lg.IsPressed()),right_grip_flags=DiagnosticSnapshot.GripFlags(rightTarget,rg.IsPressed()),
            left_recovery_s=leftTarget.RecoveryRemaining(now),right_recovery_s=rightTarget.RecoveryRemaining(now),recovery_seconds=WristGrabTarget.RecoverySeconds,
            left_tracking_state=ls.ReadValue<int>(),right_tracking_state=rs.ReadValue<int>(),head_tracking_state=hs.ReadValue<int>(),
            connected=connected,focused=focused,paused=paused,curved=immersiveView.Curved,trace_dropped=trace.Dropped,
            gain=selectedGain,feedback_speed=feedbackSpeed,camera_x=cameraStick.x,camera_y=cameraStick.y,base_x=baseStick.x,base_y=baseStick.y,
            robot_reason=status?.reason??"No robot state",connection_reason=connectionMessage,motion_mode=status?.motion_mode??"unknown",
            collision_blocked=status?.ik?.collision_blocked==true,head_blocked=status?.ik?.head_blocked==true,ik_converged=status?.ik?.converged==true,
            planner_known=status?.ik?.finite_motion!=null,planner_accepted=status?.ik?.finite_motion?.accepted==true,
            planner_compute_limited=status?.ik?.finite_motion?.compute_limited==true,
            planner_compute_ms=(float)DiagnosticSnapshot.Number(status?.ik?.finite_motion?.compute_ms??-1),
            planner_reason=status?.ik?.finite_motion?.reason??"unknown",bounds_backend=status?.ik?.finite_motion?.bounds_backend??"unknown",
            torso_input=torsoLift,
            left_closure_input=Closure(leftTrigger.ReadValue<float>()),right_closure_input=Closure(rightTrigger.ReadValue<float>()),
            left_closure_actual=status?.grippers?.left?.actual_closure??-1,right_closure_actual=status?.grippers?.right?.actual_closure??-1,
            torso_actual_m=status?.torso?.actual_m??0,torso_target_m=status?.torso?.target_m??0,
            left_error_m=(float)DiagnosticSnapshot.Number(status?.hands?.left?.position_error_m??-1),right_error_m=(float)DiagnosticSnapshot.Number(status?.hands?.right?.position_error_m??-1),
            left_error_deg=(float)DiagnosticSnapshot.Number(status?.hands?.left?.orientation_error_deg??-1),right_error_deg=(float)DiagnosticSnapshot.Number(status?.hands?.right?.orientation_error_deg??-1),
            left=DiagnosticPose.Copy(sampleLeft),right=DiagnosticPose.Copy(sampleRight),head=DiagnosticPose.Copy(sampleHead),
            left_target=lastLeftTarget,right_target=lastRightTarget,left_actual=DiagnosticPose.Copy(measuredLeft),right_actual=DiagnosticPose.Copy(measuredRight),
            left_cube=DiagnosticPose.World(leftTarget.transform),right_cube=DiagnosticPose.World(rightTarget.transform)});
    }
    IEnumerator DiagnosticLoop() {
        while(true) {
            yield return new WaitForSecondsRealtime(.2f);
            var owner=room;var snapshot=trace?.Latest;double now=timer.Elapsed.TotalSeconds;
            if(!connected||paused||!focused||owner==null||snapshot==null||snapshot.Epoch!=clientEpoch||now-snapshot.Time>.5)continue;
            if(snapshot.Bytes.Length>8192)continue;
            // Latest diagnostics only, one outstanding operation, separate from
            // motion publication. Never queues or replays controls or backlog.
            foreach(var bytes in snapshot.Packets){
                if(!connected||paused||!focused||!ReferenceEquals(room,owner)||timer.Elapsed.TotalSeconds-snapshot.Time>.5)break;
                var publish=owner.LocalParticipant.PublishData(bytes,new[]{robotIdentity},reliable:false,topic:"operator.diagnostics");
                yield return publish;
                trace?.Record("diagnostic_publish",0,timer.Elapsed.TotalSeconds,bytes.Length,publish.IsError?0:1);
                if(publish.IsError)break;
            }
        }
    }
    static double RecoveryAge(double localAge,double robotAge) =>
        Math.Max(0,Math.Max(localAge,double.IsNaN(robotAge)||double.IsInfinity(robotAge)?0:robotAge));
    string HandLabel(string side,TrackedPose pose,WristStatus wrist,WristGrabTarget target,string color){
        string state=!pose.tracked?"TRACKING LOST":!target.Held?(target.ReadyToGrab?"GRIP NOW":target.NeedsRegrab?"RELEASE GRIP":"FIND RING"):!target.CanMove||status?.ik?.collision_blocked==true||status?.ik?.finite_motion?.reason=="hold"?"HOLDING":wrist?.grab_id!=target.GrabId?"HOLDING":wrist.recovery_scale<.999f?"CATCHING UP":"MOVING";
        var hand=side=="LEFT"?status?.grippers?.left:status?.grippers?.right;
        string handInfo=hand==null?"":$"\n{(physicalMode?"ROBOT TOOL":"SIM TOOL")} {hand.actual_closure*100:F0}% / requested {hand.requested_closure*100:F0}%";
        string error=wrist==null?"":physicalMode?$"\nMeasured feedback {wrist.age_upper_s*1000:F0} ms":$"\n{wrist.position_error_m*1000:F1} mm  /  {wrist.orientation_error_deg:F1} deg";
        return $"<color={color}>{side}</color>\n{state}{error}{handInfo}";
    }
    static WristStatus FrameWrist(HandScreenBox value)=>value?.position?.Length==3&&value.rotation_xyzw?.Length==4?
        new WristStatus{position=value.position,rotation_xyzw=value.rotation_xyzw,target=value.position,target_rotation_xyzw=value.rotation_xyzw}:null;
    void SetMarker(Transform marker,TrackedPose p){marker.gameObject.SetActive(p.tracked);marker.SetPositionAndRotation(new Vector3(p.position[0],p.position[1],p.position[2]),new Quaternion(p.rotation_xyzw[0],p.rotation_xyzw[1],p.rotation_xyzw[2],p.rotation_xyzw[3]));}
    void QueueAction(string action) {
        if(physicalMode&&!PhysicalSourceGate.CanAction(status,action,physicalCameraRegistered)&&action!="stop"){
            connectionMessage="Physical capability unavailable: "+action;return;
        }
        if(action=="stop"||action=="calibrate"||action=="calibrate_grip")CancelGainCalibration();
        if(action=="calibrate"||action=="calibrate_grip"){if(action=="calibrate")localStopLatched=false;leftTarget?.ResetSelection();rightTarget?.ResetSelection();}
        if((action=="calibrate"||action=="calibrate_grip")&&panel!=null){originChanged=true;PlacePanel();nativeScene.ResetAlignment();}
        if(action=="stop"){localStopLatched=true;actions.Clear();pendingAction=null;}
        if(action=="hold"){if(localStopLatched)return;actions.Clear();pendingAction=null;}
        if(actions.Count<4)actions.Enqueue(action);
    }
    public static bool ActionAcknowledged(ServerStatus state,ulong actionId,ulong generation,string epoch)=>
        state!=null&&!string.IsNullOrEmpty(epoch)&&state.client_epoch==epoch&&
        state.control_generation==generation&&state.action_ack_id>=actionId;
    [Serializable] class ConnectionConfig { public bool urdf_reference_only, use_direct_livekit;public string session_api_url, robot_id, password, limited_control_url;public TokenResponse direct_livekit; }
    [Serializable] class TokenResponse { public string room, token, livekit_url; }
    void AcceptLease(string candidate,double issuedAt) {
        // Robot monotonic time survives operator sequence resets. Never order
        // freshness tokens by a client counter that restarts on reconnection.
        if(!string.IsNullOrEmpty(candidate)&&!double.IsNaN(issuedAt)&&!double.IsInfinity(issuedAt)&&issuedAt>=leaseIssuedAt){lease=candidate;leaseIssuedAt=issuedAt;}
    }
    bool AcceptStateTime(double issuedAt) {
        if(double.IsNaN(issuedAt)||double.IsInfinity(issuedAt)||issuedAt<=stateIssuedAt)return false;
        stateIssuedAt=issuedAt;return true;
    }
    void QueueState(ServerStatus value,double receivedAt) {
        if(feedbackClock.Observe(value.server_time_s,receivedAt))
            Interlocked.Exchange(ref pendingState,new StateReceipt(value,receivedAt));
    }
    static string RuntimeTracking(XRNode node) {
        var device=InputDevices.GetDeviceAtXRNode(node);
        device.TryGetFeatureValue(UnityEngine.XR.CommonUsages.isTracked,out bool tracked);
        device.TryGetFeatureValue(UnityEngine.XR.CommonUsages.trackingState,out InputTrackingState state);
        return $"{device.isValid}/{tracked}/{(int)state}";
    }
    void BindRoomEvents(Room owner) {
        owner.ConnectionStateChanged+=state=>{if(ReferenceEquals(room,owner))trace?.Record("room_state",(int)state,timer.Elapsed.TotalSeconds);};
        owner.ConnectionQualityChanged+=(quality,participant)=>{if(ReferenceEquals(room,owner))trace?.Record("room_quality",(int)quality,timer.Elapsed.TotalSeconds,participant?.Identity==robotIdentity?1:0);};
        owner.Reconnecting+=_=>{if(ReferenceEquals(room,owner))trace?.Record("room_reconnecting",0,timer.Elapsed.TotalSeconds);};
        owner.Reconnected+=_=>{if(ReferenceEquals(room,owner))trace?.Record("room_reconnected",0,timer.Elapsed.TotalSeconds);};
        owner.DataReceived+=(bytes,participant,kind,topic)=>{
            if(!ReferenceEquals(room,owner))return;
            if(participant?.Identity!=robotIdentity)return;
            if(topic=="robot.clock") {
                try {
                    double at=timer.Elapsed.TotalSeconds;
                    if(clockBounds.Observe(JsonUtility.FromJson<ClockReply>(Encoding.UTF8.GetString(bytes)),clientEpoch,at))lastClockReply=at;
                    var proof=clockBounds.Current;
                    if(proof!=null)trace?.Record("clock_bounds",0,at,proof.Lower,proof.Upper);
                }
                catch(Exception){connectionMessage="Invalid clock reply";}
                return;
            }
            if(topic=="robot.lease") {
                try {
                    var notice=JsonUtility.FromJson<LeaseNotice>(Encoding.UTF8.GetString(bytes));
                    if(notice.session_id==session)AcceptLease(notice.lease,notice.server_time_s);
                }catch(Exception){connectionMessage="Invalid simulation freshness packet";}
                return;
            }
            if(topic=="robot.camera") {
                try {
                    var frame=CameraFrame.Parse(Encoding.UTF8.GetString(bytes));
                    if(frame.frame_id<lastCameraPacketId&&frame.capture_time_s>lastCameraCaptureTime){cameraFrames.Clear();videoPairReset=true;lastCameraPacketId=0;}
                    lastCameraCaptureTime=Math.Max(lastCameraCaptureTime,frame.capture_time_s);
                    lastCameraPacketId=Math.Max(lastCameraPacketId,frame.frame_id);cameraFrames[frame.frame_id]=frame;
                    foreach(var key in cameraFrames.Keys)if(key<frame.frame_id-120)cameraFrames.TryRemove(key,out _);
                }catch(Exception){connectionMessage="Invalid camera targets";}
                return;
            }
            if(topic=="robot.registration") {
                if(!physicalMode||bytes.Length==0||bytes.Length>8192)return;
                try {
                    var proof=clockBounds.Get(timer.Elapsed.TotalSeconds);
                    if(proof==null)return;
                    var registration=JsonUtility.FromJson<PhysicalCameraRegistration>(Encoding.UTF8.GetString(bytes));
                    physicalRegistrations.Accept(registration,status?.registration_binding,timer.Elapsed.TotalSeconds+proof.Upper);
                }catch(Exception){connectionMessage="Invalid physical frame registration";}
                return;
            }
            if(topic!="robot.state")return;
            try{
                var state=StateMessage.Parser.ParseFrom(bytes);
                if(state.SessionId!=session)return;
                var json=DecodeState(state);
                var response=JsonUtility.FromJson<ServerStatus>(json);
                if(previewMode?!ValidPreviewState(state,response):physicalMode?!PhysicalSourceGate.ValidState(state,response):!state.SimulationOnly)return;
                AcceptLease(response.lease,response.server_time_s);
                trace?.Record("state_arrived",response.sequence,timer.Elapsed.TotalSeconds,response.observation_time_s,response.action_ack_id);
                double observed=response.observation_time_s>0?response.observation_time_s:response.server_time_s;
                if(!AcceptStateTime(observed))return;
                if(sentSamples.TryRemove(response.sequence,out double sampled))roundTripMs=(timer.Elapsed.TotalSeconds-sampled)*1000;
                QueueState(response,timer.Elapsed.TotalSeconds);
                trace?.Record("state",response.sequence,timer.Elapsed.TotalSeconds,observed,response.action_ack_id);
            }catch(Exception){connectionMessage="Invalid simulation state";}
        };
        owner.Disconnected+=_=>{if(!ReferenceEquals(room,owner))return;trace?.Record("room_disconnected",0,timer.Elapsed.TotalSeconds);connected=false;lease="";connectionMessage="LiveKit disconnected";};
        owner.ParticipantDisconnected+=participant=>{if(!ReferenceEquals(room,owner))return;if(participant.Identity==robotIdentity){trace?.Record("robot_disconnected",0,timer.Elapsed.TotalSeconds);connected=false;lease="";connectionMessage="Simulation disconnected";}};
        owner.TrackSubscribed+=(track,publication,participant)=>{
            if(!ReferenceEquals(room,owner))return;
            if(participant.Identity!=robotIdentity||!(track is RemoteVideoTrack video))return;
            videoStream?.Stop();videoStream?.Dispose();
            cameraFrames.Clear();receivedFrameId=displayFrameId=lastCameraPacketId=0;
            pairedFrameId=0;displayCameraFrame=null;decodedFrames.Clear();while(decodedOrder.TryDequeue(out _)){}
            lastCameraCaptureTime=0;videoPairReset=false;
            var stream=new VideoStream(video);videoStream=stream;
            BindVideoEvents(owner,stream);
            stream.Start();StartCoroutine(stream.Update());
            long generation=++mediaStatsGeneration;
            StartCoroutine(MediaStats.Poll(()=>{
                var query=((ITrack)video).GetStats();
                return new MediaStats.Query{Ready=()=>query.IsDone,Failed=()=>query.IsError,Results=()=>query.Stats};
            },()=>ReferenceEquals(room,owner)&&ReferenceEquals(videoStream,stream)&&mediaStatsGeneration==generation,
              ()=>connected&&focused&&!paused,()=>timer.Elapsed.TotalSeconds,()=>displayFrameId,generation,trace));
        };
    }
    void BindVideoEvents(Room owner,VideoStream stream) {
        bool Current()=>ReferenceEquals(room,owner)&&ReferenceEquals(videoStream,stream);
        stream.FrameReceived+=frame=>{if(Current())ReceiveVideoFrame(frame);};
        stream.TextureReceived+=texture=>{if(Current())videoTexture=texture;};
        stream.TextureUploaded+=()=>{if(Current()){lastVideo=timer.Elapsed.TotalSeconds;RefreshVideoTargets();trace?.Record("upload",displayFrameId,lastVideo);}};
    }
    void RetireTransports() {
        trace?.Record("transport_retire",0,timer.Elapsed.TotalSeconds,detail:connectionMessage);
        var retiredRoom=room;var retiredStream=videoStream;
        mediaStatsGeneration++;
        // Invalidate ownership before SDK cleanup can dispatch queued events.
        room=null;videoStream=null;connected=false;lease="";
        status=null;clockBounds.Reset();pendingAction=null;registeredVideo=false;
        retiredRoom?.Disconnect();retiredStream?.Stop();retiredStream?.Dispose();
    }
    IEnumerator NetworkLoop() {
        while(true) {
            if(paused||!focused){yield return new WaitForSecondsRealtime(.25f);continue;}
            var path=ConnectionPath();
            ConnectionConfig config=null;
            try{config=JsonUtility.FromJson<ConnectionConfig>(File.ReadAllText(path));}
            catch(Exception){connectionMessage="Missing connection.json in app data";}
            if(config==null){yield return new WaitForSecondsRealtime(2);continue;}
            previewMode=config.robot_id=="carm-preview";
            urdfReferenceMode=previewMode&&config.urdf_reference_only;
            limitedJointTrial=previewMode&&!config.urdf_reference_only&&!string.IsNullOrEmpty(config.limited_control_url);
            physicalMode=config.robot_id=="carm-robot";physicalCameraRegistered=false;
            physicalRuntimeEpoch=physicalModelHash=physicalMountHash=physicalRegistrationEpoch=null;physicalRegistrations.Clear();
            using(var request=config.use_direct_livekit?null:new UnityWebRequest(config.session_api_url+"/api/session/token/operator","POST")) {
                var details=config.direct_livekit;
                if(request!=null){
                    string body=JsonUtility.ToJson(new LoginRequest{robot_id=config.robot_id,password=config.password});
                    request.uploadHandler=new UploadHandlerRaw(Encoding.UTF8.GetBytes(body));request.downloadHandler=new DownloadHandlerBuffer();
                    request.SetRequestHeader("Content-Type","application/json");request.timeout=5;
                    yield return request.SendWebRequest();
                    trace?.Record("login_result",request.responseCode,timer.Elapsed.TotalSeconds,(int)request.result);
                    if(request.result!=UnityWebRequest.Result.Success){connectionMessage="Session API unavailable";yield return new WaitForSecondsRealtime(1);continue;}
                    details=JsonUtility.FromJson<TokenResponse>(request.downloadHandler.text);
                }else if(!physicalMode||details==null||details.room!="feather-carm-physical-robot"||string.IsNullOrEmpty(details.token)||
                        !Uri.TryCreate(details.livekit_url,UriKind.Absolute,out var endpoint)||endpoint.Scheme!="wss"||
                        string.IsNullOrEmpty(endpoint.Host)||!string.IsNullOrEmpty(endpoint.UserInfo)){
                    connectionMessage="Invalid Direct Feather LiveKit invite";
                    yield return new WaitForSecondsRealtime(2);continue;
                }
                session=details.room;robotIdentity="ajux-"+config.robot_id;sequence=0;lease="";leaseIssuedAt=stateIssuedAt=double.NegativeInfinity;status=null;
                feedbackClock.Reset();Interlocked.Exchange(ref pendingState,null);
                leftTarget?.ResetSelection();rightTarget?.ResetSelection();clientEpoch=Guid.NewGuid().ToString("N");clockBounds.Reset();nextClockSend=0;controlGeneration=nextActionId=pendingActionId=0;pendingAction=null;
                displayCameraFrame=null;
                nativeScene.ResetAlignment();
                room=new Room();
                BindRoomEvents(room);
                var connect=room.Connect(details.livekit_url,details.token,new RoomOptions());yield return connect;
                if(!connect.IsError){
                    connected=true;connectionMessage=physicalMode?"LiveKit connected, waiting for Feather":"LiveKit connected, waiting for simulation";
                    joinedAt=timer.Elapsed.TotalSeconds;lastClockReply=lastAck=joinedAt;
                    trace?.Record("room_connected",0,timer.Elapsed.TotalSeconds,detail:clientEpoch);
                    // Connect completion precedes the SDK's ConnectionStateChanged
                    // event. Disconnected owns this flag; reading IsConnected here
                    // can tear down a successful join before that event arrives.
                    while(connected&&!paused&&focused){
                        double networkNow=timer.Elapsed.TotalSeconds;
                        if(DataPathExpired(networkNow,joinedAt,lastAck,lastClockReply)) {
                            trace?.Record("data_path_reconnect",0,networkNow,networkNow-lastAck,networkNow-lastClockReply);
                            connectionMessage="Data path stalled. Reconnecting safely.";break;
                        }
                        if(networkNow>=nextClockSend){
                            nextClockSend=networkNow+1;
                            var clockPacket=Encoding.UTF8.GetBytes(JsonUtility.ToJson(new ClockRequest{epoch=clientEpoch,t1=networkNow}));
                            var clockSend=room.LocalParticipant.PublishData(clockPacket,new[]{robotIdentity},reliable:false,topic:"robot.clock");
                            double deadline=timer.Elapsed.TotalSeconds+2;
                            while(!clockSend.IsDone&&timer.Elapsed.TotalSeconds<deadline&&connected&&!paused&&focused)yield return null;
                            if(!clockSend.IsDone||clockSend.IsError){trace?.Record("publish_timeout",0,timer.Elapsed.TotalSeconds,detail:"clock");break;}
                        }
                        var packet=Interlocked.Exchange(ref outgoing,null);
                        var clockProof=clockBounds.Get(networkNow);
                        if(!previewMode&&packet!=null&&(clockProof?.Ready(networkNow)==true||physicalMode&&packet.action=="stop")){
                            if(physicalMode)PhysicalSourceGate.RestrictPacket(packet,status,physicalCameraRegistered);
                            var msg=new ControlMessage{SessionId=session,LeaseId=lease??"",Seq=(ulong)packet.sequence,
                                TimestampNs=(ulong)DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()*1000000UL,
                                SampleTimeS=packet.sample_time_s,CoordinateFrame=packet.convention,
                                Source="quest-controller-livekit",
                                ControlEnabled=(!physicalMode||PhysicalSourceGate.Qualified(status)&&physicalCameraRegistered)&&
                                    (status?.enabled==true||packet.action=="enable"||packet.action=="grip_prepare"),Action=packet.action??"",
                                LeftHand=WirePose(packet.left),RightHand=WirePose(packet.right),Head=WirePose(packet.head),
                                LeftTracked=packet.left.tracked,RightTracked=packet.right.tracked,HeadTracked=packet.head.tracked,
                                LeftClutch=packet.left.clutch,RightClutch=packet.right.clutch,MotionScale=packet.motion_scale,
                                WristTargetsRobotFrame=packet.wrist_targets_robot_frame,LeftWristTarget=WirePose(packet.left_target),RightWristTarget=WirePose(packet.right_target)};
                            msg.CameraTeleop=packet.camera_teleop;msg.WristTargetsBaseFrame=packet.wrist_targets_base_frame;
                            msg.CameraYawAxis=packet.camera_yaw_axis;msg.CameraPitchAxis=packet.camera_pitch_axis;
                            msg.BaseForwardAxis=packet.base_forward_axis;msg.BaseTurnAxis=packet.base_turn_axis;
                            msg.TorsoLiftAxis=packet.torso_lift_axis;
                            msg.LeftClosure=packet.left_closure;msg.RightClosure=packet.right_closure;msg.HandControlEnabled=packet.hand_control_enabled;
                            msg.AcceptCompressedState=!physicalMode;
                            msg.ProtocolVersion=2;msg.ClientEpoch=clientEpoch;msg.ClockSyncId=clockProof?.Id??"";msg.ClockReceiveS=clockProof?.ReceivedAt??0;
                            msg.ActionId=packet.action_id;msg.ControlGeneration=packet.control_generation;msg.CalibrationRevision=packet.calibration_revision;
                            msg.DisplayedFrameId=(uint)displayFrameId;msg.DisplayedCaptureTimeS=displayCameraFrame?.capture_time_s??0;
                            msg.FeedbackSpeedScale=feedbackSpeed;msg.LeftGrabId=packet.left_grab_id;msg.RightGrabId=packet.right_grab_id;
                            trace?.Record("publish",packet.sequence,timer.Elapsed.TotalSeconds,packet.sample_time_s,msg.ActionId);
                            bool reliable=msg.Action.Length>0;
                            double publishStarted=timer.Elapsed.TotalSeconds;
                            var publish=room.LocalParticipant.PublishData(msg.ToByteArray(),new[]{robotIdentity},reliable:reliable,topic:reliable?"robot.action":"robot.control");
                            double deadline=timer.Elapsed.TotalSeconds+2;
                            while(!publish.IsDone&&timer.Elapsed.TotalSeconds<deadline&&connected&&!paused&&focused)yield return null;
                            trace?.Record("publish_done",packet.sequence,timer.Elapsed.TotalSeconds,(timer.Elapsed.TotalSeconds-publishStarted)*1000,publish.IsError?0:1);
                            if(!publish.IsDone||publish.IsError){trace?.Record("publish_timeout",packet.sequence,timer.Elapsed.TotalSeconds,detail:reliable?"action":"pose");connectionMessage="Control publish stalled";break;}
                        }else yield return null;
                    }
                }else connectionMessage="LiveKit connection failed";
            }
            RetireTransports();videoTexture=null;
            Interlocked.Exchange(ref pendingState,null);feedbackClock.Reset();
            Interlocked.Exchange(ref outgoing,null);actions.Clear();sentSamples.Clear();cameraFrames.Clear();decodedFrames.Clear();while(decodedOrder.TryDequeue(out _)){}
            receivedFrameId=displayFrameId=lastCameraPacketId=pairedFrameId=0;displayCameraFrame=null;
            yield return new WaitForSecondsRealtime(.2f);
        }
    }
    static string ConnectionPath() {
#if UNITY_ANDROID && !UNITY_EDITOR
        using(var unity=new AndroidJavaClass("com.unity3d.player.UnityPlayer"))
        using(var activity=unity.GetStatic<AndroidJavaObject>("currentActivity"))
        using(var files=activity.Call<AndroidJavaObject>("getFilesDir"))
            return Path.Combine(files.Call<string>("getAbsolutePath"),"connection.json");
#else
        return Path.Combine(Application.persistentDataPath,"connection.json");
#endif
    }
    [Serializable] class LoginRequest { public string robot_id,password; }
    [Serializable] class ClockRequest { public string epoch; public double t1; }
    static FeatherTeleop.Protobuf.Pose WirePose(TrackedPose p)=>new FeatherTeleop.Protobuf.Pose{
        XM=p.position[0],YM=p.position[1],ZM=p.position[2],Qx=p.rotation_xyzw[0],Qy=p.rotation_xyzw[1],Qz=p.rotation_xyzw[2],Qw=p.rotation_xyzw[3]};
    void OnApplicationFocus(bool value){trace?.Record("focus",value?1:0,timer.Elapsed.TotalSeconds);focused=value;if(value)panelPlaced=false;else{CancelGainCalibration();QueueAction("hold");room?.Disconnect();connected=false;}}
    void OnApplicationPause(bool value){trace?.Record("pause",value?1:0,timer.Elapsed.TotalSeconds);paused=value;if(!value)panelPlaced=false;else{CancelGainCalibration();QueueAction("hold");room?.Disconnect();connected=false;}}
    static void DisposeObject(UnityEngine.Object value){if(Application.isPlaying)Destroy(value);else DestroyImmediate(value);}
    void TrackingOriginUpdated(XRInputSubsystem subsystem){CancelGainCalibration();originChanged=true;nativeScene.ResetAlignment();QueueAction("hold");}
    void OnDestroy(){ClearUrdfVideoPairs();Application.onBeforeRender-=BeforeRender;trace?.Dispose();foreach(var sub in trackingSubsystems)sub.trackingOriginUpdated-=TrackingOriginUpdated;lifetime?.Cancel();RetireTransports();if(inputAsset!=null){inputAsset.Disable();DisposeObject(inputAsset);}if(pairedTexture!=null){pairedTexture.Release();DisposeObject(pairedTexture);}}

    public void ShareUrdfAnchor(NativeRobotScene scene)=>scene.ShareWorldAnchor(nativeScene);
    public bool UrdfCurved=>immersiveView.Curved;
    bool ApplyDisplayCamera(TrackedPose head){
        var frame=displayCameraFrame;
        nativeScene.CameraWorldAnchored=urdfReferenceMode;
        if(urdfReferenceMode){
            if(!UrdfWristReference.TryReferenceFrame(frame,out frame))return false;
            var aligned=new SceneAlignment{head_origin=head.position,head_rotation_xyzw=head.rotation_xyzw,motion_scale=DefaultGain,calibration_sequence=1};
            return nativeScene.ApplyCamera(frame,aligned,head,true,false);
        }
        return nativeScene.ApplyCamera(frame,status?.alignment,head,status?.calibrated==true&&(!physicalMode||physicalCameraRegistered),status?.camera_control=="head"&&(!physicalMode||status?.capabilities?.head_control==true),gainAdjusting?gainDraft:float.NaN);
    }
    void BeforeRender(){
        if(hp==null||cameraView==null)return;
        var head=ReadPose(hp,hr,ht,hs);
        if(head.tracked){cameraView.transform.SetPositionAndRotation(hp.ReadValue<Vector3>(),hr.ReadValue<Quaternion>());
            if(ApplyDisplayCamera(head)){
                nativeScene.PlaceImage(cameraImage);leftTarget.RefreshCameraFeedback(nativeScene);rightTarget.RefreshCameraFeedback(nativeScene);
            }}
        trace?.Record("render_submit",displayFrameId,timer.Elapsed.TotalSeconds,displayCameraFrame?.capture_time_s??0,registeredVideo?1:0);
    }

    void PlacePanel(){var rotation=cameraView.transform.rotation;panel.SetPositionAndRotation(cameraView.transform.position+rotation*new Vector3(0,.43f,1.3f),rotation);}
    sealed class UrdfVideoPair {public long id;public CameraFrame frame;public RenderTexture pixels;}
    readonly List<UrdfVideoPair> urdfVideoPairs=new List<UrdfVideoPair>();long lastBufferedUrdfId;
    public const int UrdfVideoPairCapacity=4;
    public static int NewestEligiblePair(long[] ids,long displayed,Func<int,bool> valid){for(int i=ids.Length-1;i>=0;i--)if(ids[i]>=displayed&&valid(i))return i;return -1;}
    void ClearUrdfVideoPairs(){foreach(var pair in urdfVideoPairs){pair.pixels.Release();DisposeObject(pair.pixels);}urdfVideoPairs.Clear();lastBufferedUrdfId=0;}
    void RefreshVideoTargets() {
        if(videoPairReset){ClearUrdfVideoPairs();displayFrameId=pairedFrameId=0;displayCameraFrame=null;videoPairReset=false;}
        var buffer=videoStream?.VideoBuffer?.Info;
        if(buffer==null||videoTexture==null||!decodedFrames.TryGetValue(buffer,out long id)||id<displayFrameId)return;
        // Present fresh pixels even when registration is unavailable. Never attach
        // the previous frame's wrist/camera poses to a new image.
        bool matched=cameraFrames.TryGetValue(id,out var frame)&&CameraLens.TryCreate(frame,out _);
        // This optional measured reference presents pixels only when their exact
        // capture has encoder brackets. Keep the existing paired pixels during
        // the short wait; ordinary preview/Sim/physical presentation is unchanged.
        RenderTexture admittedPixels=null;
        if(urdfReferenceMode){
            if(matched&&id>lastBufferedUrdfId){
                if(urdfVideoPairs.Count>0&&(urdfVideoPairs[0].pixels.width!=videoTexture.width||urdfVideoPairs[0].pixels.height!=videoTexture.height))ClearUrdfVideoPairs();
                var pixels=new RenderTexture(videoTexture.width,videoTexture.height,0);pixels.Create();Graphics.Blit(videoTexture,pixels);
                urdfVideoPairs.Add(new UrdfVideoPair{id=id,frame=frame,pixels=pixels});lastBufferedUrdfId=id;
                if(urdfVideoPairs.Count>UrdfVideoPairCapacity){var old=urdfVideoPairs[0];urdfVideoPairs.RemoveAt(0);old.pixels.Release();DisposeObject(old.pixels);}
            }
            var ids=urdfVideoPairs.ConvertAll(pair=>pair.id).ToArray();int selected=NewestEligiblePair(ids,displayFrameId,i=>UrdfWristReference.CanPresent(urdfVideoPairs[i].frame));
            if(selected<0)return;
            var pair=urdfVideoPairs[selected];id=pair.id;frame=pair.frame;admittedPixels=pair.pixels;matched=true;
        }
        if(frame?.intrinsics?.stereo_layout!=null&&
            (!(previewMode&&status?.source_kind=="physical_preview"&&!status.control_eligible&&!status.enabled||physicalMode&&status?.source_kind=="physical_robot")||
             !CameraLens.StereoRasterMatches(frame,videoTexture.width,videoTexture.height)))return;
        if(id==displayFrameId&&(!matched||pairedFrameId==id))return;
        if(pairedTexture==null||pairedTexture.width!=videoTexture.width||pairedTexture.height!=videoTexture.height){
            if(pairedTexture!=null){pairedTexture.Release();DisposeObject(pairedTexture);}
            pairedTexture=new RenderTexture(videoTexture.width,videoTexture.height,0);pairedTexture.Create();
        }
        if(id!=displayFrameId){
            double started=timer.Elapsed.TotalSeconds;
            Graphics.Blit(admittedPixels==null?videoTexture:admittedPixels,pairedTexture);
            trace?.Record("texture_copy_submit",id,timer.Elapsed.TotalSeconds,(timer.Elapsed.TotalSeconds-started)*1000,
                          detail:"CPU submission only, not GPU completion");
        }
        robotView.texture=pairedTexture;immersiveView.SetTexture(pairedTexture);displayFrameId=id;registeredVideo=matched;
        if(matched){pairedFrameId=id;displayCameraFrame=frame;lastCameraMatch=timer.Elapsed.TotalSeconds;}
        else displayCameraFrame=null;
        trace?.Record("present",id,timer.Elapsed.TotalSeconds,matched?frame.capture_time_s:0,matched?1:0);
    }
    void ReceiveVideoFrame(LiveKit.VideoFrame frame) {
        if(frameInfo==null){connectionMessage="SDK frame identity unavailable; control held";return;}
        var info=frameInfo.GetValue(frame) as LiveKit.Proto.VideoBufferInfo;
        if(info==null||frame.Metadata?.HasFrameId!=true)return;
        decodedFrames[info]=(long)frame.Metadata.FrameId;decodedOrder.Enqueue(info);
        try{
            var capture=CameraWire.Decode(frame.Metadata.UserData?.ToByteArray(),(long)frame.Metadata.FrameId);
            if(capture?.intrinsics?.stereo_layout!=null&&!previewMode&&!physicalMode)capture=null;
            if(capture!=null){cameraFrames[capture.frame_id]=capture;Interlocked.Increment(ref embeddedFrames);}
        }catch(Exception){connectionMessage="Invalid embedded camera pose";}
        trace?.Record("decoded",(long)frame.Metadata.FrameId,timer.Elapsed.TotalSeconds,frame.Metadata.HasUserTimestamp?frame.Metadata.UserTimestamp/1e6:0);
        while(decodedOrder.Count>120&&decodedOrder.TryDequeue(out var old))decodedFrames.TryRemove(old,out _);
    }
    public static float GainFromHeight(float initial,float heightDelta) {
        if(float.IsNaN(initial)||float.IsInfinity(initial))initial=DefaultGain;
        if(float.IsNaN(heightDelta)||float.IsInfinity(heightDelta))heightDelta=0;
        return Mathf.Clamp(Mathf.Round((initial+heightDelta*4f)*20f)/20f,MinimumGain,MaximumGain);
    }
    void CancelGainCalibration(){gainAdjusting=false;gainDraft=selectedGain;}
    void ToggleGainCalibration() {
        if(leftTarget.Held||rightTarget.Held||lg.IsPressed()||rg.IsPressed()||leftTrigger.ReadValue<float>()>.15f||rightTrigger.ReadValue<float>()>.15f){
            connectionMessage="Release grips and triggers before adjusting gain";return;
        }
        if(localStopLatched||status?.stop_latched==true){CancelGainCalibration();connectionMessage="Press X Recenter to clear Stop before calibration";return;}
        var head=ReadPose(hp,hr,ht,hs);var left=ReadPose(lp,lr,lt,ls);var right=ReadPose(rp,rr,rt,rs);
        if(!focused||paused||!connected||!head.tracked||!left.tracked||!right.tracked||!nativeScene.Ready||!nativeScene.Aligned||timer.Elapsed.TotalSeconds-lastAck>=.5){
            CancelGainCalibration();connectionMessage="Fresh feedback and tracked controllers are required for gain calibration";return;
        }
        if(gainAdjusting){selectedGain=gainDraft;CancelGainCalibration();QueueAction("calibrate");}
        else{gainAdjusting=true;gainDraft=gainOriginValue=selectedGain;gainOriginY=left.position[1];QueueAction("hold");}
        trace?.Record("gain_calibration",gainAdjusting?1:0,timer.Elapsed.TotalSeconds,gainAdjusting?gainDraft:selectedGain);
    }
    public bool TryGetUrdfPreview(out CameraFrame frame,out Vector3 origin,out Quaternion rotation,out double age) {
        frame=displayCameraFrame;origin=cameraImage==null?Vector3.zero:cameraImage.position;rotation=cameraImage==null?Quaternion.identity:cameraImage.rotation;
        double now=timer.Elapsed.TotalSeconds;age=clockBounds.Ready(now)?clockBounds.AgeUpper(frame?.capture_time_s??0,now):double.PositiveInfinity;
        return previewMode&&registeredVideo&&frame!=null&&pairedFrameId==displayFrameId&&frame.frame_id==displayFrameId&&
            cameraImage!=null&&nativeScene.Ready&&focused&&!paused&&now-lastVideo<.25&&now-lastCameraMatch<(urdfReferenceMode?UrdfWristReference.BoundedDisplayAge:.25)&&age>=0&&age<(urdfReferenceMode?UrdfWristReference.BoundedDisplayAge:.25);
    }
    public bool ReadUrdfInputs(out TrackedPose left,out TrackedPose right,out TrackedPose head,out bool x,out bool b,out bool a){
        left=right=head=null;x=b=a=false;if(lp==null||rp==null||hp==null)return false;
        left=ReadPose(lp,lr,lt,ls,lg);right=ReadPose(rp,rr,rt,rs,rg);head=ReadPose(hp,hr,ht,hs);
        x=calibrate.WasPressedThisFrame();b=stop.WasPressedThisFrame();a=switchView.WasPressedThisFrame();
        return focused&&!paused;
    }
    public void HideDualPreviewHud(){if(!previewMode)return;if(panel!=null)panel.gameObject.SetActive(false);leftTarget?.gameObject.SetActive(false);rightTarget?.gameObject.SetActive(false);
        // WristGrabTarget retains the deliberate grip-edge/release gate. State
        // input lets XR select on the next phase after that gate becomes ready.
        foreach(var marker in new[]{leftMarker,rightMarker})if(marker!=null){var direct=marker.GetComponent<XRDirectInteractor>();if(direct!=null)direct.selectActionTrigger=XRBaseInputInteractor.InputTriggerType.State;}
    }
    public void RecordBoundedEvent(string name,long sequence,string detail){trace?.Record(name,sequence,timer.Elapsed.TotalSeconds,detail:detail);}
    public void RecenterUrdfPreview(){if(previewMode)nativeScene.ResetAlignment();}
    void ToggleCameraSurface() {
        immersiveView.SetCurved(!immersiveView.Curved);

        Debug.Log($"QUEST_VIEW curved={immersiveView.Curved} frame={displayFrameId}");
    }
    void SizeVideo() {
        immersiveView.SetFrame(displayCameraFrame);
        LayoutHud();
    }
    void LayoutHud() {
        if(panelBackground==null||titleText==null)return;
        robotView.gameObject.SetActive(false);
        panelBackground.rectTransform.sizeDelta=new Vector2(1100,300);
        hudBackdrop.gameObject.SetActive(false);
        PlaceText(titleText,new Vector2(-300,130),new Vector2(420,35),28);
        PlaceText(connectionText,new Vector2(260,130),new Vector2(540,35),22);
        PlaceText(videoText,new Vector2(0,90),new Vector2(1000,28),19);
        PlaceText(statusText,new Vector2(-70,50),new Vector2(840,45),23);
        PlaceText(leftText,new Vector2(-265,0),new Vector2(420,60),20);
        PlaceText(rightText,new Vector2(265,0),new Vector2(420,60),20);
        PlaceText(detailText,new Vector2(0,-55),new Vector2(1000,45),19);
        foreach(var menu in menuRects)menu.anchoredPosition=new Vector2(menu.anchoredPosition.x,-110);
    }
    static void PlaceText(Text text,Vector2 position,Vector2 size,int font) {
        text.rectTransform.anchoredPosition=position;text.rectTransform.sizeDelta=size;text.fontSize=font;
    }
    Text MakeText(Transform parent,string value,Vector2 size,Vector2 position,int fontSize=28){
        var go=new GameObject("Text",typeof(RectTransform),typeof(Text));go.transform.SetParent(parent,false);
        var rect=go.GetComponent<RectTransform>();rect.sizeDelta=size;rect.anchoredPosition=position;
        var text=go.GetComponent<Text>();text.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");text.fontSize=fontSize;text.color=Color.white;text.alignment=TextAnchor.MiddleLeft;text.text=value;text.raycastTarget=false;return text;
    }
    void BuildScene(){
        cameraView=Camera.main;if(cameraView==null)cameraView=new GameObject("Main Camera",typeof(Camera),typeof(AudioListener)).GetComponent<Camera>();
        cameraView.tag="MainCamera";cameraView.nearClipPlane=.05f;cameraView.farClipPlane=100;
        cameraView.clearFlags=CameraClearFlags.SolidColor;cameraView.backgroundColor=new Color(.03f,.07f,.12f);
        var light=new GameObject("Light",typeof(Light)).GetComponent<Light>();light.type=LightType.Directional;light.transform.rotation=Quaternion.Euler(50,20,0);
        RenderSettings.ambientMode=UnityEngine.Rendering.AmbientMode.Flat;RenderSettings.ambientLight=new Color(.45f,.45f,.48f);
        ground=GameObject.CreatePrimitive(PrimitiveType.Plane);ground.transform.position=new Vector3(0,-1.7f,0);ground.transform.localScale=Vector3.one*3;ground.GetComponent<Renderer>().material=new Material(Shader.Find("Unlit/Color")){color=new Color(.08f,.13f,.18f)};
        new GameObject("XR Interaction Manager").AddComponent<XRInteractionManager>();
        var eventObject=new GameObject("XR Event System",typeof(EventSystem));
        var inputModule=eventObject.AddComponent<XRUIInputModule>();inputModule.enableBuiltinActionsAsFallback=false;inputModule.enableMouseInput=false;inputModule.enableTouchInput=false;inputModule.enableGamepadInput=false;inputModule.enableJoystickInput=false;
        var go=new GameObject("Operator panel",typeof(RectTransform),typeof(Canvas),typeof(TrackedDeviceGraphicRaycaster));panel=go.transform;
        var canvas=go.GetComponent<Canvas>();canvas.renderMode=RenderMode.WorldSpace;canvas.worldCamera=cameraView;canvas.overrideSorting=true;canvas.sortingOrder=20;
        go.GetComponent<RectTransform>().sizeDelta=new Vector2(1000,980);panel.localScale=Vector3.one*.0014f;
        var background=new GameObject("Background",typeof(RectTransform),typeof(Image));background.transform.SetParent(panel,false);background.GetComponent<RectTransform>().sizeDelta=new Vector2(1000,980);panelBackground=background.GetComponent<Image>();panelBackground.color=new Color(.045f,.08f,.12f,.94f);
        var hud=new GameObject("Head view HUD",typeof(RectTransform),typeof(Image));hud.transform.SetParent(panel,false);
        hudBackdrop=hud.GetComponent<Image>();hudBackdrop.color=new Color(.045f,.08f,.12f,.94f);
        hudBackdrop.rectTransform.sizeDelta=new Vector2(1100,360);hudBackdrop.rectTransform.anchoredPosition=new Vector2(0,450);hud.SetActive(false);
        titleText=MakeText(panel,"FEATHER   /   GRIPPER 25",new Vector2(900,50),new Vector2(0,432),36);
        connectionText=MakeText(panel,"CONNECTING  ·  LIVEKIT SIMULATION",new Vector2(900,32),new Vector2(0,383),23);
        var viewObject=new GameObject("Live robot view",typeof(RectTransform),typeof(RawImage));viewObject.transform.SetParent(panel,false);
        viewObject.GetComponent<RectTransform>().sizeDelta=new Vector2(900,506);viewObject.GetComponent<RectTransform>().anchoredPosition=new Vector2(0,95);
        robotView=viewObject.GetComponent<RawImage>();robotView.raycastTarget=false;robotView.color=Color.white;
        viewObject.AddComponent<RectMask2D>();
        var cameraSurface=new GameObject("Immersive calibrated camera rays");cameraImage=cameraSurface.transform;
        immersiveView=cameraSurface.AddComponent<ImmersiveCameraView>();
        viewObject.SetActive(false);
        nativeScene=new GameObject("Measured robot scene").AddComponent<NativeRobotScene>();nativeScene.Load();
        leftTarget=WristGrabTarget.Create("LEFT",new Color(.3f,.8f,1),1);
        rightTarget=WristGrabTarget.Create("RIGHT",new Color(1,.65f,.2f),2);
        videoText=MakeText(panel,"SIMULATION VIDEO WAITING",new Vector2(870,28),new Vector2(0,327),18);
        statusText=MakeText(panel,"Aligning automatically. Grip a wrist ring to move.",new Vector2(900,65),new Vector2(0,-205),24);
        leftText=MakeText(panel,"LEFT\nTRACKING LOST",new Vector2(420,100),new Vector2(-225,-290),20);
        rightText=MakeText(panel,"RIGHT\nTRACKING LOST",new Vector2(420,100),new Vector2(225,-290),20);
        detailText=MakeText(panel,"Side grips: wrists. Index triggers: close each hand.\nR3 + right stick: lift. R3 tap: view. A: camera. L3: gain. Y: menu.",new Vector2(900,60),new Vector2(0,-374),21);
        string[] names={"RECENTER (X)","STOP (B)","CAMERA (A)"};string[] commands={"calibrate","stop","toggle_camera_control"};
        for(int i=0;i<names.Length;i++){
            var button=new GameObject(names[i],typeof(RectTransform),typeof(Image),typeof(Button));button.transform.SetParent(panel,false);
            motionButtons.Add(button);
            var rect=button.GetComponent<RectTransform>();rect.sizeDelta=new Vector2(205,60);rect.anchoredPosition=new Vector2((i-1f)*230,-440);menuRects.Add(rect);
            button.GetComponent<Image>().color=i==1?new Color(.65f,.09f,.16f):new Color(.13f,.4f,.55f);
            string command=commands[i];button.GetComponent<Button>().onClick.AddListener(()=>QueueAction(command));
            var text=MakeText(button.transform,names[i],new Vector2(200,60),Vector2.zero,20);text.alignment=TextAnchor.MiddleCenter;
        }
        var gainButton=new GameObject("Movement gain",typeof(RectTransform),typeof(Image),typeof(Button));gainButton.transform.SetParent(panel,false);
        gainButton.GetComponent<RectTransform>().sizeDelta=new Vector2(130,45);gainButton.GetComponent<RectTransform>().anchoredPosition=new Vector2(455,50);
        gainButton.GetComponent<Image>().color=new Color(.13f,.4f,.55f);gainControl=gainButton.GetComponent<Button>();gainControl.onClick.AddListener(ToggleGainCalibration);
        gainText=MakeText(gainButton.transform,"GAIN 2.00\nL3 ADJUST",new Vector2(130,45),Vector2.zero,16);
        leftMarker=CreateMarker("Left controller",new Color(.3f,.8f,1));rightMarker=CreateMarker("Right controller",new Color(1,.65f,.2f));
        leftAim=CreateAimRay("L",new Color(.3f,.8f,1),leftSelect);
        rightAim=CreateAimRay("R",new Color(1,.65f,.2f),null);
        AddDirectInteractor(leftMarker,lg,1);AddDirectInteractor(rightMarker,rg,2);
        LayoutHud();ground.SetActive(false);PlacePanel();
        var subs=new List<XRInputSubsystem>();SubsystemManager.GetSubsystems(subs);foreach(var sub in subs){sub.TrySetTrackingOriginMode(TrackingOriginModeFlags.Device);sub.trackingOriginUpdated+=TrackingOriginUpdated;trackingSubsystems.Add(sub);}
    }
    Transform CreateMarker(string name,Color color){
        var go=GameObject.CreatePrimitive(PrimitiveType.Sphere);go.name=name+" grip origin";go.transform.localScale=Vector3.one*.014f;
        go.GetComponent<SphereCollider>().isTrigger=true;go.GetComponent<SphereCollider>().radius=4;
        go.AddComponent<Rigidbody>().isKinematic=true;go.GetComponent<Renderer>().material=new Material(Shader.Find("Unlit/Color")){color=color};return go.transform;
    }
    void AddDirectInteractor(Transform marker,InputAction grip,int layer){
        var direct=marker.gameObject.AddComponent<XRDirectInteractor>();direct.interactionLayers=layer;direct.keepSelectedTargetValid=true;
        direct.selectInput=new XRInputButtonReader {inputSourceMode=XRInputButtonReader.InputSourceMode.InputActionReference,inputActionReferencePerformed=InputActionReference.Create(grip),inputActionReferenceValue=InputActionReference.Create(grip)};
        direct.selectActionTrigger=XRBaseInputInteractor.InputTriggerType.StateChange;
    }
    Transform CreateAimRay(string label,Color color,InputAction press){
        var ray=new GameObject(label+" native OpenXR aim");ray.SetActive(false);
        var interactor=ray.AddComponent<XRRayInteractor>();interactor.enableUIInteraction=press!=null;interactor.maxRaycastDistance=4f;interactor.interactionLayers=0;
        if(press!=null)interactor.uiPressInput=new XRInputButtonReader {inputSourceMode=XRInputButtonReader.InputSourceMode.InputActionReference,inputActionReferencePerformed=InputActionReference.Create(press),inputActionReferenceValue=InputActionReference.Create(press)};
        var line=ray.AddComponent<LineRenderer>();line.material=new Material(Shader.Find("Sprites/Default"));
        var visual=ray.AddComponent<XRInteractorLineVisual>();visual.lineWidth=.0025f;visual.overrideInteractorLineLength=true;visual.lineLength=.35f;
        var gradient=new Gradient();gradient.SetKeys(new[]{new GradientColorKey(color,0),new GradientColorKey(color,1)},new[]{new GradientAlphaKey(1,0),new GradientAlphaKey(.6f,1)});
        visual.validColorGradient=gradient;visual.invalidColorGradient=gradient;
        // A pose glyph, not an unverified physical controller mesh: local +Z
        // is exactly the native aim direction on both sides.
        var glyph=new GameObject(label+" aim arrow",typeof(MeshFilter),typeof(MeshRenderer));glyph.transform.SetParent(ray.transform,false);
        var mesh=new Mesh();mesh.vertices=new[]{new Vector3(-.012f,-.012f,.035f),new Vector3(.012f,-.012f,.035f),new Vector3(.012f,.012f,.035f),new Vector3(-.012f,.012f,.035f),new Vector3(0,0,.075f)};
        mesh.triangles=new[]{0,1,4,1,2,4,2,3,4,3,0,4,0,3,2,0,2,1};mesh.RecalculateNormals();mesh.RecalculateBounds();
        glyph.GetComponent<MeshFilter>().sharedMesh=mesh;glyph.GetComponent<MeshRenderer>().material=new Material(Shader.Find("Unlit/Color")){color=color};
        ray.SetActive(true);return ray.transform;
    }
}
