using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEditor.XR.Management;
using UnityEditor.XR.Management.Metadata;
using UnityEditor.XR.OpenXR.Features;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.Rendering;
using UnityEngine.XR.Management;
using UnityEngine.XR.OpenXR;

public static class QuestBuild {
    [MenuItem("Quest Teleop/Configure")]
    public static void Configure() {
        PlayerSettings.companyName="Alessandro";PlayerSettings.productName="Feather LiveKit Sim";
        PlayerSettings.SetApplicationIdentifier(NamedBuildTarget.Android,"com.alessandro.featherlivekit");
        PlayerSettings.SetScriptingBackend(NamedBuildTarget.Android,ScriptingImplementation.IL2CPP);
        PlayerSettings.Android.targetArchitectures=AndroidArchitecture.ARM64;
        PlayerSettings.Android.minSdkVersion=AndroidSdkVersions.AndroidApiLevel29;
        PlayerSettings.Android.targetSdkVersion=AndroidSdkVersions.AndroidApiLevelAuto;
        PlayerSettings.Android.forceInternetPermission=true;
        PlayerSettings.insecureHttpOption=InsecureHttpOption.DevelopmentOnly;
        PlayerSettings.SetUseDefaultGraphicsAPIs(BuildTarget.Android,false);
        PlayerSettings.SetGraphicsAPIs(BuildTarget.Android,new[]{GraphicsDeviceType.Vulkan});
        PlayerSettings.stripEngineCode=false;
        PlayerSettings.colorSpace=ColorSpace.Linear;
        PlayerSettings.defaultInterfaceOrientation=UIOrientation.LandscapeLeft;
        PlayerSettings.runInBackground=false;
        // Dynamically generated scene materials must survive shader stripping.
        var graphics=new SerializedObject(AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/GraphicsSettings.asset").First());
        var included=graphics.FindProperty("m_AlwaysIncludedShaders");
        foreach(string shaderName in new[]{"Unlit/Color","Sprites/Default","UI/Default","Standard"}) {
            var shader=Shader.Find(shaderName);
            if(shader==null)throw new Exception("Required shader missing: "+shaderName);
            bool found=false;for(int i=0;i<included.arraySize;i++)if(included.GetArrayElementAtIndex(i).objectReferenceValue==shader)found=true;
            if(!found){int index=included.arraySize;included.InsertArrayElementAtIndex(index);included.GetArrayElementAtIndex(index).objectReferenceValue=shader;}
        }
        graphics.ApplyModifiedPropertiesWithoutUndo();
        var property=new SerializedObject(AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/ProjectSettings.asset").First());
        property.FindProperty("activeInputHandler").intValue=1;property.ApplyModifiedPropertiesWithoutUndo();
        if(!EditorBuildSettings.TryGetConfigObject<XRGeneralSettingsPerBuildTarget>(XRGeneralSettings.k_SettingsKey,out var perTarget)) {
            perTarget=ScriptableObject.CreateInstance<XRGeneralSettingsPerBuildTarget>();
            AssetDatabase.CreateAsset(perTarget,"Assets/XRGeneralSettings.asset");
            EditorBuildSettings.AddConfigObject(XRGeneralSettings.k_SettingsKey,perTarget,true);
        }
        if(!perTarget.HasSettingsForBuildTarget(BuildTargetGroup.Android))perTarget.CreateDefaultSettingsForBuildTarget(BuildTargetGroup.Android);
        var general=XRGeneralSettingsPerBuildTarget.XRGeneralSettingsForBuildTarget(BuildTargetGroup.Android);
        if(general.Manager==null) {
            var manager=ScriptableObject.CreateInstance<XRManagerSettings>();
            AssetDatabase.CreateAsset(manager,"Assets/XRManager.asset");general.Manager=manager;
        }
        general.InitManagerOnStart=true;
        if(!XRPackageMetadataStore.AssignLoader(general.Manager,"UnityEngine.XR.OpenXR.OpenXRLoader",BuildTargetGroup.Android))
            throw new Exception("Unable to assign OpenXR loader");
        var settings=OpenXRSettings.GetSettingsForBuildTargetGroup(BuildTargetGroup.Android);
        settings.renderMode=OpenXRSettings.RenderMode.SinglePassInstanced;
        foreach(var feature in settings.GetFeatures<UnityEngine.XR.OpenXR.Features.OpenXRFeature>()) {
            string name=feature.GetType().FullName;
            feature.enabled=name.Contains("OculusTouchControllerProfile") || name.Contains("MetaQuestTouchPlusControllerProfile") || name.Contains("MetaQuestTouchProControllerProfile") || name.Contains("MetaQuestFeature") || name.Contains("CameraRefreshFeature");
            Debug.Log("OpenXR feature: "+name+" enabled="+feature.enabled);
        }
        EditorUtility.SetDirty(settings);EditorUtility.SetDirty(general);EditorUtility.SetDirty(general.Manager);
        Directory.CreateDirectory("Assets/Scenes");
        var scene=EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        EditorSceneManager.SaveScene(scene,"Assets/Scenes/Teleop.unity");
        EditorBuildSettings.scenes=new[]{new EditorBuildSettingsScene("Assets/Scenes/Teleop.unity",true)};
        AssetDatabase.SaveAssets();
    }
    public static void Build() {
        Configure();
        Directory.CreateDirectory("../builds");
        var output=Environment.GetEnvironmentVariable("QUEST_APK_OUTPUT");
        if(string.IsNullOrWhiteSpace(output))output="../builds/FeatherQuestTeleop.apk";
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(output)));
        var report=BuildPipeline.BuildPlayer(new BuildPlayerOptions {scenes=new[]{"Assets/Scenes/Teleop.unity"},locationPathName=output,target=BuildTarget.Android,options=BuildOptions.Development,
            extraScriptingDefines=Environment.GetCommandLineArgs().Contains("-livekitLogs")?new[]{"LK_VERBOSE"}:Array.Empty<string>()});
        if(report.summary.result!=BuildResult.Succeeded)throw new Exception("Quest build failed: "+report.summary.result);
        Debug.Log("QUEST_APK_BUILT "+report.summary.outputPath);
    }
    public static void FeedbackValidation() {
        PhysicalPreviewProbe();
        HandInputProbe();
        TorsoAndDataProbe();
        GainCalibrationProbe();
        RenderPhaseProbe();
        DiagnosticsProbe();
        MediaStatsProbe();
        AcquisitionProbe();
        InternetProbe();
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        OwnershipProbe();
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        ClockProbe();
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        FeedbackProbe();
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        LensProbe();
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        CurvaturePreview();
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        Preview();
    }
    public static void FeedbackCandidate() { FeedbackValidation(); Build(); }
    public static void PhysicalPreviewProbe() {
        int checks=0;void Check(bool value,string why){checks++;if(!value)throw new Exception("PREVIEW_GATE_FAILED "+why);}
        var state=new FeatherTeleop.Protobuf.StateMessage{SimulationOnly=false,ControlActive=false,ActuatorEnabled=false};
        var status=new ServerStatus{source_kind="physical_preview",enabled=false,control_eligible=false};
        Check(QuestTeleop.ValidPreviewState(state,status),"explicit observe-only source accepted");
        state.ActuatorEnabled=true;Check(!QuestTeleop.ValidPreviewState(state,status),"motor enable rejected");state.ActuatorEnabled=false;
        state.ControlActive=true;Check(!QuestTeleop.ValidPreviewState(state,status),"active control rejected");state.ControlActive=false;
        state.SimulationOnly=true;Check(!QuestTeleop.ValidPreviewState(state,status),"simulator cannot be physical preview");state.SimulationOnly=false;
        status.control_eligible=true;Check(!QuestTeleop.ValidPreviewState(state,status),"motion eligibility rejected");status.control_eligible=false;
        status.enabled=true;Check(!QuestTeleop.ValidPreviewState(state,status),"enabled payload rejected");status.enabled=false;
        status.source_kind="physical";Check(!QuestTeleop.ValidPreviewState(state,status),"unqualified physical source rejected");
        Check(!QuestTeleop.ValidPreviewState(state,null)&&!QuestTeleop.ValidPreviewState(null,status),"missing source rejected");
        Debug.Log("QUEST_PHYSICAL_PREVIEW_GATE_PASSED "+checks+" checks; camera only, no physical actuation qualification");
    }
    public static void HandInputProbe() {
        int checks=0;void Check(bool value,string why){checks++;if(!value)throw new Exception("HAND_INPUT_FAILED "+why);}
        var router=new RightStickRouter();
        router.Route(new Vector2(.3f,.7f),false,true,0,out var camera,out var lift,out var toggle);
        Check(camera==new Vector2(.3f,.7f)&&lift==0&&!toggle,"normal stick aims camera");
        router.Route(new Vector2(.3f,.7f),true,true,.1,out camera,out lift,out toggle);
        Check(camera==Vector2.zero&&lift==.7f&&!toggle,"R3 owns stick for lift");
        router.Route(new Vector2(0,-.6f),true,true,.2,out camera,out lift,out toggle);
        Check(camera==Vector2.zero&&lift==-.6f,"R3 lowering suppresses camera");
        router.Route(new Vector2(0,-.6f),false,true,.3,out camera,out lift,out toggle);
        Check(camera==Vector2.zero&&lift==0&&!toggle,"release deflected stick moves neither camera nor view");
        router.Route(Vector2.right,false,true,.4,out camera,out lift,out toggle);
        Check(camera==Vector2.zero,"camera still awaits neutral");
        router.Route(Vector2.zero,false,true,.5,out camera,out lift,out toggle);
        router.Route(Vector2.right,false,true,.6,out camera,out lift,out toggle);
        Check(camera==Vector2.right,"neutral restores camera control");
        router.Route(Vector2.zero,true,true,1,out camera,out lift,out toggle);
        router.Route(Vector2.zero,false,true,1.2,out camera,out lift,out toggle);
        Check(toggle,"unused short R3 tap toggles view on release");
        router.Route(Vector2.zero,true,true,2,out camera,out lift,out toggle);
        router.Route(Vector2.zero,false,true,2.6,out camera,out lift,out toggle);
        Check(!toggle,"long hold does not toggle view");
        router.Route(Vector2.up,true,true,3,out camera,out lift,out toggle);
        router.Route(Vector2.up,true,false,3.1,out camera,out lift,out toggle);
        Check(lift==0&&camera==Vector2.zero&&!toggle,"tracking loss zeros commands");
        foreach(float input in new[]{0f,.25f,.5f,1f})Check(QuestTeleop.Closure(input)==input,"proportional independent closure");
        Check(!QuestTeleop.ValidClosure(float.NaN)&&!QuestTeleop.ValidClosure(float.PositiveInfinity)&&!QuestTeleop.ValidClosure(-.1f)&&QuestTeleop.ValidClosure(.5f),"invalid trigger cannot grant hand intent");
        Check(QuestTeleop.Closure(float.NaN)==0&&QuestTeleop.Closure(2)==1,"invalid/bounded closure");
        var msg=new FeatherTeleop.Protobuf.ControlMessage{LeftClosure=.25f,RightClosure=.75f,HandControlEnabled=true};
        var decoded=FeatherTeleop.Protobuf.ControlMessage.Parser.ParseFrom(Google.Protobuf.MessageExtensions.ToByteArray(msg));
        Check(decoded.LeftClosure==.25f&&decoded.RightClosure==.75f&&decoded.HandControlEnabled,"hand contract round trip");
        Debug.Log("QUEST_HAND_INPUT_PASSED "+checks+" checks; synthetic input, not live controller acceptance");
    }
    public static void TorsoAndDataProbe() {
        int checks=0;
        void Check(bool ok,string label){if(!ok)throw new Exception(label);checks++;}
        Check(QuestTeleop.GrabRejected("Grab exceeded calibrated workspace. Release and re-grab."),"workspace rejection cancels local grab");
        Check(QuestTeleop.GrabRejected("Grab identity expired. Release and re-grab."),"expired identity cancels local grab");
        Check(!QuestTeleop.GrabRejected("Feedback hold. Waiting for fresh feedback."),"feedback gap retains local grab");
        Check(!QuestTeleop.GrabRejected("Operator Stop"),"explicit Stop stays separate");
        Check(QuestTeleop.TorsoAxis(0,1)==1,"right index trigger raises");
        Check(QuestTeleop.TorsoAxis(1,0)==-1,"left index trigger lowers");
        Check(QuestTeleop.TorsoAxis(.8f,.8f)==0,"equal triggers cancel");
        Check(QuestTeleop.TorsoAxis(.1f,0)==0,"trigger dead zone");
        Check(QuestTeleop.TorsoAxis(float.NaN,1)==0,"nonfinite trigger holds");
        Check(!QuestTeleop.DataPathExpired(5,0,0,0),"startup grace");
        Check(!QuestTeleop.DataPathExpired(10,0,9,0),"fresh state prevents reconnect");
        Check(!QuestTeleop.DataPathExpired(10,0,0,9),"fresh clock prevents reconnect");
        Check(QuestTeleop.DataPathExpired(10,0,8,8),"two-second data silence reconnects");
        var msg=new FeatherTeleop.Protobuf.ControlMessage{TorsoLiftAxis=.7f};
        var decoded=FeatherTeleop.Protobuf.ControlMessage.Parser.ParseFrom(Google.Protobuf.MessageExtensions.ToByteArray(msg));
        Check(decoded.TorsoLiftAxis==.7f,"torso protobuf round trip");
        var json="{\"enabled\":false,\"reason\":\"bounded compressed feedback\"}";
        byte[] Zip(string value){using(var memory=new MemoryStream()) {using(var gzip=new System.IO.Compression.GZipStream(memory,System.IO.Compression.CompressionMode.Compress,true)) {var bytes=System.Text.Encoding.UTF8.GetBytes(value);gzip.Write(bytes,0,bytes.Length);}return memory.ToArray();}}
        var state=new FeatherTeleop.Protobuf.StateMessage{SimulationOnly=true,SimulationStatusGzip=Google.Protobuf.ByteString.CopyFrom(Zip(json))};
        Check(QuestTeleop.DecodeState(state)==json,"compressed state preserves values");
        state.SimulationStatusGzip=Google.Protobuf.ByteString.CopyFrom(Zip(new string('x',8193)));
        bool rejected=false;try{QuestTeleop.DecodeState(state);}catch(InvalidDataException){rejected=true;}
        Check(rejected,"compressed expansion bounded");
        state.SimulationStatusGzip=Google.Protobuf.ByteString.CopyFrom(new byte[]{1,2,3});rejected=false;
        try{QuestTeleop.DecodeState(state);}catch(InvalidDataException){rejected=true;}
        Check(rejected,"corrupt compressed state rejected");
        Debug.Log("QUEST_TORSO_DATA_PASSED "+checks+" checks; synthetic input, not hotspot acceptance");
    }
    public static void GainCalibrationProbe() {
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        int checks=0;void Require(bool ok,string why){checks++;if(!ok)throw new Exception("QUEST_GAIN_FAILED "+why);}
        var component=new GameObject("Scripted gain calibration").AddComponent<QuestTeleop>();component.connectAutomatically=false;
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        object Field(string name)=>typeof(QuestTeleop).GetField(name,flags).GetValue(component);
        void Set(string name,object value)=>typeof(QuestTeleop).GetField(name,flags).SetValue(component,value);
        typeof(QuestTeleop).GetMethod("Start",flags).Invoke(component,null);
        var scene=(NativeRobotScene)Field("nativeScene");var head=new TrackedPose{position=new float[3],rotation_xyzw=new[]{0f,0,0,1},tracked=true};
        var frame=new CameraFrame{frame_id=1,width=1280,height=800,view="robot",fovx_deg=104.9725f,fovy_deg=78.29885f,
            camera=new FrameCameraPose{position=new float[3],forward=new[]{1f,0,0},up=new[]{0f,0,1f}},
            left=new HandScreenBox{position=new[]{1.1f,.2f,-.15f},rotation_xyzw=new[]{0f,0,0,1}},
            right=new HandScreenBox{position=new[]{1.2f,-.2f,-.15f},rotation_xyzw=new[]{0f,0,0,1}}};
        var alignment=new SceneAlignment{head_origin=new float[3],robot_eye=new float[3],head_rotation_xyzw=new[]{0f,0,0,1},motion_scale=2,calibration_sequence=1};
        var marker=new GameObject("Expected calibration handle").transform;
        UnityEngine.InputSystem.InputSystem.RegisterLayout<UnityEngine.XR.Interaction.Toolkit.Inputs.Simulation.XRSimulatedController>();
        UnityEngine.InputSystem.InputSystem.RegisterLayout("{\"name\":\"GainProbeController\",\"extend\":\"XRSimulatedController\",\"controls\":[{\"name\":\"primary2DAxisClick\",\"aliases\":[\"thumbstickClicked\"]},{\"name\":\"primary2DAxis\",\"aliases\":[\"thumbstick\"]}]}");
        var leftDevice=(UnityEngine.XR.Interaction.Toolkit.Inputs.Simulation.XRSimulatedController)UnityEngine.InputSystem.InputSystem.AddDevice("GainProbeController");
        var rightDevice=(UnityEngine.XR.Interaction.Toolkit.Inputs.Simulation.XRSimulatedController)UnityEngine.InputSystem.InputSystem.AddDevice("GainProbeController");
        UnityEngine.InputSystem.InputSystem.SetDeviceUsage(leftDevice,"LeftHand");UnityEngine.InputSystem.InputSystem.SetDeviceUsage(rightDevice,"RightHand");
        var hmd=UnityEngine.InputSystem.InputSystem.AddDevice<UnityEngine.InputSystem.XR.XRHMD>();
        void Controller(UnityEngine.XR.Interaction.Toolkit.Inputs.Simulation.XRSimulatedController device,bool grip=false,bool tracked=true) {
            using(UnityEngine.InputSystem.LowLevel.StateEvent.From(device,out var e)) {
                device.devicePosition.WriteValueIntoEvent(new Vector3(.2f,1.2f,.5f),e);device.deviceRotation.WriteValueIntoEvent(Quaternion.identity,e);
                device.isTracked.WriteValueIntoEvent(tracked?1f:0,e);device.trackingState.WriteValueIntoEvent(tracked?3:0,e);
                device.gripButton.WriteValueIntoEvent(grip?1f:0,e);UnityEngine.InputSystem.LowLevel.InputState.Change(device,e);
            }
        }
        void Head() {using(UnityEngine.InputSystem.LowLevel.StateEvent.From(hmd,out var e)){
            hmd.centerEyePosition.WriteValueIntoEvent(Vector3.zero,e);hmd.centerEyeRotation.WriteValueIntoEvent(Quaternion.identity,e);
            hmd.isTracked.WriteValueIntoEvent(1f,e);hmd.trackingState.WriteValueIntoEvent(3,e);UnityEngine.InputSystem.LowLevel.InputState.Change(hmd,e);}}
        try {
            Require((float)Field("selectedGain")==2,"new app starts at gain two");
            Require(((InputAction)Field("gainToggle")).bindings[0].path=="<XRController>{LeftHand}/thumbstickClicked","L3 is gain calibration");
            Require(((InputAction)Field("leftSelect")).bindings[0].path=="<XRController>{LeftHand}/secondaryButton","Y preserves menu access");
            Require(Mathf.Abs(QuestTeleop.GainFromHeight(2,.1f)-2.4f)<1e-6f,"ten cm up raises gain by point four");
            Require(Mathf.Abs(QuestTeleop.GainFromHeight(2,-.1f)-1.6f)<1e-6f,"ten cm down reduces gain by point four");
            Require(QuestTeleop.GainFromHeight(2,100)==3&&QuestTeleop.GainFromHeight(2,-100)==.5f,"adjustment bounded");
            Require(QuestTeleop.GainFromHeight(float.NaN,float.NaN)==2,"invalid adjustment does not corrupt gain");
            Require(CameraLens.TryCreate(frame,out var lens),"calibrated camera rays");
            foreach(float gain in new[]{.5f,1,1.5f,2,2.5f,3}) {
                scene.ResetAlignment();Require(scene.ApplyCamera(frame,alignment,head,true,false,gain),"visual gain preview accepted");
                Require(alignment.motion_scale==2&&scene.Gain==gain,"preview never mutates accepted server alignment");
                foreach(var wrist in new[]{frame.left,frame.right}) {
                    scene.Place(marker,wrist.position,wrist.rotation_xyzw);
                    var expected=NativeRobotScene.Position(wrist.position)/gain;
                    Require(Vector3.Distance(marker.position,expected)<1e-6f,"both wrist handles use reciprocal visual gain");
                    var direction=marker.position.normalized;
                    Require(Vector3.Angle(direction,NativeRobotScene.Position(wrist.position).normalized)<.001f,"gain preserves captured image direction");
                    var p=scene.TargetPose(marker);Require(Vector3.Distance(NativeRobotScene.Position(p.position),NativeRobotScene.Position(wrist.position))<1e-6f,"visual/command mapping round trips without drift");
                    marker.position+=Vector3.right*.01f;
                    var moved=scene.TargetPose(marker);Require(Mathf.Abs(Vector3.Distance(NativeRobotScene.Position(moved.position),NativeRobotScene.Position(p.position))-.01f*gain)<1e-5f,"ten mm controller movement scales consistently");
                    Require(Quaternion.Angle(NativeRobotScene.Rotation(moved.rotation_xyzw),NativeRobotScene.Rotation(p.rotation_xyzw))<.001f,"translation gain does not scale wrist rotation");
                }
            }
            Require(!scene.ApplyCamera(frame,alignment,head,true,false,3.1f),"invalid preview fails closed");
            Require(scene.ApplyCamera(frame,alignment,head,true,false),"valid view restored");
            Controller(leftDevice);Controller(rightDevice);Head();Set("connected",true);
            var clock=(System.Diagnostics.Stopwatch)Field("timer");Set("lastAck",clock.Elapsed.TotalSeconds);
            var toggle=typeof(QuestTeleop).GetMethod("ToggleGainCalibration",flags);
            toggle.Invoke(component,null);Require((bool)Field("gainAdjusting"),"tracked idle L3 enters visual calibration");
            Require((float)Field("selectedGain")==2,"preview does not change transmitted gain");
            Set("sampleLeft",head);Set("sampleRight",head);Set("sampleHead",head);Set("sampleAllowed",true);Set("originChanged",false);
            Set("cameraStick",Vector2.one);Set("baseStick",Vector2.one);Set("nextSample",0d);
            typeof(QuestTeleop).GetMethod("LateUpdate",flags).Invoke(component,null);
            var packet=(PosePacket)Field("outgoing");
            Require(packet.camera_yaw_axis==0&&packet.camera_pitch_axis==0&&packet.base_forward_axis==0&&packet.base_turn_axis==0,"late menu entry atomically suppresses head/base commands");
            Require(!packet.left.clutch&&!packet.right.clutch&&packet.motion_scale==2,"preview sends no arm permission or draft gain");
            Set("gainDraft",2.4f);Set("lastAck",clock.Elapsed.TotalSeconds);toggle.Invoke(component,null);
            Require(!(bool)Field("gainAdjusting")&&Mathf.Abs((float)Field("selectedGain")-2.4f)<1e-6f,"second L3 applies preview");
            Require((bool)Field("originChanged"),"commit requires calibration acknowledgement before motion");
            Set("selectedGain",2f);Controller(leftDevice,true);toggle.Invoke(component,null);
            Require(!(bool)Field("gainAdjusting"),"pressed side grip prevents calibration");
            Controller(leftDevice,false,false);toggle.Invoke(component,null);Require(!(bool)Field("gainAdjusting"),"tracking loss prevents calibration");
            Controller(leftDevice);Set("lastAck",clock.Elapsed.TotalSeconds-1);toggle.Invoke(component,null);Require(!(bool)Field("gainAdjusting"),"stale feedback prevents calibration");
            Set("gainAdjusting",true);Set("gainDraft",3f);typeof(QuestTeleop).GetMethod("CancelGainCalibration",flags).Invoke(component,null);
            Require(!(bool)Field("gainAdjusting")&&(float)Field("gainDraft")==2,"cancellation preserves committed gain");
            Set("gainAdjusting",true);typeof(QuestTeleop).GetMethod("QueueAction",flags).Invoke(component,new object[]{"stop"});
            Require(!(bool)Field("gainAdjusting")&&(bool)Field("localStopLatched"),"Stop cancels preview and remains latched");
            Set("gainAdjusting",true);Set("gainDraft",3f);
            typeof(QuestTeleop).GetMethod("TrackingOriginUpdated",flags).Invoke(component,new object[]{null});
            Require(!(bool)Field("gainAdjusting")&&(float)Field("gainDraft")==2,"tracking origin reset cancels old-space adjustment");
            Debug.Log("QUEST_GAIN_CHECKS_PASSED "+checks+" visual/command reciprocal mapping, preview isolation, rotation, bounds, cancel/Stop; Editor only");
        } finally {
            UnityEngine.InputSystem.InputSystem.RemoveDevice(leftDevice);UnityEngine.InputSystem.InputSystem.RemoveDevice(rightDevice);UnityEngine.InputSystem.InputSystem.RemoveDevice(hmd);
            UnityEngine.Object.DestroyImmediate(marker.gameObject);UnityEngine.Object.DestroyImmediate(component.gameObject);
        }
    }
    public static void RenderPhaseProbe() {
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        int checks=0;void Require(bool ok,string why){checks++;if(!ok)throw new Exception("QUEST_RENDER_PHASE_FAILED "+why);}
        var component=new GameObject("Synthetic render phase").AddComponent<QuestTeleop>();component.connectAutomatically=false;
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        object Field(string name)=>typeof(QuestTeleop).GetField(name,flags).GetValue(component);
        void Set(string name,object value)=>typeof(QuestTeleop).GetField(name,flags).SetValue(component,value);
        typeof(QuestTeleop).GetMethod("Start",flags).Invoke(component,null);
        var render=(Action)typeof(QuestTeleop).GetMethod("BeforeRender",flags).CreateDelegate(typeof(Action),component);
        var hmd=UnityEngine.InputSystem.InputSystem.AddDevice<UnityEngine.InputSystem.XR.XRHMD>();
        void Head(Vector3 p,Quaternion q,bool tracked=true,int state=3) {
            using(UnityEngine.InputSystem.LowLevel.StateEvent.From(hmd,out var inputEvent)) {
                hmd.centerEyePosition.WriteValueIntoEvent(p,inputEvent);
                hmd.centerEyeRotation.WriteValueIntoEvent(q,inputEvent);
                hmd.isTracked.WriteValueIntoEvent(tracked?1f:0f,inputEvent);
                hmd.trackingState.WriteValueIntoEvent(state,inputEvent);
                UnityEngine.InputSystem.LowLevel.InputState.Change(hmd,inputEvent);
            }
        }
        var frame=new CameraFrame{frame_id=100,width=1280,height=800,view="robot",fovx_deg=104.9725f,fovy_deg=78.29885f,
            camera=new FrameCameraPose{position=new float[3],forward=new[]{1f,0,0},up=new[]{0f,0,1f}},
            left=new HandScreenBox{position=new[]{1.1f,.2f,-.15f},rotation_xyzw=new[]{0f,0,0,1},visible=true},
            right=new HandScreenBox{position=new[]{1.2f,-.2f,-.15f},rotation_xyzw=new[]{0f,0,0,1},visible=true}};
        var alignment=new SceneAlignment{head_origin=new float[3],head_rotation_xyzw=new[]{0f,0,0,1},motion_scale=1,calibration_sequence=100};
        var status=new ServerStatus{alignment=alignment,calibrated=true,camera_control="head"};
        Set("displayCameraFrame",frame);Set("status",status);
        var scene=(NativeRobotScene)Field("nativeScene");var image=(Transform)Field("cameraImage");
        var camera=(Camera)Field("cameraView");var left=(WristGrabTarget)Field("leftTarget");var right=(WristGrabTarget)Field("rightTarget");
        var lm=(Transform)Field("leftMarker");var rm=(Transform)Field("rightMarker");
        var wrists=new[]{new WristStatus{position=frame.left.position,rotation_xyzw=frame.left.rotation_xyzw},new WristStatus{position=frame.right.position,rotation_xyzw=frame.right.rotation_xyzw}};
        var expected=new GameObject("Expected late wrist").transform;
        var initial=new TrackedPose{position=new float[3],rotation_xyzw=new[]{0f,0,0,1},tracked=true};
        double maxWristError=0;int samples=0;
        try {
            foreach(float gain in new[]{.5f,.75f,1f,1.5f,2f,3f})foreach(bool monitor in new[]{false,true})foreach(var delta in new[]{new Vector3(.005f,0,0),new Vector3(0,.02f,0),new Vector3(0,0,-.06f)}) {
                alignment.motion_scale=gain;scene.ResetAlignment();Head(Vector3.zero,Quaternion.identity);
                Require(scene.ApplyCamera(frame,alignment,initial,true,true),"initial captured frame accepted");scene.PlaceImage(image);
                scene.Place(lm,wrists[0].position,wrists[0].rotation_xyzw);scene.Place(rm,wrists[1].position,wrists[1].rotation_xyzw);
                left.Step(scene,wrists[0],lm,true,false,true,wrists[0]);right.Step(scene,wrists[1],rm,true,false,true,wrists[1]);
                var localSample=new TrackedPose{position=new float[3],rotation_xyzw=new[]{0f,0,0,1},tracked=true};Set("sampleHead",localSample);
                var outgoing=Field("outgoing");long sequence=(long)Field("sequence");int actions=((System.Collections.Generic.Queue<string>)Field("actions")).Count;
                var rotation=Quaternion.Euler(8,-12,5);Head(delta,rotation);render();
                Require(Vector3.Distance(camera.transform.position,delta)<1e-6f&&Quaternion.Angle(camera.transform.rotation,rotation)<.05f,
                    $"late head input reaches display: p={camera.transform.position} expected={delta} angle={Quaternion.Angle(camera.transform.rotation,rotation)} tracked={((UnityEngine.InputSystem.InputAction)Field("ht")).ReadValue<float>()} state={((UnityEngine.InputSystem.InputAction)Field("hs")).ReadValue<int>()}");
                Require(ReferenceEquals(Field("sampleHead"),localSample)&&ReferenceEquals(Field("outgoing"),outgoing)&&(long)Field("sequence")==sequence&&((System.Collections.Generic.Queue<string>)Field("actions")).Count==actions,"render phase does not sample or send robot commands");
                for(int side=0;side<2;side++) {
                    scene.Place(expected,wrists[side].position,wrists[side].rotation_xyzw);
                    maxWristError=Math.Max(maxWristError,Vector3.Distance(expected.position,(side==0?left:right).transform.position));samples++;
                }
                Require(!left.Held&&!right.Held,"late render cannot acquire a grip");
            }
            if(Environment.GetEnvironmentVariable("QUEST_REQUIRE_LATE_WRISTS")=="1")Require(maxWristError<1e-6,"both captured wrist cubes stay registered across late head changes");
            alignment.motion_scale=1;Head(Vector3.zero,Quaternion.identity);render();
            scene.Place(lm,wrists[0].position,wrists[0].rotation_xyzw);left.Step(scene,wrists[0],lm,true,false,true,wrists[0]);Physics.SyncTransforms();left.Step(scene,wrists[0],lm,true,true,true,wrists[0]);
            var direct=lm.GetComponent<UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor>();
            var manager=UnityEngine.Object.FindFirstObjectByType<UnityEngine.XR.Interaction.Toolkit.XRInteractionManager>();
            typeof(UnityEngine.XR.Interaction.Toolkit.Interactables.XRGrabInteractable).GetMethod("Awake",flags).Invoke(left,null);
            typeof(UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor).GetMethod("Awake",flags).Invoke(direct,null);
            left.interactionManager=manager;direct.interactionManager=manager;
            manager.RegisterInteractable((UnityEngine.XR.Interaction.Toolkit.Interactables.IXRInteractable)left);
            manager.RegisterInteractor((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRInteractor)direct);
            Require(left.Armed&&left.Near,$"fixture can acquire matching wrist: armed={left.Armed} near={left.Near}");
            manager.SelectEnter((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left);
            left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
            Require(left.Held&&left.CanMove,"explicit fixture grab accepted before late rendering");
            var heldPosition=left.transform.position;var heldGoal=left.Goal(scene);
            Head(new Vector3(.02f,.03f,-.04f),Quaternion.Euler(15,20,5));render();var afterGoal=left.Goal(scene);
            Require(left.Held&&left.CanMove&&Vector3.Distance(left.transform.position,heldPosition)<1e-6,"late head refresh preserves held local attachment");
            Require(Vector3.Distance(NativeRobotScene.TrackingPosition(heldGoal.position),NativeRobotScene.TrackingPosition(afterGoal.position))<1e-6&&Quaternion.Angle(NativeRobotScene.Rotation(heldGoal.rotation_xyzw),NativeRobotScene.Rotation(afterGoal.rotation_xyzw))<.05f,"late feedback placement cannot rebase or move a robot target");
            Require(typeof(WristGrabTarget).GetField("cameraProxy",flags)==null,"measured-wrist marker removed while feedback remains");
            manager.SelectExit((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left);left.ResetSelection();
            int beforeRecovery=checks;
            int combinedCases=RenderRecoveryChecks(scene,left,right,lm,rm,wrists,expected,manager,
                (p,q)=>Head(p,q),render,Require);
            int combinedChecks=checks-beforeRecovery;
            Head(Vector3.zero,Quaternion.identity);render();
            var before=camera.transform.localToWorldMatrix;
            Head(Vector3.one,Quaternion.Euler(30,30,30),false);render();Require(camera.transform.localToWorldMatrix==before,"untracked head cannot refresh pose");
            Head(Vector3.one,Quaternion.Euler(30,30,30),true,1);render();Require(camera.transform.localToWorldMatrix==before,"partial head tracking cannot refresh pose");
            Head(Vector3.one,Quaternion.Euler(30,30,30));Set("focused",false);render();Require(camera.transform.localToWorldMatrix==before,"focus loss blocks late pose");Set("focused",true);
            Set("paused",true);render();Require(camera.transform.localToWorldMatrix==before,"pause blocks late pose");Set("paused",false);Head(Vector3.zero,Quaternion.identity);
            Head(new Vector3(.001f,0,0),Quaternion.identity);render();
            Require(Vector3.Distance(camera.transform.position,new Vector3(.001f,0,0))<1e-6f,"tracking restored before measured render callback");
            Require(((UnityEngine.InputSystem.InputAction)Field("ht")).ReadValue<float>()>.5f&&((UnityEngine.InputSystem.InputAction)Field("hs")).ReadValue<int>()==3,"benchmark runs the tracked path");
            for(int i=0;i<100;i++)render();
            var microseconds=new double[2000];long allocation=GC.GetAllocatedBytesForCurrentThread();
            for(int i=0;i<microseconds.Length;i++){long start=System.Diagnostics.Stopwatch.GetTimestamp();render();microseconds[i]=(System.Diagnostics.Stopwatch.GetTimestamp()-start)*1e6/System.Diagnostics.Stopwatch.Frequency;}
            allocation=GC.GetAllocatedBytesForCurrentThread()-allocation;Array.Sort(microseconds);
            string directory=Environment.GetEnvironmentVariable("QUEST_RENDER_PROBE_OUTPUT");if(string.IsNullOrWhiteSpace(directory))directory=Path.GetFullPath("../../runtime/render14-before/baseline");Directory.CreateDirectory(directory);
            RenderRegistrationPreview(component,frame,directory);
            File.WriteAllText(Path.Combine(directory,"combined-recovery.json"),"{\"scope\":\"Scripted Unity XR selection and late HMD input, no robot/network/physical acceptance\",\"cases\":"+combinedCases+",\"checks\":"+combinedChecks+",\"passed\":true}");
            File.WriteAllText(Path.Combine(directory,"render-phase.json"),"{\"scope\":\"Mac Unity Editor scripted XR state, not native Quest or physical comfort\",\"checks\":"+checks+",\"wrist_samples\":"+samples+",\"max_wrist_registration_error_m\":"+maxWristError.ToString("R",System.Globalization.CultureInfo.InvariantCulture)+",\"render_callback_us\":{\"p50\":"+microseconds[1000].ToString("R",System.Globalization.CultureInfo.InvariantCulture)+",\"p95\":"+microseconds[1900].ToString("R",System.Globalization.CultureInfo.InvariantCulture)+",\"p99\":"+microseconds[1980].ToString("R",System.Globalization.CultureInfo.InvariantCulture)+"},\"allocated_bytes_per_callback\":"+(allocation/2000d).ToString("R",System.Globalization.CultureInfo.InvariantCulture)+"}");
            Debug.Log("QUEST_RENDER_PHASE_CHECKS_PASSED "+checks+" scripted head/visual-only gating; measured wrist error="+maxWristError+"; offline only");
        } finally {
            UnityEngine.InputSystem.InputSystem.RemoveDevice(hmd);UnityEngine.Object.DestroyImmediate(expected.gameObject);UnityEngine.Object.DestroyImmediate(component.gameObject);
        }
    }
    static int RenderRecoveryChecks(NativeRobotScene scene,WristGrabTarget left,WristGrabTarget right,
        Transform lm,Transform rm,WristStatus[] wrists,Transform expected,
        UnityEngine.XR.Interaction.Toolkit.XRInteractionManager manager,
        Action<Vector3,Quaternion> head,Action render,Action<bool,string> require) {
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        var directRight=rm.GetComponent<UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor>();
        typeof(UnityEngine.XR.Interaction.Toolkit.Interactables.XRGrabInteractable).GetMethod("Awake",flags).Invoke(right,null);
        typeof(UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor).GetMethod("Awake",flags).Invoke(directRight,null);
        right.interactionManager=manager;directRight.interactionManager=manager;
        manager.RegisterInteractable((UnityEngine.XR.Interaction.Toolkit.Interactables.IXRInteractable)right);
        manager.RegisterInteractor((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRInteractor)directRight);
        int cases=0;
        foreach(bool monitor in new[]{false,true})foreach(int side in new[]{0,1})foreach(double gap in new[]{.05,.1,.25,.5,1.99,1.999,2d,2.1}) {
            var handle=side==0?left:right;var marker=side==0?lm:rm;var wrist=wrists[side];
            var direct=marker.GetComponent<UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor>();
            handle.ResetSelection();head(Vector3.zero,Quaternion.identity);render();
            scene.Place(marker,wrist.position,wrist.rotation_xyzw);
            handle.Step(scene,wrist,marker,true,false,true,wrist);Physics.SyncTransforms();
            handle.Step(scene,wrist,marker,true,true,true,wrist);
            manager.SelectEnter((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,handle);
            handle.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
            require(handle.Held&&handle.CanMove,"combined fixture acquires each hand/view");
            double began=1000+cases*10;
            require(!handle.Step(scene,wrist,marker,true,true,false,wrist,true,began)&&handle.Held&&handle.Recovering,"combined gap retains selection without motion");
            marker.position+=new Vector3(.12f,-.07f,.09f);marker.rotation=Quaternion.AngleAxis(60,Vector3.forward)*marker.rotation;
            handle.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
            var attached=handle.transform.position;var intentBefore=handle.Goal(scene);
            head(new Vector3(.02f,.05f,-.03f),Quaternion.Euler(12,-18,8));render();var intentAfter=handle.Goal(scene);
            require(handle.Held&&!handle.CanMove&&Vector3.Distance(handle.transform.position,attached)<1e-6,"late head render preserves a suspended attached cube");
            require(Vector3.Distance(NativeRobotScene.Position(intentBefore.position),NativeRobotScene.Position(intentAfter.position))<1e-6&&
                Quaternion.Angle(NativeRobotScene.Rotation(intentBefore.rotation_xyzw),NativeRobotScene.Rotation(intentAfter.rotation_xyzw))<.05f,"late rendering cannot alter suspended intent");
            var measured=new WristStatus{position=new[]{wrist.position[0]+.002f,wrist.position[1],wrist.position[2]},rotation_xyzw=new[]{.04361939f,0,0,.9990482f}};
            bool moving=handle.Step(scene,wrist,marker,true,true,true,measured,true,began+gap);
            if(gap<2) {
                require(moving&&handle.Held&&!handle.Recovering,"fresh feedback below two seconds resumes held selection");
                var goal=handle.Goal(scene);
                require(Vector3.Distance(NativeRobotScene.Position(goal.position),NativeRobotScene.Position(intentAfter.position))<1e-5,"late-head recovery retains accumulated controller translation");
                require(Quaternion.Angle(NativeRobotScene.Rotation(goal.rotation_xyzw),NativeRobotScene.Rotation(intentAfter.rotation_xyzw))<.01f,"late-head recovery retains accumulated controller roll");
            } else {
                require(!moving&&!handle.Held&&handle.NeedsRegrab,"two-second boundary expires under late head movement");
                scene.Place(expected,wrist.position,wrist.rotation_xyzw);
                require(Vector3.Distance(handle.transform.position,expected.position)<1e-5,"expired cube returns to captured wrist");
                marker.position+=new Vector3(.2f,-.1f,.1f);handle.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
                head(new Vector3(-.03f,.06f,.02f),Quaternion.Euler(-8,23,-5));render();
                scene.Place(expected,wrist.position,wrist.rotation_xyzw);
                require(!handle.Held&&!handle.CanMove&&Vector3.Distance(handle.transform.position,expected.position)<1e-5,"expired cube follows captured camera registration instead of controller");
                require(!handle.Step(scene,wrist,marker,true,true,true,measured,true,began+gap+.1)&&handle.NeedsRegrab,"held button cannot reacquire an expired cube");
            }
            if(handle.Held)manager.SelectExit((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,handle);
            handle.ResetSelection();cases++;
        }
        head(Vector3.zero,Quaternion.identity);render();
        return cases;
    }
    static void RenderRegistrationPreview(QuestTeleop component,CameraFrame frame,string directory) {
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        object Field(string name)=>typeof(QuestTeleop).GetField(name,flags).GetValue(component);
        var camera=(Camera)Field("cameraView");var image=(Transform)Field("cameraImage");var scene=(NativeRobotScene)Field("nativeScene");
        var left=(WristGrabTarget)Field("leftTarget");var right=(WristGrabTarget)Field("rightTarget");
        CameraLens.TryCreate(frame,out var lens);var photo=new Texture2D(640,400,TextureFormat.RGB24,false);
        for(int y=0;y<400;y++)for(int x=0;x<640;x++)photo.SetPixel(x,y,x%40<2||y%40<2?new Color(.22f,.28f,.32f):new Color(.07f,.12f,.16f));
        foreach(var hand in new[]{frame.left,frame.right}) {
            var uv=lens.ImageUv(NativeRobotScene.Position(hand.position));int cx=(int)(uv.x*640),cy=(int)((1-uv.y)*400);
            for(int y=-8;y<=8;y++)for(int x=-8;x<=8;x++)if(Mathf.Abs(x)<2||Mathf.Abs(y)<2)photo.SetPixel(cx+x,cy+y,Color.white);
        }
        photo.Apply();var surface=(ImmersiveCameraView)Field("immersiveView");surface.SetCurved(true);surface.SetLens(lens,1.6f);surface.SetTexture(photo);
        var head=new TrackedPose{position=new[]{0f,.06f,0},rotation_xyzw=new[]{0f,0,0,1},tracked=true};
        var alignment=new SceneAlignment{head_origin=new float[3],head_rotation_xyzw=new[]{0f,0,0,1},motion_scale=1,calibration_sequence=500};
        scene.ResetAlignment();scene.ApplyCamera(frame,alignment,head,true,true);scene.PlaceImage(image);
        scene.Place(left.transform,frame.left.position,frame.left.rotation_xyzw);scene.Place(right.transform,frame.right.position,frame.right.rotation_xyzw);
        camera.transform.SetPositionAndRotation(new Vector3(0,.06f,0),Quaternion.identity);camera.stereoTargetEye=StereoTargetEyeMask.None;camera.fieldOfView=90;
        foreach(var renderer in UnityEngine.Object.FindObjectsByType<Renderer>(FindObjectsSortMode.None))
            renderer.enabled=renderer==left.GetComponent<Renderer>()||renderer==right.GetComponent<Renderer>()||renderer==surface.GetComponent<Renderer>();
        ((Transform)Field("panel")).gameObject.SetActive(false);((Transform)Field("leftMarker")).gameObject.SetActive(false);((Transform)Field("rightMarker")).gameObject.SetActive(false);
        var stamp=new GameObject("Synthetic phase label",typeof(Canvas));stamp.GetComponent<Canvas>().renderMode=RenderMode.ScreenSpaceCamera;stamp.GetComponent<Canvas>().worldCamera=camera;stamp.GetComponent<Canvas>().planeDistance=.1f;
        var label=new GameObject("Label",typeof(RectTransform),typeof(UnityEngine.UI.Text));label.transform.SetParent(stamp.transform,false);
        var rect=label.GetComponent<RectTransform>();rect.anchorMin=rect.anchorMax=new Vector2(.5f,1);rect.anchoredPosition=new Vector2(0,-30);rect.sizeDelta=new Vector2(1000,50);
        var text=label.GetComponent<UnityEngine.UI.Text>();text.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");text.fontSize=20;text.alignment=TextAnchor.MiddleCenter;text.color=Color.white;
        var target=new RenderTexture(1000,700,24);camera.targetTexture=target;
        try {
            for(int phase=0;phase<2;phase++) {
                text.text=phase==0?"SYNTHETIC PRIOR-PHASE RINGS / NO ROBOT CONNECTION":"SYNTHETIC REGISTERED RINGS / NO ROBOT CONNECTION";
                if(phase==0){left.transform.position-=new Vector3(0,.06f,0);right.transform.position-=new Vector3(0,.06f,0);}
                else{scene.Place(left.transform,frame.left.position,frame.left.rotation_xyzw);scene.Place(right.transform,frame.right.position,frame.right.rotation_xyzw);}
                Canvas.ForceUpdateCanvases();camera.Render();RenderTexture.active=target;
                var picture=new Texture2D(1000,700,TextureFormat.RGB24,false);picture.ReadPixels(new Rect(0,0,1000,700),0,0);picture.Apply();
                File.WriteAllBytes(Path.Combine(directory,phase==0?"phase-before.png":"phase-after.png"),picture.EncodeToPNG());UnityEngine.Object.DestroyImmediate(picture);
            }
        } finally {camera.targetTexture=null;RenderTexture.active=null;UnityEngine.Object.DestroyImmediate(target);UnityEngine.Object.DestroyImmediate(stamp);UnityEngine.Object.DestroyImmediate(photo);}
    }
    public static void EmbeddedMetadataProbe() {
        int checks=0;void Require(bool ok,string why){checks++;if(!ok)throw new Exception("QUEST_EMBEDDED_METADATA_FAILED "+why);}
        var component=new GameObject("Offline embedded-only receive").AddComponent<QuestTeleop>();component.connectAutomatically=false;
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        var frames=(System.Collections.Concurrent.ConcurrentDictionary<long,CameraFrame>)typeof(QuestTeleop).GetField("cameraFrames",flags).GetValue(component);
        var ids=(System.Collections.Concurrent.ConcurrentDictionary<LiveKit.Proto.VideoBufferInfo,long>)typeof(QuestTeleop).GetField("decodedFrames",flags).GetValue(component);
        var receive=typeof(QuestTeleop).GetMethod("ReceiveVideoFrame",flags);
        var wire=File.ReadAllBytes(Path.GetFullPath("../../docs/evidence/camera-metadata-wire.bin"));
        var info=new LiveKit.Proto.VideoBufferInfo{Width=960,Height=600,DataPtr=123};
        Require(frames.Count==0,"no separate robot.camera packet or cached pose");
        receive.Invoke(component,new object[]{new LiveKit.VideoFrame(info,1,(LiveKit.Proto.VideoRotation)0,new LiveKit.Proto.FrameMetadata{FrameId=3,UserTimestamp=120000000,UserData=Google.Protobuf.ByteString.CopyFrom(wire)})});
        Require(frames.Count==1&&frames[3].capture_time_s==120&&frames[3].left.position[0]==1,"actual receive method derives capture and wrist pose from embedded bytes alone");
        Require(ids[info]==3,"decoded buffer identity matches embedded frame");
        Require(CameraLens.TryCreate(frames[3],out var lens)&&frames[3].width==1280&&info.Width==960,"calibration retains source raster when encoded resolution changes");
        receive.Invoke(component,new object[]{new LiveKit.VideoFrame(info.Clone(),2,(LiveKit.Proto.VideoRotation)0,new LiveKit.Proto.FrameMetadata{FrameId=4,UserData=Google.Protobuf.ByteString.CopyFrom(wire)})});
        Require(!frames.ContainsKey(4),"mismatched embedded capture cannot register new pixels");
        UnityEngine.Object.DestroyImmediate(component.gameObject);
        Debug.Log("QUEST_EMBEDDED_METADATA_CHECKS_PASSED "+checks+" actual Unity receive method, no data-channel camera packet; managed-only offline");
    }
    public static void MediaStatsProbe() {
        int checks=0;void Require(bool ok,string why){checks++;if(!ok)throw new Exception("QUEST_MEDIA_STATS_CHECK_FAILED "+why);}
        var inbound=new LiveKit.Proto.InboundRtpStreamStats{FramesDecoded=100,FramesDropped=0,FramesReceived=102,FrameWidth=960,FrameHeight=600,TotalDecodeTime=.1,JitterBufferDelay=3.5,JitterBufferEmittedCount=100,
            TotalAssemblyTime=double.NaN,DecoderImplementation="TestDecoder",TrackIdentifier="private-address-and-token-placeholder"};
        var row=new LiveKit.Proto.RtcStats{InboundRtp=new LiveKit.Proto.RtcStats.Types.InboundRtp{Inbound=inbound,
            Stream=new LiveKit.Proto.RtpStreamStats{Kind="video",Ssrc=101,TransportId="private-address-and-token-placeholder"},
            Received=new LiveKit.Proto.ReceivedRtpStreamStats{PacketsReceived=120,PacketsLost=-2,Jitter=.008}}};
        var copied=MediaStats.Copy(new[]{row},4,21,3,.25).Single();
        Require(copied.frames_decoded==100&&copied.frames_dropped==0&&copied.generation==4&&copied.ssrc==101,"actual SDK video counters copied");
        Require(copied.frame_width==960&&copied.frame_height==600,"actual received dimensions recorded separately from source calibration");
        Require(copied.jitter_emitted==100&&copied.jitter_buffer_s==3.5&&copied.decode_s==.1,"cumulative seconds and denominators preserved");
        Require(copied.processing_s==-1&&copied.assembly_s==-1&&copied.freezes==-1,"missing and nonfinite counters remain unknown");
        Require(copied.packets_lost_known&&copied.packets_lost==-2,"signed RTP loss counter is not falsely clamped");
        Require(!JsonUtility.ToJson(copied).Contains("private-address"),"addresses, IDs and unapproved SDK fields excluded");
        inbound.FramesDecoded=999;Require(copied.frames_decoded==100,"snapshot retains no mutable protobuf object");
        var audio=row.Clone();audio.InboundRtp.Stream.Kind="audio";
        Require(!MediaStats.Copy(new[]{audio,new LiveKit.Proto.RtcStats()},1,0,0,0).Any(),"audio and unrelated stats ignored");
        Require(MediaStats.Copy(Enumerable.Repeat(row,32).ToArray(),1,0,0,0).Count()==8,"video rows bounded");
        Require(!MediaStats.Copy(null,1,0,0,0).Any(),"null stats safely ignored");
        var unknown=row.Clone();unknown.InboundRtp.Stream.ClearSsrc();unknown.InboundRtp.Inbound.BytesReceived=ulong.MaxValue;
        Require(MediaStats.Copy(new[]{unknown},1,0,0,0).Single().ssrc==-1&&MediaStats.Copy(new[]{unknown},1,0,0,0).Single().bytes_received==-1,"missing identity and counter overflow unknown");
        string dir=Path.GetFullPath("../../runtime/stats12-before/media-probe-"+Guid.NewGuid().ToString("N"));
        var trace=new TeleopTrace(dir);trace.RecordMedia(copied);copied.frames_decoded=555;
        bool current=true,available=true,ready=false;double clock=0;int requests=0,results=0;
        MediaStats.Query Request(){requests++;return new MediaStats.Query{Ready=()=>ready,Failed=()=>false,Results=()=>{results++;return new[]{row};}};}
        var poll=MediaStats.Poll(Request,()=>current,()=>available,()=>clock,()=>21,7,trace);
        Require(poll.MoveNext()&&requests==0,"first SDK poll is paced and asynchronous");
        Require(poll.MoveNext()&&requests==1&&results==0,"one pending request does not block coroutine or read unfinished results");
        current=false;ready=true;Require(!poll.MoveNext()&&results==0,"retirement rejects a late completed response");
        current=true;ready=false;requests=0;clock=0;
        poll=MediaStats.Poll(Request,()=>current,()=>available,()=>clock,()=>21,8,trace);poll.MoveNext();poll.MoveNext();clock=3.01;
        Require(!poll.MoveNext()&&requests==1&&results==0,"timeout stops polling without creating pending-request backlog");
        requests=0;current=true;ready=true;available=false;
        poll=MediaStats.Poll(Request,()=>current,()=>available,()=>clock,()=>21,9,trace);poll.MoveNext();poll.MoveNext();
        Require(requests==0,"paused/unavailable transport never queried");current=false;poll.MoveNext();
        current=true;available=true;requests=results=0;
        poll=MediaStats.Poll(Request,()=>current,()=>available,()=>clock,()=>21,10,trace);poll.MoveNext();poll.MoveNext();
        Require(requests==1&&results==1,"ready current response recorded");current=false;poll.MoveNext();
        trace.Dispose();Require(trace.Completion.Wait(5000)&&!trace.Faulted,"background media writer drains");
        string log=File.ReadAllText(Directory.GetFiles(dir,"*.csv")[0]);
        Require(log.Contains("frames_decoded\"\":100")&&!log.Contains("frames_decoded\"\":555"),"enqueued media values immutable despite caller mutation");
        Require(!log.Contains("private-address")&&!log.Contains("\"\"generation\"\":7"),"late reply and private SDK data not written");
        Debug.Log("QUEST_MEDIA_STATS_CHECKS_PASSED "+checks+" whitelist, unknown counters, value copies, retirement, timeout and async pacing; offline only");
    }
    public static void CatchupStereoPreview() {
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        string directory=Environment.GetEnvironmentVariable("QUEST_STEREO_OUTPUT");Directory.CreateDirectory(directory);
        var photo=new Texture2D(2,2);photo.LoadImage(File.ReadAllBytes(Environment.GetEnvironmentVariable("QUEST_PREVIEW_IMAGE")));
        var surface=new GameObject("Camera comparison").AddComponent<ImmersiveCameraView>();
        CameraLens.TryCreate(new CameraFrame{width=1280,height=800,fovx_deg=104.9725f,fovy_deg=78.29885f},out var lens);
        surface.SetLens(lens);surface.SetTexture(photo);
        var light=new GameObject("Bezel light").AddComponent<Light>();light.type=LightType.Directional;light.transform.rotation=Quaternion.Euler(50,20,0);
        RenderSettings.ambientMode=UnityEngine.Rendering.AmbientMode.Flat;RenderSettings.ambientLight=Color.gray;
        var camera=new GameObject("Synthetic eye").AddComponent<Camera>();camera.fieldOfView=90;camera.backgroundColor=new Color(.015f,.02f,.025f);camera.clearFlags=CameraClearFlags.SolidColor;
        var render=new RenderTexture(1000,1000,24);camera.targetTexture=render;var image=new Texture2D(1000,1000,TextureFormat.RGB24,false);
        foreach(bool curved in new[]{false,true})foreach(float yaw in new[]{0f,35f})foreach(int eye in new[]{-1,1}) {
            surface.SetCurved(curved);camera.transform.rotation=Quaternion.Euler(0,yaw,0);camera.transform.position=camera.transform.rotation*new Vector3(eye*.0315f,0,0);
            camera.Render();RenderTexture.active=render;image.ReadPixels(new Rect(0,0,1000,1000),0,0);image.Apply();
            File.WriteAllBytes(Path.Combine(directory,$"{(curved?"curved":"flat")}-yaw{yaw}-{(eye<0?"left":"right")}.png"),image.EncodeToPNG());
        }
        RenderTexture.active=null;camera.targetTexture=null;
        UnityEngine.Object.DestroyImmediate(image);UnityEngine.Object.DestroyImmediate(render);UnityEngine.Object.DestroyImmediate(camera.gameObject);
        UnityEngine.Object.DestroyImmediate(surface.gameObject);UnityEngine.Object.DestroyImmediate(photo);UnityEngine.Object.DestroyImmediate(light.gameObject);
        Debug.Log("QUEST_STEREO_PREVIEW_PASSED nominal63mm IPD, centre/35degree head rotation, calibrated surface geometry; not headset acceptance");
    }
    public static void CurvaturePreview() {
        var root=Path.GetFullPath("../../runtime/curved11-before");Directory.CreateDirectory(root);
        var surface=new GameObject("Offline cylindrical surface").AddComponent<ImmersiveCameraView>();
        CameraLens.TryCreate(new CameraFrame{width=1920,height=1200,fovx_deg=104.9725f,fovy_deg=78.29885f},out var lens);
        var texture=new Texture2D(320,200,TextureFormat.RGB24,false);
        for(int y=0;y<200;y++)for(int x=0;x<320;x++)texture.SetPixel(x,y,x%32<2||y%20<2?Color.white:new Color(.1f+x/640f,.2f+y/400f,.35f));
        texture.Apply();surface.SetLens(lens);surface.SetTexture(texture);
        var go=new GameObject("Offline side camera");var camera=go.AddComponent<Camera>();camera.backgroundColor=new Color(.025f,.035f,.055f);camera.clearFlags=CameraClearFlags.SolidColor;
        camera.fieldOfView=65;camera.nearClipPlane=.05f;camera.farClipPlane=50;
        var render=new RenderTexture(1200,1000,24);camera.targetTexture=render;var picture=new Texture2D(1200,1000,TextureFormat.RGB24,false);
        var canvas=new GameObject("Offline label",typeof(Canvas));var hud=canvas.GetComponent<Canvas>();hud.renderMode=RenderMode.ScreenSpaceCamera;hud.worldCamera=camera;hud.planeDistance=.1f;
        var text=new GameObject("Preview label",typeof(RectTransform),typeof(UnityEngine.UI.Text));text.transform.SetParent(canvas.transform,false);
        var rect=text.GetComponent<RectTransform>();rect.anchorMin=new Vector2(0,.9f);rect.anchorMax=Vector2.one;rect.offsetMin=rect.offsetMax=Vector2.zero;
        var label=text.GetComponent<UnityEngine.UI.Text>();label.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");label.fontSize=24;label.alignment=TextAnchor.MiddleCenter;label.color=Color.white;
        foreach(bool curved in new[]{true,false}) {
            surface.SetCurved(curved);camera.transform.position=new Vector3(2.5f,1f,-1.5f);camera.transform.LookAt(new Vector3(0,0,1));
            label.text=curved?"OFFLINE GEOMETRY / 1.5 m CYLINDER / CALIBRATED CAMERA RAYS":"OFFLINE GEOMETRY / FLAT MONITOR / SAME SOURCE GRID";
            Canvas.ForceUpdateCanvases();camera.Render();RenderTexture.active=render;picture.ReadPixels(new Rect(0,0,1200,1000),0,0);picture.Apply();
            File.WriteAllBytes(Path.Combine(root,curved?"cylindrical-side.png":"monitor-side.png"),picture.EncodeToPNG());
        }
        camera.targetTexture=null;RenderTexture.active=null;
        UnityEngine.Object.DestroyImmediate(surface.gameObject);UnityEngine.Object.DestroyImmediate(go);UnityEngine.Object.DestroyImmediate(canvas);UnityEngine.Object.DestroyImmediate(texture);UnityEngine.Object.DestroyImmediate(render);UnityEngine.Object.DestroyImmediate(picture);
        Debug.Log("QUEST_CURVATURE_PREVIEW_PASSED calibrated cylinder and flat monitor rendered; offline only");
    }
    public static void DiagnosticsProbe() {
        int checks=0;void Require(bool ok,string why){checks++;if(!ok)throw new Exception("QUEST_DIAGNOSTICS_CHECK_FAILED "+why);}
        var staleAck=new ServerStatus{client_epoch="old-client",action_ack_id=5,control_generation=5};
        Require(!QuestTeleop.ActionAcknowledged(staleAck,1,1,"new-client"),"old operator acknowledgement cannot clear new calibration");
        staleAck.action_ack_id=staleAck.control_generation=1;
        Require(!QuestTeleop.ActionAcknowledged(staleAck,1,1,"new-client"),"same action IDs in another epoch remain stale");
        staleAck.client_epoch="new-client";
        Require(QuestTeleop.ActionAcknowledged(staleAck,1,1,"new-client"),"matching current acknowledgement completes the action");
        Require(WristGrabTarget.RecoverySeconds==2,"user-selected recovery timeout is two seconds");
        var p=new TrackedPose{position=new[]{.1f,-.2f,.3f},rotation_xyzw=new[]{0f,0,0,1},tracked=true,clutch=true};
        var copy=DiagnosticPose.Copy(p);p.position[0]=999;
        Require(copy.valid&&copy.x==.1f&&copy.clutch,"snapshot does not retain mutable input arrays");
        p.position[1]=float.NaN;Require(!DiagnosticPose.Copy(p).valid,"nonfinite controller data is marked invalid");
        Require(!DiagnosticPose.Copy((TrackedPose)null).valid,"missing pose remains explicitly invalid");
        Require(DiagnosticSnapshot.Number(double.PositiveInfinity)==-1&&DiagnosticSnapshot.Number(double.NaN)==-1,"unknown ages are finite sentinels");
        string directory=Path.GetFullPath("../../runtime/grip09-before/trace-probe-"+Guid.NewGuid().ToString("N"));
        var trace=new TeleopTrace(directory,2048,3);
        var watch=System.Diagnostics.Stopwatch.StartNew();
        for(int i=0;i<120;i++) {
            trace.RecordDiagnostic(new DiagnosticSnapshot{diagnostic_id=i,client_epoch="fixture",client_time_s=i/60d,left=copy,left_grip_flags=69,right_grip_flags=8,recovery_seconds=2,
                connected=false,failure_mask=1|2|4,robot_reason="No robot state"});
        }
        watch.Stop();double enqueueUs=watch.Elapsed.TotalMilliseconds*1000/120;
        trace.Record("focus",0,2,detail:"offline, \"fixture\"\nonly");trace.Dispose();
        Require(trace.Completion.Wait(5000)&&!trace.Faulted,"background writer drains and serializes offline snapshots");
        var files=Directory.GetFiles(directory,"*.jsonl");Require(files.Length>1&&files.Length<=3,"diagnostic retention is bounded and rotated");
        var latest=trace.Latest;Require(latest!=null&&latest.Epoch=="fixture"&&latest.Time==119/60d,"latest live diagnostic comes from the completed local writer");
        var last=JsonUtility.FromJson<DiagnosticSnapshot>(latest.Json);
        Require(last.schema_version==2,"diagnostic schema identifies new timing/health fields");
        var timingFields=new DiagnosticSnapshot{build="test-build",source_kind="simulation",unity_frame_count=42,
            app_frame_ms=11.1f,video_width=2560,video_height=720,trace_faulted=true};
        var timingCopy=JsonUtility.FromJson<DiagnosticSnapshot>(JsonUtility.ToJson(timingFields));
        Require(timingCopy.build=="test-build"&&timingCopy.trace_faulted&&timingCopy.unity_frame_count==42&&timingCopy.video_width==2560,
                "render cadence, source and trace faults survive diagnostics serialization");
        Require(last.diagnostic_id==119&&!last.connected&&last.left.x==.1f&&last.left_grip_flags==69,"offline pose and suspended grip flags retained exactly");
        Require(System.Text.Encoding.UTF8.GetByteCount(latest.Json)<8192,"wire snapshot fits bounded diagnostic packet");
        Require(latest.Bytes.Length<1300,"compressed fixture stays within recommended lossy packet size");
        File.WriteAllBytes(Path.Combine(directory,"diagnostics-wire.bin"),latest.Bytes);
        Require(File.ReadAllText(Directory.GetFiles(directory,"*.csv")[0]).Contains("\"\"fixture\"\""),"CSV event details escape quotes");
        var protectedFile=Path.Combine(directory,"quest-old-evidence.csv");File.WriteAllText(protectedFile,"keep");
        using(var rotated=new RollingTraceFile(directory,"fixture","timing","csv",null,32,2))for(int i=0;i<20;i++)rotated.WriteLine(new string('a',20));
        Require(File.ReadAllText(protectedFile)=="keep","rotation preserves older-generation evidence");
        var random=new System.Random(9);int maxWire=0;
        DiagnosticPose RandomPose(){var q=Quaternion.AngleAxis((float)(random.NextDouble()*360),new Vector3((float)random.NextDouble(),(float)random.NextDouble(),(float)random.NextDouble()).normalized);
            return new DiagnosticPose{x=(float)(random.NextDouble()*2-1),y=(float)(random.NextDouble()*2-1),z=(float)(random.NextDouble()*2-1),qx=q.x,qy=q.y,qz=q.z,qw=q.w,valid=true,tracked=true,clutch=true};}
        for(int i=0;i<100;i++){
            var full=new DiagnosticSnapshot{client_epoch="fixture",client_time_s=i/60d,robot_reason="Fresh grip input. Motor targets updated.",connection_reason="LiveKit connected, waiting for simulation",
                readiness=65535,failure_mask=4,left_grip_flags=67,right_grip_flags=67,camera_age_ms=123.456,state_age_ms=234.567,
                left=RandomPose(),right=RandomPose(),head=RandomPose(),left_target=RandomPose(),right_target=RandomPose(),left_actual=RandomPose(),right_actual=RandomPose(),left_cube=RandomPose(),right_cube=RandomPose()};
            var wire=new TeleopTrace.WireSnapshot(JsonUtility.ToJson(full),"fixture",i/60d);
            maxWire=System.Math.Max(maxWire,wire.Bytes.Length);
            Require(wire.Bytes.Length<8192&&wire.Packets.All(part=>part.Length<=1300),"varied full-pose diagnostics are bounded and split at the lossy MTU");
            if(i==99)for(int part=0;part<wire.Packets.Length;part++)File.WriteAllBytes(Path.Combine(directory,$"diagnostics-full-{part}.bin"),wire.Packets[part]);
        }
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        var component=new GameObject("Offline diagnostic sender").AddComponent<QuestTeleop>();component.connectAutomatically=false;
        typeof(QuestTeleop).GetMethod("Start",flags).Invoke(component,null);
        var offline=new TeleopTrace(Path.Combine(directory,"offline"));
        void Set(string name,object value)=>typeof(QuestTeleop).GetField(name,flags).SetValue(component,value);
        Set("trace",offline);Set("sampleLeft",new TrackedPose{position=new[]{.1f,.2f,.3f},rotation_xyzw=new[]{0f,0,0,1},tracked=true});
        Set("sampleRight",p);Set("sampleHead",p);Set("connected",false);
        typeof(QuestTeleop).GetMethod("LateUpdate",flags).Invoke(component,null);
        offline.Dispose();Require(offline.Completion.Wait(5000)&&offline.Latest!=null,"actual disconnected late update still records a snapshot");
        var offlineRow=JsonUtility.FromJson<DiagnosticSnapshot>(offline.Latest.Json);
        Require(!offlineRow.connected&&offlineRow.left.valid&&offlineRow.left.x==.1f,"offline sample preserves live input value copies");
        Require(typeof(QuestTeleop).GetField("outgoing",flags).GetValue(component)==null,"offline telemetry never manufactures a control packet");
        UnityEngine.Object.DestroyImmediate(component.gameObject);
        string denied=Path.Combine(directory,"not-a-directory");File.WriteAllText(denied,"fixture");
        var broken=new TeleopTrace(denied);Require(broken.Completion.Wait(5000)&&broken.Faulted,"storage failure is isolated from app/control callbacks");broken.Dispose();
        Debug.Log("QUEST_DIAGNOSTICS_CHECKS_PASSED "+checks+" enqueue_us="+enqueueUs+" json_bytes="+System.Text.Encoding.UTF8.GetByteCount(latest.Json)+" wire_bytes="+latest.Bytes.Length+" varied_max_wire_bytes="+maxWire);
    }
    public static void AcquisitionProbe() {
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        var component=new GameObject("Offline camera acquisition").AddComponent<QuestTeleop>();component.connectAutomatically=false;
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        typeof(QuestTeleop).GetMethod("Start",flags).Invoke(component,null);
        object Field(string name)=>typeof(QuestTeleop).GetField(name,flags).GetValue(component);
        var scene=(NativeRobotScene)Field("nativeScene");
        var align=new SceneAlignment{head_origin=new float[3],head_rotation_xyzw=new[]{0f,0,0,1},motion_scale=1,calibration_sequence=1};
        var head=new TrackedPose{position=new float[3],rotation_xyzw=new[]{0f,0,0,1},tracked=true};
        var frame=new CameraFrame{view="robot",width=1920,height=1200,fovx_deg=104.9725f,fovy_deg=78.29885f,
            camera=new FrameCameraPose{position=new float[3],forward=new[]{1f,0,0},up=new[]{0f,0,1}},
            left=new HandScreenBox{position=new[]{1f,.1f,0},rotation_xyzw=new[]{0f,0,0,1}},
            right=new HandScreenBox{position=new[]{1f,-.1f,0},rotation_xyzw=new[]{0f,0,0,1}}};
        int checks=0;void Require(bool ok,string why){checks++;if(!ok)throw new Exception("QUEST_ACQUISITION_CHECK_FAILED "+why);}
        Require(scene.ApplyCamera(frame,align,head,true,false),"nominal source camera accepted");
        var inside=new[]{1f,0,0};var down=new[]{1f,0,-2};
        var cases=new[]{(new[]{1f,0,-2},"tilt down","Look down"),(new[]{1f,0,2},"tilt up","Look up"),
            (new[]{1f,2,0},"turn left","Look left"),(new[]{1f,-2,0},"turn right","Look right"),
            (new[]{-1f,0,0},"find a wrist","Press A")};
        foreach(bool monitor in new[]{false,true})foreach(bool headMode in new[]{false,true}) {
            scene.ApplyCamera(frame,align,head,true,headMode);
            foreach(var item in cases) {
                Require(!scene.Visible(item.Item1),"cue position is outside the actual capture");
                foreach(int missing in new[]{1,2,3}) {
                    var left=missing==2?inside:item.Item1;var right=missing==1?inside:item.Item1;
                    var text=scene.AcquisitionHint(left,right,false,false,headMode);
                    Require(text!=null&&text.Contains(headMode?item.Item3:item.Item2),"direction follows optical capture, not display mode");
                    Require(text.StartsWith(missing==3?"WRISTS":missing==1?"LEFT WRIST":"RIGHT WRIST"),"missing hand identity");
                    Require(ReferenceEquals(text,scene.AcquisitionHint(left,right,false,false,headMode)),"stable cue reuses text");
                }
            }
            Require(scene.AcquisitionHint(inside,inside,false,false,headMode)==null,"visible wrists need no acquisition cue");
            Require(scene.AcquisitionHint(down,down,true,false,headMode)==null&&scene.AcquisitionHint(down,down,false,true,headMode)==null,"held arm never receives acquisition instructions");
            Require(scene.AcquisitionHint(cases[2].Item1,cases[3].Item1,false,false,headMode).Contains(headMode?"Press A":"find a wrist"),"opposite outside directions do not give a false common turn");
        }
        Require(scene.AcquisitionHint(null,inside,false,false,false)==null&&scene.AcquisitionHint(new[]{float.NaN,0,1},inside,false,false,false)==null,"malformed poses give no direction");
        var cropped=frame.Copy();cropped.intrinsics=new CameraIntrinsics{width=1920,height=1200,fx=960,fy=960,cx=1632,cy=600,eye="mono",projection="rectified_pinhole",pixel_coordinates="continuous_image_edges"};
        scene.ApplyCamera(cropped,align,head,true,false);
        Require(scene.AcquisitionHint(new[]{1f,-.8f,0},inside,false,false,false).Contains("turn right"),"asymmetric captured crop uses its intrinsics");
        cropped.intrinsics.fx=0;Require(!scene.ApplyCamera(cropped,align,head,true,false),"invalid calibration blocks scene");
        Require(scene.AcquisitionHint(down,down,false,false,false)==null,"unready scene cannot give guidance");
        scene.ApplyCamera(frame,align,head,true,false);
        // Exercise the actual handle material and readiness gates, not a
        // palette formula. Selection volume and calibrated goal stay unchanged.
        var cueHandle=(WristGrabTarget)Field("leftTarget");var cueController=(Transform)Field("leftMarker");
        var cueWrist=new WristStatus{position=frame.left.position,rotation_xyzw=frame.left.rotation_xyzw};
        var cueRenderer=cueHandle.GetComponent<Renderer>();
        cueController.position=Vector3.one*5;
        cueHandle.Step(scene,cueWrist,cueController,true,false,true,cueWrist);Physics.SyncTransforms();
        cueHandle.Step(scene,cueWrist,cueController,true,false,true,cueWrist);
        var distantColor=cueRenderer.sharedMaterial.color;
        Require(!cueHandle.ReadyToGrab&&distantColor.a<.6f,"distant ring retains muted side color");
        scene.Place(cueController,cueWrist.position,cueWrist.rotation_xyzw);Physics.SyncTransforms();
        cueHandle.Step(scene,cueWrist,cueController,true,false,true,cueWrist);
        var nearColor=cueRenderer.sharedMaterial.color;
        Require(cueHandle.ReadyToGrab&&nearColor.g>.99f&&nearColor.r<.3f&&nearColor.a==1,"near ready ring is opaque bright green");
        Require(Vector3.Distance(cueHandle.transform.position,cueController.position)<1e-6f,"cue does not move acquisition center");
        cueHandle.Step(scene,cueWrist,cueController,true,false,false,cueWrist);
        Require(!cueHandle.ReadyToGrab&&cueRenderer.sharedMaterial.color.g<.5f,"near feedback hold never advertises readiness");
        cueHandle.Step(scene,cueWrist,cueController,false,false,true,cueWrist);
        Require(!cueHandle.ReadyToGrab,"tracking loss cannot light ready cue");
        cueHandle.Step(scene,cueWrist,cueController,true,false,true,cueWrist);cueHandle.ResetSelection();
        cueHandle.Step(scene,cueWrist,cueController,true,true,true,cueWrist);
        Require(!cueHandle.ReadyToGrab,"reset selection requires release before green");
        cueHandle.Step(scene,cueWrist,cueController,true,false,true,cueWrist);
        Require(cueHandle.ReadyToGrab,"release with fresh feedback restores green cue");
        var beforePose=scene.transform.localToWorldMatrix;
        int beforeActions=((System.Collections.Generic.Queue<string>)Field("actions")).Count;
        for(int i=0;i<128;i++)scene.AcquisitionHint(down,down,false,false,false);
        long allocatedBefore=GC.GetAllocatedBytesForCurrentThread();
        long started=System.Diagnostics.Stopwatch.GetTimestamp();
        for(int i=0;i<10000;i++)scene.AcquisitionHint(down,down,false,false,false);
        double hintMicroseconds=(System.Diagnostics.Stopwatch.GetTimestamp()-started)*1e6/System.Diagnostics.Stopwatch.Frequency/10000;
        long allocated=GC.GetAllocatedBytesForCurrentThread()-allocatedBefore;
        Require(allocated==0,"stable acquisition cue allocates no per-frame objects after warmup");
        Require(scene.transform.localToWorldMatrix==beforePose&&((System.Collections.Generic.Queue<string>)Field("actions")).Count==beforeActions,"guidance changes no camera pose or queued robot action");
        var root=Path.GetFullPath("../../runtime/iterate11-before");Directory.CreateDirectory(root);
        if(File.Exists(Path.Combine(root,"camera-home.json"))) {
            var image=(Transform)Field("cameraImage");var surface=(ImmersiveCameraView)Field("immersiveView");
            var camera=Camera.main;camera.stereoTargetEye=StereoTargetEyeMask.None;camera.transform.SetPositionAndRotation(Vector3.zero,Quaternion.identity);camera.fieldOfView=95;
            var render=new RenderTexture(1200,1000,24);camera.targetTexture=render;RenderTexture.active=render;
            var picture=new Texture2D(1200,1000,TextureFormat.RGB24,false);
            foreach(string name in new[]{"home","aimed"}) {
                var measured=CameraFrame.Parse(File.ReadAllText(Path.Combine(root,"camera-"+name+".json")));scene.ResetAlignment();scene.ApplyCamera(measured,align,head,true,false);scene.PlaceImage(image);
                CameraLens.TryCreate(measured,out var lens);surface.SetLens(lens,measured.width/(float)measured.height);
                var photo=new Texture2D(2,2);photo.LoadImage(File.ReadAllBytes(Path.Combine(root,"camera-"+name+".jpg")));surface.SetTexture(photo);
                foreach(var pair in new[]{("leftTarget","leftMarker",measured.left),("rightTarget","rightMarker",measured.right)}) {
                    var handle=(WristGrabTarget)Field(pair.Item1);var marker=(Transform)Field(pair.Item2);
                    var wrist=new WristStatus{position=pair.Item3.position,rotation_xyzw=pair.Item3.rotation_xyzw};scene.Place(marker,wrist.position,wrist.rotation_xyzw);handle.Step(scene,wrist,marker,true,false,true,wrist);
                }
                string cue=scene.AcquisitionHint(measured.left.position,measured.right.position,false,false,false);
                Require(name=="home"?cue!=null&&cue.Contains("tilt down"):cue==null,"real fixture frames guide acquisition then clear it");
                ((UnityEngine.UI.Text)Field("statusText")).text=cue??"READY · Grab a wrist cube and hold its side grip. Release holds.";
                ((UnityEngine.UI.Text)Field("connectionText")).text="OFFLINE PREVIEW / SYNTHETIC INPUT";
                ((UnityEngine.UI.Text)Field("leftText")).text="LEFT\nSYNTHETIC INPUT";
                ((UnityEngine.UI.Text)Field("rightText")).text="RIGHT\nSYNTHETIC INPUT";
                ((UnityEngine.UI.Text)Field("videoText")).text="SYNTHETIC CAMERA ACQUISITION PREVIEW";
                Canvas.ForceUpdateCanvases();camera.Render();picture.ReadPixels(new Rect(0,0,1200,1000),0,0);picture.Apply();File.WriteAllBytes(Path.Combine(root,"quest-acquisition-"+name+".png"),picture.EncodeToPNG());UnityEngine.Object.DestroyImmediate(photo);
            }
            camera.targetTexture=null;RenderTexture.active=null;UnityEngine.Object.DestroyImmediate(render);UnityEngine.Object.DestroyImmediate(picture);
        }
        File.WriteAllText(Path.Combine(root,"acquisition-checks.json"),"{\"passed\":"+checks+",\"stable_hint_mean_microseconds\":"+hintMicroseconds.ToString(System.Globalization.CultureInfo.InvariantCulture)+",\"stable_hint_allocated_bytes\":"+allocated+",\"scope\":\"Offline capture geometry and UI, timing in Mac Editor, not actual Quest acceptance\"}");
        UnityEngine.Object.DestroyImmediate(component.gameObject);
        Debug.Log("QUEST_ACQUISITION_CHECKS_PASSED "+checks);
    }
    public static void InternetProbe() {
        ClockJitterProbe();
        int checks=0;
        void Require(bool ok,string reason){checks++;if(!ok)throw new Exception("QUEST_INTERNET_CHECK_FAILED "+reason);}
        var bounds=new ClockBounds();
        Require(!bounds.Ready(10),"unknown clock fails closed");
        Require(bounds.Observe(new ClockReply{id="proof",epoch="epoch",server_epoch="server",t1=10,t2=100.08,t3=100.081},"epoch",10.15),"bounded asymmetric exchange accepted");
        Require(Math.Abs(bounds.Lower-89.931)<1e-6&&Math.Abs(bounds.Upper-90.08)<1e-6,"offset interval retains both directions");
        Require(bounds.AgeUpper(100.08,10.16)>=.159,"feedback age is conservative");
        Require(!bounds.Ready(19),"old proof expires");
        Require(!bounds.Observe(new ClockReply{id="bad",epoch="other",t1=10,t2=100,t3=100},"epoch",10.2),"wrong epoch rejected");
        Require(JsonUtility.FromJson<ServerStatus>("{\"action_ack_id\":123,\"protocol_version\":2}").action_ack_id==123,"action ack JSON preserves uint64");
        string fixture=Path.GetFullPath("../../docs/evidence/camera-metadata-wire.bin");
        var wire=File.ReadAllBytes(fixture);
        var frame=CameraWire.Decode(wire,3);
        Require(frame!=null&&frame.capture_time_s==120&&frame.width==1280&&frame.height==800,"Python binary capture identity decoded");
        Require(frame.left.rotation_xyzw[3]==1&&frame.left.position[0]==1&&!frame.right.visible,"Python wrist pose and identity decoded");
        Require(CameraWire.Decode(wire,4)==null,"different pixel ID rejected");
        Require(CameraWire.Decode(wire.Take(171).ToArray(),3)==null,"truncated metadata rejected");
        Debug.Log("QUEST_INTERNET_CHECKS_PASSED "+checks+" binary interoperability/clock/epoch checks; offline only");
    }
    public static void ClockJitterProbe() {
        var bounds=new ClockBounds();int checks=0;
        void Require(bool ok,string reason){checks++;if(!ok)throw new Exception("QUEST_CLOCK_JITTER_FAILED "+reason);}
        bounds.Observe(new ClockReply{id="normal",epoch="operator",server_epoch="robot",t1=10,t2=110.05,t3=110.05},"operator",10.11);
        bounds.Observe(new ClockReply{id="congested",epoch="operator",server_epoch="robot",t1=13,t2=113.10,t3=113.10},"operator",13.337);
        Require(bounds.Id=="normal","337ms exchange must not replace an unexpired110ms clock proof");
        Require(Math.Abs(bounds.ReceivedAt-10.11)<1e-8,"discarded reply does not renew the proof lifetime");
        Require(bounds.AgeUpper(113.10,13.337)<.30,"congestion alone does not inflate a fresh frame past its real bound");
        Require(bounds.Ready(18.111)&&bounds.Id=="congested","expiry selects a newer actually received proof instead of briefly losing clock readiness");
        Require(Math.Abs(bounds.ReceivedAt-13.337)<1e-8,"fallback keeps its original receipt time rather than renewing it");
        bounds.Observe(new ClockReply{id="replacement",epoch="operator",server_epoch="robot",t1=18,t2=118.10,t3=118.10},"operator",18.337);
        Require(bounds.Id=="replacement","expired proof can be replaced even by a wider valid interval");
        bounds.Observe(new ClockReply{id="new_epoch",epoch="operator",server_epoch="new_robot",t1=18.5,t2=218.6,t3=218.6},"operator",18.9);
        Require(bounds.Id=="new_epoch","robot restart invalidates the old clock interval");
        Require(!bounds.Ready(26.901),"new epoch cannot fall back to an older epoch proof after expiry");
        bounds.Reset();Require(!bounds.Ready(19),"reset clears both preferred and fallback clock proofs");
        bounds.Reset();
        bounds.Observe(new ClockReply{id="old",epoch="operator",server_epoch="robot",t1=10,t2=110.05,t3=110.05},"operator",10.11);
        bounds.Observe(new ClockReply{id="drift_refresh",epoch="operator",server_epoch="robot",t1=14,t2=114.05,t3=114.05},"operator",14.111);
        Require(bounds.Id=="drift_refresh","drift-expanded old bounds can be replaced by a genuinely tighter interval");
        Debug.Log("QUEST_CLOCK_JITTER_CHECKS_PASSED "+checks+" reproduced congestion, expiry, restart and drift cases");
    }
    public static void OwnershipProbe() {
        int checks=0;
        void Require(bool ok,string reason){checks++;if(!ok)throw new Exception("QUEST_OWNERSHIP_CHECK_FAILED "+reason);}
        var flags=System.Reflection.BindingFlags.Instance|System.Reflection.BindingFlags.NonPublic;
        var component=new GameObject("Offline SDK callback ownership").AddComponent<QuestTeleop>();component.connectAutomatically=false;
        var oldRoom=new LiveKit.Room();var currentRoom=new LiveKit.Room();
        void Set(string name,object value)=>typeof(QuestTeleop).GetField(name,flags).SetValue(component,value);
        object Get(string name)=>typeof(QuestTeleop).GetField(name,flags).GetValue(component);
        void Call(string name,params object[] values)=>typeof(QuestTeleop).GetMethod(name,flags).Invoke(component,values);
        // Managed event carriers only: no native handles, constructors, streams,
        // Connect, tokens, decoding or device/network operations. Prevent the
        // fake SDK stream's native finalizer from running on an unbuilt object.
        T Carrier<T>() where T:class {
            var value=(T)System.Runtime.Serialization.FormatterServices.GetUninitializedObject(typeof(T));
            GC.SuppressFinalize(value);return value;
        }
        var participant=Carrier<LiveKit.RemoteParticipant>();
        var other=Carrier<LiveKit.RemoteParticipant>();
        var info=typeof(LiveKit.Participant).GetField("_info",flags);
        info.SetValue(participant,new LiveKit.Proto.ParticipantInfo{Identity="ajux-offline-owner"});
        info.SetValue(other,new LiveKit.Proto.ParticipantInfo{Identity="other"});
        var oldStream=Carrier<LiveKit.VideoStream>();var currentStream=Carrier<LiveKit.VideoStream>();
        Delegate Event(object owner,string name)=>owner.GetType().GetField(name,flags).GetValue(owner) as Delegate;
        void Data(LiveKit.Room owner,byte[] bytes,string topic,LiveKit.Participant peer=null)=>
            ((LiveKit.Room.DataDelegate)Event(owner,"DataReceived"))(bytes,peer??participant,(LiveKit.Proto.DataPacketKind)0,topic);
        byte[] Bytes(string value)=>System.Text.Encoding.UTF8.GetBytes(value);
        var texture=new Texture2D(2,2);var oldTexture=new Texture2D(2,2);
        var ids=(System.Collections.Concurrent.ConcurrentDictionary<LiveKit.Proto.VideoBufferInfo,long>)Get("decodedFrames");
        var frames=(System.Collections.Concurrent.ConcurrentDictionary<long,CameraFrame>)Get("cameraFrames");
        try {
            Set("session","offline-owner");Set("robotIdentity","ajux-offline-owner");
            Set("room",oldRoom);Call("BindRoomEvents",oldRoom);Set("videoStream",oldStream);Call("BindVideoEvents",oldRoom,oldStream);
            Set("room",currentRoom);Call("BindRoomEvents",currentRoom);Set("videoStream",currentStream);Call("BindVideoEvents",currentRoom,currentStream);
            Set("connected",true);Set("lease","current-reference");
            ((LiveKit.Room.ConnectionDelegate)Event(oldRoom,"Disconnected"))(oldRoom);
            Require((bool)Get("connected")&&(string)Get("lease")=="current-reference","retired disconnect preserves new connection");
            ((LiveKit.Room.ParticipantDelegate)Event(oldRoom,"ParticipantDisconnected"))(participant);
            Require((bool)Get("connected"),"retired participant disconnect ignored");
            var lease=Bytes("{\"session_id\":\"offline-owner\",\"lease\":\"fresh\",\"server_time_s\":100}");
            Data(currentRoom,lease,"robot.lease");Require((string)Get("lease")=="fresh","current lease accepted");
            var stale=Bytes("{\"session_id\":\"offline-owner\",\"lease\":\"retired\",\"server_time_s\":999}");
            Data(oldRoom,stale,"robot.lease");Require((string)Get("lease")=="fresh","retired higher-time lease rejected");
            Data(currentRoom,stale,"robot.lease",other);Require((string)Get("lease")=="fresh","other participant rejected");
            var state=new FeatherTeleop.Protobuf.StateMessage{SessionId="offline-owner",SimulationOnly=true,
                SimulationStatusJson="{\"sequence\":5,\"server_time_s\":101,\"enabled\":false,\"lease\":\"state-fresh\"}"};
            Data(currentRoom,Google.Protobuf.MessageExtensions.ToByteArray(state),"robot.state");
            Require(Get("pendingState")!=null&&(double)Get("stateIssuedAt")==101,"current state queued");
            var pending=Get("pendingState");state.SimulationStatusJson="{\"sequence\":6,\"server_time_s\":1000,\"enabled\":true,\"lease\":\"state-retired\"}";
            Data(oldRoom,Google.Protobuf.MessageExtensions.ToByteArray(state),"robot.state");
            Require(ReferenceEquals(Get("pendingState"),pending)&&(string)Get("lease")=="state-fresh"&&(double)Get("stateIssuedAt")==101,"retired state cannot update slot/lease/order/clock");
            Data(currentRoom,Bytes("{\"frame_id\":42,\"capture_time_s\":102,\"width\":960,\"height\":540,\"fovx_deg\":110,\"fovy_deg\":70}"),"robot.camera");
            Require(frames.Count==1&&frames.ContainsKey(42),"current camera metadata accepted");
            Data(oldRoom,Bytes("{\"frame_id\":43,\"capture_time_s\":1000}"),"robot.camera");
            Require(frames.Count==1&&!frames.ContainsKey(43),"retired camera metadata rejected");
            var track=Carrier<LiveKit.RemoteVideoTrack>();
            ((LiveKit.Room.SubscribeDelegate)Event(oldRoom,"TrackSubscribed"))(track,null,participant);
            Require(ReferenceEquals(Get("videoStream"),currentStream),"retired track cannot replace/dispose current stream");
            var buffer=new LiveKit.Proto.VideoBufferInfo{Width=2,Height=2,DataPtr=123};
            var videoFrame=new LiveKit.VideoFrame(buffer,1,(LiveKit.Proto.VideoRotation)0,new LiveKit.Proto.FrameMetadata{FrameId=42});
            ((LiveKit.VideoStream.FrameReceiveDelegate)Event(oldStream,"FrameReceived"))(videoFrame);
            Require(ids.Count==0,"retired room video frame rejected");
            ((LiveKit.VideoStream.TextureReceiveDelegate)Event(oldStream,"TextureReceived"))(oldTexture);
            Require(Get("videoTexture")==null,"retired texture rejected");
            double previous=(double)Get("lastVideo");
            ((LiveKit.VideoStream.TextureUploadDelegate)Event(oldStream,"TextureUploaded"))();
            Require((double)Get("lastVideo")==previous,"retired upload cannot renew video freshness");
            ((LiveKit.VideoStream.FrameReceiveDelegate)Event(currentStream,"FrameReceived"))(videoFrame);
            Require(ids.Count==1&&ids[buffer]==42,"current stream frame identity accepted");
            ((LiveKit.VideoStream.TextureReceiveDelegate)Event(currentStream,"TextureReceived"))(texture);
            Require(ReferenceEquals(Get("videoTexture"),texture),"current texture accepted");
            ((LiveKit.VideoStream.TextureUploadDelegate)Event(currentStream,"TextureUploaded"))();
            Require((double)Get("lastVideo")>=previous,"current upload accepted without native pixels");
            // Retire a stream while keeping the same room to test track swaps.
            Set("videoStream",oldStream);Call("BindVideoEvents",currentRoom,oldStream);
            int before=ids.Count;var extraBuffer=buffer.Clone();
            ((LiveKit.VideoStream.FrameReceiveDelegate)Event(currentStream,"FrameReceived"))(new LiveKit.VideoFrame(extraBuffer,2,(LiveKit.Proto.VideoRotation)0,new LiveKit.Proto.FrameMetadata{FrameId=43}));
            Require(ids.Count==before,"same-room retired stream frame rejected");
            ((LiveKit.VideoStream.TextureReceiveDelegate)Event(currentStream,"TextureReceived"))(oldTexture);
            Require(ReferenceEquals(Get("videoTexture"),texture),"same-room retired texture rejected");
            previous=(double)Get("lastVideo");((LiveKit.VideoStream.TextureUploadDelegate)Event(currentStream,"TextureUploaded"))();
            Require((double)Get("lastVideo")==previous,"same-room retired upload rejected");
            ((LiveKit.Room.ParticipantDelegate)Event(currentRoom,"ParticipantDisconnected"))(participant);
            Require(!(bool)Get("connected")&&(string)Get("lease")=="","current robot disconnect still holds");
            Set("connected",true);Set("lease","current");((LiveKit.Room.ConnectionDelegate)Event(currentRoom,"Disconnected"))(currentRoom);
            Require(!(bool)Get("connected")&&(string)Get("lease")=="","current room disconnect still holds");
            // No fake SDK stream methods: it carries delegates only.
            Set("videoStream",null);Call("RetireTransports");
            Require(Get("room")==null&&Get("videoStream")==null&&!(bool)Get("connected"),"transport cleanup invalidates owners");
            Data(currentRoom,stale,"robot.lease");((LiveKit.VideoStream.TextureReceiveDelegate)Event(oldStream,"TextureReceived"))(oldTexture);
            Require((string)Get("lease")==""&&ReferenceEquals(Get("videoTexture"),texture),"callbacks after cleanup cannot modify retired state");
            Debug.Log($"QUEST_OWNERSHIP_CHECKS_PASSED {checks} actual SDK delegate checks; managed-only offline carriers, no native room/stream connect or decoding");
        } finally {
            Set("room",null);Set("videoStream",null);UnityEngine.Object.DestroyImmediate(component.gameObject);
            UnityEngine.Object.DestroyImmediate(texture);UnityEngine.Object.DestroyImmediate(oldTexture);
        }
    }
    public static void ClockProbe() {
        int checks=0;
        void Require(bool ok,string message){checks++;if(!ok)throw new Exception("QUEST_CLOCK_CHECK_FAILED "+message);}
        var clock=new FeedbackClock();
        var report=new System.Text.StringBuilder();report.Append("{\"scope\":\"Offline clock model, not measured network/device timing\",\"cases\":[");
        void Case(string name,double trueAge,double estimatedAge) {
            if(report[report.Length-1]!='[')report.Append(',');
            report.Append("{\"name\":\""+name+"\",\"true_age_s\":"+trueAge.ToString("R",System.Globalization.CultureInfo.InvariantCulture)+",\"lower_bound_s\":"+estimatedAge.ToString("R",System.Globalization.CultureInfo.InvariantCulture)+"}");
        }
        Require(double.IsPositiveInfinity(clock.AgeLowerBound(100,10)),"no reference holds");
        clock.Observe(100,10);
        Require(Math.Abs(clock.AgeLowerBound(100,10.25)-.25)<1e-12,"state threshold boundary is250ms");
        Require(Math.Abs(clock.AgeLowerBound(100,10.5)-.5)<1e-12,"camera threshold boundary is500ms");
        // A new reference may hide its constant initial transit, but never
        // claim that this estimate is absolute latency or clock synchronization.
        clock.Reset();clock.Observe(100,10.6);
        double hidden=clock.AgeLowerBound(100,10.6);Case("initial600ms_transit",.6,hidden);
        Require(hidden==0,"documented initial delay is unobservable from one receipt");
        clock.Reset();clock.Observe(100,10.02);clock.Observe(101,11.6);
        double delayed=clock.AgeLowerBound(101,11.6);Case("600ms_after20ms_reference",.6,delayed);
        Require(Math.Abs(delayed-.58)<1e-12&&delayed>.5,"later additional delay holds image");
        clock.Observe(102,12.02);Case("fresh_recovery",.02,clock.AgeLowerBound(102,12.02));
        Require(clock.AgeLowerBound(101,12.02)>.5,"new reference never refreshes old image");
        clock.Reset();clock.Observe(1000,10.02);
        var random=new System.Random(451);double maxViolation=0,maxHidden=0,hiddenTrue=0,hiddenEstimated=0;
        for(int index=1;index<=2000;index++) {
            double issue=index*.25,transit=.01+random.NextDouble()*.2;
            double arrival=10+issue+transit;
            clock.Observe(1000+issue,arrival);
            double age=clock.AgeLowerBound(1000+issue,arrival);
            maxViolation=Math.Max(maxViolation,age-transit);
            if(transit-age>maxHidden){maxHidden=transit-age;hiddenTrue=transit;hiddenEstimated=age;}
        }
        Require(maxViolation<1e-12,"2000 stable-domain jitter samples do not overstate true age");
        Case("stable_jitter_worst_hidden_sample",hiddenTrue,hiddenEstimated);
        clock.Reset();clock.Observe(1000,10.02);
        // Synthetic slow robot clock:100ppm relative rate error, not a measured
        // oscillator specification. Keeping the old minimum becomes conservative.
        double elapsed=3600,slowIssue=1000+elapsed*.9999,local=10+elapsed+.02;
        clock.Observe(slowIssue,local);double slow=clock.AgeLowerBound(slowIssue,local);
        Case("robot_clock100ppm_slower_after1hour",.02,slow);
        Require(Math.Abs(slow-.36)<1e-9&&slow>.25,"slow drift can cause documented false hold");
        clock.Reset();clock.Observe(1000,10.02);
        double fastIssue=1000+elapsed*1.0001;
        clock.Observe(fastIssue,local);double fast=clock.AgeLowerBound(fastIssue,local);
        Case("robot_clock100ppm_faster_after1hour",.02,fast);
        Require(fast<1e-9,"fast clock reference is updated by minimum offset");
        // No camera before reference, and no old timestamp made current by reset.
        clock.Reset();Require(double.IsPositiveInfinity(clock.AgeLowerBound(1000,local)),"reset holds pending images until reference");
        clock.Observe(1000+elapsed,local);
        Require(clock.AgeLowerBound(1000,local)>.5,"same-domain old capture stays old after reset");
        // A changed clock domain must be discarded with its capture buffers.
        clock.Reset();clock.Observe(1,10);
        double foreign=clock.AgeLowerBound(1000,10);Case("old_capture1second_old_from_different_epoch",1,foreign);
        Require(foreign==0,"foreign future epoch cannot be dated by one-way estimate alone");
        Require(!clock.Observe(-1,10)&&!clock.Observe(1,-1)&&!clock.Observe(double.PositiveInfinity,10)&&!clock.Observe(1,double.NaN),"invalid reference inputs rejected");
        var component=new GameObject("Offline clock/order verification").AddComponent<QuestTeleop>();component.connectAutomatically=false;
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        var accept=typeof(QuestTeleop).GetMethod("AcceptStateTime",flags);
        try {
            Require((bool)accept.Invoke(component,new object[]{100d}),"first state time accepted");
            Require(!(bool)accept.Invoke(component,new object[]{100d})&&!(bool)accept.Invoke(component,new object[]{99d}),"duplicate and older state rejected");
            Require(!(bool)accept.Invoke(component,new object[]{double.NaN})&&!(bool)accept.Invoke(component,new object[]{double.PositiveInfinity}),"invalid state time rejected");
            Require((bool)accept.Invoke(component,new object[]{101d}),"newer state accepted independently of operator counter");
            typeof(QuestTeleop).GetField("stateIssuedAt",flags).SetValue(component,double.NegativeInfinity);
            Require((bool)accept.Invoke(component,new object[]{1d}),"explicit connection-epoch ordering reset accepts new clock reference");
        } finally {UnityEngine.Object.DestroyImmediate(component.gameObject);}
        report.Append("],\"checks_passed\":"+checks+",\"stable_jitter_samples\":2000,\"limitation\":\"Reset does not identify old callbacks or cross-domain frames. Runtime connection/track cleanup clears buffers, but delayed SDK event acceptance needs a separate test. Drift and absolute transit remain unknown.\"}");
        File.WriteAllText(Path.GetFullPath("../../runtime/clock-audit.json"),report.ToString());
        Debug.Log($"QUEST_CLOCK_CHECKS_PASSED {checks} threshold/jitter/drift/reset/order checks;2000 stable-clock samples; offline only");
    }
    public static void FeedbackProbe() {
        var component=new GameObject("Offline feedback verification").AddComponent<QuestTeleop>();component.connectAutomatically=false;
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        object Field(string name)=>typeof(QuestTeleop).GetField(name,flags).GetValue(component);
        void Require(bool good,string reason){if(!good)throw new Exception("QUEST_FEEDBACK_CHECK_FAILED "+reason);}
        try {
            typeof(QuestTeleop).GetMethod("Start",flags).Invoke(component,null);
            var timer=(System.Diagnostics.Stopwatch)Field("timer");
            double receivedAt=timer.Elapsed.TotalSeconds;
            const string json="{\"sequence\":1,\"server_time_s\":100,\"enabled\":false,\"calibrated\":false}";
            var queue=typeof(QuestTeleop).GetMethod("QueueState",flags);
            if(queue==null)((System.Collections.Concurrent.ConcurrentQueue<string>)Field("incoming")).Enqueue(json);
            else queue.Invoke(component,new object[]{JsonUtility.FromJson<ServerStatus>(json),receivedAt});
            System.Threading.Thread.Sleep(350);
            typeof(QuestTeleop).GetMethod("Update",flags).Invoke(component,null);
            double age=timer.Elapsed.TotalSeconds-(double)Field("lastAck");
            Require(age>=.25,"350 ms queued state must remain stale after Update; actual age_ms="+(age*1000));
            var clock=new FeedbackClock();
            Require(double.IsPositiveInfinity(clock.AgeLowerBound(100,10)),"unknown clock fails closed");
            Require(clock.Observe(100,10),"initial offset observed");
            Require(Math.Abs(clock.AgeLowerBound(100,10.35)-.35)<1e-6,"queued main-thread dispatch remains old");
            clock.Observe(100.1,10.7);
            Require(clock.AgeLowerBound(100.1,10.7)>.25,"delayed newer state cannot renew freshness");
            Require(clock.AgeLowerBound(100,10.7)>.5,"delayed video exceeds unchanged camera deadline");
            clock.Observe(100.7,10.71);
            Require(clock.AgeLowerBound(100.7,10.72)<.25,"fresh recovery accepted");
            Require(clock.AgeLowerBound(100,10.72)>.5,"fresh state cannot freshen old image");
            Require(!clock.Observe(double.NaN,11)&&!clock.Observe(101,double.PositiveInfinity),"invalid clocks rejected");
            Require(double.IsPositiveInfinity(clock.AgeLowerBound(double.NaN,11)),"invalid capture fails closed");
            clock.Reset();Require(double.IsPositiveInfinity(clock.AgeLowerBound(100,11)),"reset waits for new reference");
            queue.Invoke(component,new object[]{new ServerStatus{sequence=2,server_time_s=101},timer.Elapsed.TotalSeconds});
            queue.Invoke(component,new object[]{new ServerStatus{sequence=3,server_time_s=102},timer.Elapsed.TotalSeconds});
            typeof(QuestTeleop).GetMethod("Update",flags).Invoke(component,null);
            Require(((ServerStatus)Field("status")).sequence==3,"latest state coalesces old queued status");
            Debug.Log($"QUEST_FEEDBACK_CHECKS_PASSED 12 queue/clock/old-image checks; queue_age_ms={age*1000:F2}; offline only");
        } finally {UnityEngine.Object.DestroyImmediate(component.gameObject);}
    }
    [Serializable] class LensFixtures {public LensCase[] cases;}
    [Serializable] class LensCase {public string name;public CameraIntrinsics intrinsics;public LensSample[] samples;}
    [Serializable] class LensSample {public float u,v;public float[] ray;}
    public static void LensProbe() {
        int checks=0;
        void Require(bool ok,string reason){checks++;if(!ok)throw new Exception("QUEST_LENS_CHECK_FAILED "+reason);}
        var fixture=JsonUtility.FromJson<LensFixtures>(File.ReadAllText(Path.GetFullPath("../../docs/evidence/camera-lens-fixture.json")));
        CameraFrame Frame(CameraIntrinsics i)=>new CameraFrame{width=i.width,height=i.height,intrinsics=i};
        var surface=new GameObject("Offline calibrated camera mesh").AddComponent<ImmersiveCameraView>();
        try {
            foreach(var c in fixture.cases) {
                Require(CameraLens.TryCreate(Frame(c.intrinsics),out var lens),c.name+" accepted");
                float maxRayError=0,maxPixelError=0;
                foreach(var sample in c.samples) {
                    var expected=new Vector3(sample.ray[0],sample.ray[1],sample.ray[2]);
                    var ray=lens.Ray(sample.u,sample.v);
                    maxRayError=Mathf.Max(maxRayError,Vector3.Distance(ray,expected));
                    var image=lens.ImageUv(expected);
                    maxPixelError=Mathf.Max(maxPixelError,Mathf.Abs(image.x-sample.u)*c.intrinsics.width,Mathf.Abs(image.y-(1-sample.v))*c.intrinsics.height);
                }
                Require(maxRayError<1e-6f,c.name+" rays match independent Python reference");
                Require(maxPixelError<.001f,c.name+" pixels match independent Python reference");
                surface.SetLens(lens,c.intrinsics.width/(float)c.intrinsics.height);
                var mesh=surface.GetComponent<MeshFilter>().sharedMesh;
                var vertices=mesh.vertices;var uv=mesh.uv;float meshError=0;
                for(int i=0;i<vertices.Length;i++) {
                    var image=lens.ImageUv(vertices[i]);
                    meshError=Mathf.Max(meshError,Vector2.Distance(image,new Vector2(uv[i].x,1-uv[i].y)));
                }
                Require(meshError<1e-6f,c.name+" actual immersive mesh retains pixel rays");
                float radiusError=0;
                foreach(var vertex in vertices)radiusError=Mathf.Max(radiusError,Mathf.Abs(new Vector2(vertex.x,vertex.z).magnitude-ImmersiveCameraView.CurvedRadius));
                Require(radiusError<1e-6f,c.name+" nearby cylindrical surface retains horizontal radius");
                Require(mesh.bounds.size.z>.05f,c.name+" cylindrical surface has visible physical depth");
                surface.SetCurved(false);
                var flat=mesh.vertices;
                float flatError=0;
                for(int i=0;i<flat.Length;i++) {
                    flatError=Mathf.Max(flatError,Mathf.Abs(flat[i].z-ImmersiveCameraView.FlatDistance));

                }
                Require(flatError<.00001f,c.name+" monitor surface has constant depth");
                for(int i=0;i<flat.Length;i++)Require(Vector2.Distance(lens.ImageUv(flat[i]),new Vector2(uv[i].x,1-uv[i].y))<1e-6f,c.name+" large flat preserves each camera ray");
                Require(Vector2.Distance(mesh.uv[0],uv[0])<1e-6f,c.name+" monitor preserves source texture coordinates");
                surface.SetCurved(true);
                Require(Vector3.Distance(mesh.vertices[0],vertices[0])<1e-6f,c.name+" returning curved restores geometry");
                Require(lens.Visible(lens.Ray(.5f,.5f)),c.name+" capture centre is visible");
                Require(!lens.Visible(lens.Ray(-.01f,.5f)),c.name+" outside left image is hidden");
                Require(!lens.Visible(lens.Ray(.5f,1.01f)),c.name+" outside top image is hidden");
                Require(!lens.Visible(-Vector3.forward)&&!lens.Visible(Vector3.forward*.04f),c.name+" behind/near points hidden");
                if(c.name=="axis_excluded")Require(!lens.Visible(Vector3.forward),"crop does not invent optical-axis coverage");
                Debug.Log($"QUEST_LENS_CASE {c.name} max_ray_vector_error={maxRayError:E3} max_pixel_error={maxPixelError:E3}");
            }
            var wireLegacy=CameraFrame.Parse(File.ReadAllText(Path.GetFullPath("../../runtime/camera-frame-preview.json")));
            Require(wireLegacy.intrinsics==null&&CameraLens.TryCreate(wireLegacy,out _),"real legacy JSON keeps absent lens null");
            Require(wireLegacy.Copy().intrinsics==null,"metadata copy preserves absent lens");
            var empty=wireLegacy.Copy();empty.intrinsics=new CameraIntrinsics();
            Require(!CameraLens.TryCreate(empty.Copy(),out _),"explicit empty JSON calibration is not mistaken for absent lens");
            var legacy=new CameraFrame{width=1920,height=1080,fovy_deg=70,fovx_deg=110};
            Require(CameraLens.TryCreate(legacy,out var fallback),"legacy nominal metadata remains supported");
            Require(Vector3.Distance(fallback.Ray(.2f,.7f),ImmersiveCameraView.Ray(.2f,.7f,70,110))<1e-6f,"legacy rays unchanged");
            var valid=fixture.cases[1].intrinsics;
            foreach(int fault in Enumerable.Range(0,9)) {
                var bad=JsonUtility.FromJson<CameraIntrinsics>(JsonUtility.ToJson(valid));
                if(fault==0)bad.width--;
                if(fault==1)bad.height--;
                if(fault==2)bad.fx=0;
                if(fault==3)bad.fy=float.NaN;
                if(fault==4)bad.cx=float.PositiveInfinity;
                if(fault==5)bad.projection="raw_fisheye";
                if(fault==6)bad.pixel_coordinates="pixel_centres";
                if(fault==7)bad.eye="both";
                if(fault==8)bad.cy=float.NaN;
                var frame=new CameraFrame{width=1920,height=1080,fovx_deg=110,fovy_deg=70,intrinsics=bad};
                Require(!CameraLens.TryCreate(frame,out _),"bad supplied intrinsics fail closed without FOV fallback "+fault);
            }
            var sourceJson=File.ReadAllText(Path.GetFullPath("../../runtime/camera-frame-preview.json"));
            foreach(bool strict in new[]{false,true}) {
                for(int warm=0;warm<20;warm++){if(strict)CameraFrame.Parse(sourceJson);else JsonUtility.FromJson<CameraFrame>(sourceJson);}
                var times=new double[1000];var timer=System.Diagnostics.Stopwatch.StartNew();
                for(int index=0;index<times.Length;index++) {
                    double at=timer.Elapsed.TotalMilliseconds;
                    if(strict)CameraFrame.Parse(sourceJson);else JsonUtility.FromJson<CameraFrame>(sourceJson);
                    times[index]=timer.Elapsed.TotalMilliseconds-at;
                }
                Array.Sort(times);
                Debug.Log($"QUEST_LENS_PARSE_TIMING parser={(strict?"null-preserving":"Unity-inline")} warm_samples=1000 p50_ms={times[500]:F6} p95_ms={times[950]:F6} max_ms={times[999]:F6}; Editor only");
            }
            Debug.Log($"QUEST_LENS_CHECKS_PASSED {checks} calibrated ray/mesh/crop/fault checks; offline only");
        } finally {UnityEngine.Object.DestroyImmediate(surface.gameObject);}
    }
    public static void ProtoProbe() {
        var msg=new FeatherTeleop.Protobuf.ControlMessage{SessionId="serialization-probe",Seq=17,SampleTimeS=123.5,
            CoordinateFrame="unity-left-handed-xyz-metres-xyzw-v1",Source="simulation-validation",
            LeftTracked=true,RightTracked=true,HeadTracked=true,LeftClutch=true,RightClutch=false,Action="calibrate",
            LeftHand=new FeatherTeleop.Protobuf.Pose{XM=1,YM=2,ZM=3,Qx=.1f,Qy=.2f,Qz=.3f,Qw=.927f},
            RightHand=new FeatherTeleop.Protobuf.Pose{XM=-1,YM=2,ZM=3,Qw=1},Head=new FeatherTeleop.Protobuf.Pose{YM=1.7f,Qw=1}};
        string artifacts=Path.GetFullPath(Path.Combine(Application.dataPath,"../../../runtime"));Directory.CreateDirectory(artifacts);
        File.WriteAllBytes(Path.Combine(artifacts,"unity-control-probe.bin"),Google.Protobuf.MessageExtensions.ToByteArray(msg));
        Debug.Log("UNITY_PROTOBUF_PROBE_WRITTEN");
    }
    public static void Preview() {
        var artifacts=Path.GetFullPath("../../runtime");
        var component=new GameObject("Offline 3D verification").AddComponent<QuestTeleop>();component.connectAutomatically=false;
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        object Field(string name)=>typeof(QuestTeleop).GetField(name,flags).GetValue(component);
        void Require(bool good,string message){if(!good)throw new Exception("QUEST_3D_CHECK_FAILED "+message);}
        typeof(QuestTeleop).GetMethod("Start",flags).Invoke(component,null);
        var acceptLease=typeof(QuestTeleop).GetMethod("AcceptLease",flags);
        acceptLease.Invoke(component,new object[]{"recent-lease",100d});
        acceptLease.Invoke(component,new object[]{"delayed-scene-lease",90d});
        Require((string)Field("lease")=="recent-lease","delayed reliable state cannot replace newer freshness token");
        acceptLease.Invoke(component,new object[]{"",101d});
        Require((double)Field("leaseIssuedAt")==100d,"empty token cannot displace valid freshness token");
        var resetCounterState=JsonUtility.FromJson<ServerStatus>("{\"sequence\":0,\"server_time_s\":101,\"lease\":\"next-lease\"}");
        acceptLease.Invoke(component,new object[]{resetCounterState.lease,resetCounterState.server_time_s});
        Require((string)Field("lease")=="next-lease","next fresh token accepted");
        acceptLease.Invoke(component,new object[]{"old-session-lease",100d});
        Require((string)Field("lease")=="next-lease","new session counter reset accepts newer robot time and rejects old session delivery");
        acceptLease.Invoke(component,new object[]{"invalid-time",double.NaN});
        Require((string)Field("lease")=="next-lease","invalid token time rejected");
        var acceptStateTime=typeof(QuestTeleop).GetMethod("AcceptStateTime",flags);
        Require((bool)acceptStateTime.Invoke(component,new object[]{101d}),"first latest-state snapshot accepted");
        Require(!(bool)acceptStateTime.Invoke(component,new object[]{100d}),"out-of-order state cannot move scene backward");
        Require(!(bool)acceptStateTime.Invoke(component,new object[]{101d}),"duplicate state cannot renew feedback freshness");
        Require(!(bool)acceptStateTime.Invoke(component,new object[]{double.NaN}),"invalid state timestamp rejected");
        Require((bool)acceptStateTime.Invoke(component,new object[]{102d}),"newer state accepted");
        var scene=(NativeRobotScene)Field("nativeScene");
        var state=JsonUtility.FromJson<ServerStatus>(File.ReadAllText(Path.Combine(artifacts,"native-scene-preview.json")));
        var head=new TrackedPose{position=new float[]{0,0,0},rotation_xyzw=new float[]{0,0,0,1},tracked=true};
        Require(scene.Apply(state.scene,state.alignment,head,true),"measured scene revision and poses");
        Require(scene.Aligned,"calibrated scene alignment");
        Require(Vector3.Distance(scene.transform.TransformPoint(NativeRobotScene.Position(state.alignment.robot_eye)),Vector3.zero)<.00001f,"robot camera maps to calibrated eye position");
        var left=(WristGrabTarget)Field("leftTarget");var right=(WristGrabTarget)Field("rightTarget");
        var lm=(Transform)Field("leftMarker");var rm=(Transform)Field("rightMarker");
        lm.position=scene.transform.TransformPoint(NativeRobotScene.Position(state.hands.left.position));
        rm.position=scene.transform.TransformPoint(NativeRobotScene.Position(state.hands.right.position));
        Physics.SyncTransforms();left.Step(scene,state.hands.left,lm,true,false,true);right.Step(scene,state.hands.right,rm,true,false,true);
        Physics.SyncTransforms();left.Step(scene,state.hands.left,lm,true,false,true);
        Require(left.Near&&!left.Held,"proximity alone cannot move wrist");
        left.Step(scene,state.hands.left,lm,true,true,true);
        var direct=lm.GetComponent<UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor>();
        var other=rm.GetComponent<UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor>();
        var manager=UnityEngine.Object.FindFirstObjectByType<UnityEngine.XR.Interaction.Toolkit.XRInteractionManager>();
        Require(manager.IsSelectPossible((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left),"matching direct touch and fresh grip permitted");
        Require(!manager.IsSelectPossible((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)other,left),"opposite controller excluded");
        var awakeFlags=System.Reflection.BindingFlags.Instance|System.Reflection.BindingFlags.NonPublic;
        typeof(UnityEngine.XR.Interaction.Toolkit.Interactables.XRGrabInteractable).GetMethod("Awake",awakeFlags).Invoke(left,null);
        typeof(UnityEngine.XR.Interaction.Toolkit.Interactables.XRGrabInteractable).GetMethod("Awake",awakeFlags).Invoke(right,null);
        typeof(UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor).GetMethod("Awake",awakeFlags).Invoke(direct,null);
        typeof(UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor).GetMethod("Awake",awakeFlags).Invoke(other,null);
        left.interactionManager=manager;right.interactionManager=manager;direct.interactionManager=manager;other.interactionManager=manager;
        manager.RegisterInteractable((UnityEngine.XR.Interaction.Toolkit.Interactables.IXRInteractable)left);manager.RegisterInteractable((UnityEngine.XR.Interaction.Toolkit.Interactables.IXRInteractable)right);
        manager.RegisterInteractor((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRInteractor)direct);manager.RegisterInteractor((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRInteractor)other);
        var initial=left.transform.position;
        manager.SelectEnter((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left);
        Require(left.Held&&Vector3.Distance(left.transform.position,initial)<.00001f,"direct grab enters without target jump");
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        var cubeStart=left.transform.position;var rotationStart=left.transform.rotation;
        var movement=new Vector3(.04f,.02f,.03f);lm.position+=movement;
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        Require(Vector3.Distance(left.transform.position,cubeStart+movement)<.001f,"selected cube follows controller translation");
        var turn=Quaternion.Euler(0,0,20);lm.rotation=turn*lm.rotation;
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        Require(Quaternion.Angle(left.transform.rotation,turn*rotationStart)<.1f,"selected cube preserves controller roll");
        var exported=scene.TargetPose(left.transform);var recovered=new GameObject("Pose round trip").transform;
        scene.Place(recovered,exported.position,exported.rotation_xyzw);
        Require(Vector3.Distance(recovered.position,left.transform.position)<.00001f&&Quaternion.Angle(recovered.rotation,left.transform.rotation)<.01f,"absolute cube target frame round trip");
        UnityEngine.Object.DestroyImmediate(recovered.gameObject);
        Require(left.useDynamicAttach&&left.matchAttachPosition&&left.matchAttachRotation&&!left.throwOnDetach,"grab preserves pose offset and has no throw");
        Require(!left.Step(scene,state.hands.left,lm,false,true,true)&&!left.Held,"tracking loss force releases");
        left.Step(scene,state.hands.left,lm,true,true,true);
        Require(!manager.IsSelectPossible((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left),"held-button tracking recovery cannot re-grab");
        left.Step(scene,state.hands.left,lm,true,false,true);left.Step(scene,state.hands.left,lm,true,true,true);
        Require(manager.IsSelectPossible((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left),"fresh re-grab allowed");
        left.Step(scene,state.hands.left,lm,true,true,false);
        Require(!left.Armed&&!left.Held,"disabled or stale feedback blocks grab");
        right.Step(scene,state.hands.right,rm,true,true,true);
        Require(manager.IsSelectPossible((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)other,right),"right direct grab independent");
        state.alignment.motion_scale=1.5f;scene.SetAlignment(state.alignment);
        var a=scene.transform.TransformPoint(new Vector3(0,0,0));var b=scene.transform.TransformPoint(new Vector3(.15f,0,0));
        Require(Mathf.Abs(Vector3.Distance(a,b)-.1f)<.00001f,"15 cm robot displacement displays as 10 cm at gain 1.5");
        state.alignment.motion_scale=1;scene.SetAlignment(state.alignment);
        left.Step(scene,state.hands.left,lm,true,false,true);right.Step(scene,state.hands.right,rm,true,false,true);
        ((UnityEngine.UI.Text)Field("connectionText")).text="OFFLINE PREVIEW / NO ROBOT CONTROL";
        ((UnityEngine.UI.Text)Field("statusText")).text="Touch matching 3D cube; side grip moves its wrist";
        var camera=Camera.main;camera.stereoTargetEye=StereoTargetEyeMask.None;camera.fieldOfView=95;camera.transform.position=Vector3.zero;camera.transform.rotation=Quaternion.Euler(28,0,0);
        var stamp=new GameObject("Offline evidence",typeof(Canvas));stamp.GetComponent<Canvas>().renderMode=RenderMode.ScreenSpaceCamera;stamp.GetComponent<Canvas>().worldCamera=camera;stamp.GetComponent<Canvas>().planeDistance=.1f;stamp.GetComponent<Canvas>().sortingOrder=100;
        var stampLabel=new GameObject("Offline label",typeof(RectTransform),typeof(UnityEngine.UI.Text));stampLabel.transform.SetParent(stamp.transform,false);
        var stampRect=stampLabel.GetComponent<RectTransform>();stampRect.anchorMin=stampRect.anchorMax=new Vector2(.5f,1);stampRect.anchoredPosition=new Vector2(0,-30);stampRect.sizeDelta=new Vector2(1000,50);
        var stampText=stampLabel.GetComponent<UnityEngine.UI.Text>();stampText.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");stampText.fontSize=26;stampText.alignment=TextAnchor.MiddleCenter;stampText.text="OFFLINE 3D PREVIEW / NO ROBOT CONNECTION";stampText.color=Color.white;
        var target=new RenderTexture(1200,1000,24);camera.targetTexture=target;Canvas.ForceUpdateCanvases();camera.Render();
        RenderTexture.active=target;var picture=new Texture2D(1200,1000,TextureFormat.RGB24,false);picture.ReadPixels(new Rect(0,0,1200,1000),0,0);picture.Apply();
        File.WriteAllBytes(Path.Combine(artifacts,"quest-native-3d-preview.png"),picture.EncodeToPNG());
        camera.targetTexture=null;RenderTexture.active=null;UnityEngine.Object.DestroyImmediate(target);UnityEngine.Object.DestroyImmediate(picture);
        Debug.Log("QUEST_3D_CHECKS_PASSED scene revision, measured transforms, camera alignment, proximity, matching direct grab, opposite-side refusal, no grab jump, tracking loss, held-button recovery, re-grab, stale refusal, independent right grip, reciprocal scale; offline only");
        CameraChecks(component,artifacts);
        UnityEngine.Object.DestroyImmediate(component.gameObject);
    }
    static void CameraChecks(QuestTeleop component,string artifacts) {
        var flags=System.Reflection.BindingFlags.NonPublic|System.Reflection.BindingFlags.Instance;
        object Field(string name)=>typeof(QuestTeleop).GetField(name,flags).GetValue(component);
        void Set(string name,object value)=>typeof(QuestTeleop).GetField(name,flags).SetValue(component,value);
        void Require(bool ok,string reason){if(!ok)throw new Exception("QUEST_CAMERA_CHECK_FAILED "+reason);}
        var frame=CameraFrame.Parse(File.ReadAllText(Path.Combine(artifacts,"camera-frame-preview.json")));
        var align=new SceneAlignment{head_origin=new float[3],head_rotation_xyzw=new float[]{0,0,0,1},motion_scale=1,calibration_sequence=1};
        var head=new TrackedPose{position=new float[3],rotation_xyzw=new float[]{0,0,0,1},tracked=true};
        var scene=(NativeRobotScene)Field("nativeScene");var image=(Transform)Field("cameraImage");
        Require(scene.ApplyCamera(frame,align,head,true,false),"camera/base pose metadata accepted");
        scene.PlaceImage(image);var windowRotation=image.rotation;
        var left=(WristGrabTarget)Field("leftTarget");var marker=(Transform)Field("leftMarker");
        var wrist=new WristStatus{position=frame.left.position,rotation_xyzw=frame.left.rotation_xyzw,target=frame.left.position,target_rotation_xyzw=frame.left.rotation_xyzw};
        scene.Place(marker,wrist.position,wrist.rotation_xyzw);left.Step(scene,wrist,marker,true,false,true,wrist);Physics.SyncTransforms();left.Step(scene,wrist,marker,true,true,true,wrist);
        var optical=Quaternion.LookRotation(NativeRobotScene.Position(frame.camera.forward),NativeRobotScene.Position(frame.camera.up));
        var inCamera=Quaternion.Inverse(optical)*(NativeRobotScene.Position(wrist.position)-NativeRobotScene.Position(frame.camera.position));
        var expectedUv=new Vector2(.5f+inCamera.x/inCamera.z/(2*Mathf.Tan(frame.fovx_deg*Mathf.Deg2Rad/2)),.5f-inCamera.y/inCamera.z/(2*Mathf.Tan(frame.fovy_deg*Mathf.Deg2Rad/2)));
        Require(Mathf.Abs(scene.DisplayFovy-frame.fovy_deg)<.001f,"camera FOV is not reduced to fit a monitor");
        Require(Vector3.Distance(left.transform.position,scene.transform.TransformPoint(NativeRobotScene.Position(wrist.position)))<.00001f,"wrist cube uses measured camera origin and true scaled depth");
        var edge=ImmersiveCameraView.Ray(1,.5f,frame.fovy_deg,frame.fovx_deg);
        Require(Mathf.Abs(Mathf.Atan2(edge.x,edge.z)*Mathf.Rad2Deg-frame.fovx_deg/2)<.001f,"image edge spans exact camera horizontal FOV");
        float screenHeight=2*NativeRobotScene.ImageDistance*Mathf.Tan(scene.DisplayFovy*Mathf.Deg2Rad/2);
        var onPlane=left.transform.position*(NativeRobotScene.ImageDistance/left.transform.position.z);
        var displayUv=new Vector2(.5f+onPlane.x/(2*NativeRobotScene.ImageDistance*Mathf.Tan(frame.fovx_deg*Mathf.Deg2Rad/2)),.5f-onPlane.y/screenHeight);
        Require(Vector2.Distance(displayUv,expectedUv)<.00001f,"3D cube center matches the rendered camera wrist pixel");
        var direct=marker.GetComponent<UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor>();
        var manager=UnityEngine.Object.FindFirstObjectByType<UnityEngine.XR.Interaction.Toolkit.XRInteractionManager>();
        Require(manager.IsSelectPossible((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left),"matching controller can touch and grab camera cube");
        manager.SelectEnter((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left);
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        var initial=left.Goal(scene);
        left.Step(scene,wrist,marker,true,true,true,wrist);
        Require(!left.GetComponent<Renderer>().enabled,"held acquisition ring is hidden at local controller");
        Require(Vector3.Distance(NativeRobotScene.Position(initial.position),NativeRobotScene.Position(wrist.position))<.00001f,"camera-depth handle grabs measured base-frame wrist without jump");
        marker.position+=new Vector3(.02f,.01f,.03f);var turn=Quaternion.AngleAxis(10,Vector3.forward);marker.rotation=turn*marker.rotation;
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        var moved=left.Goal(scene);
        Require(Vector3.Distance(NativeRobotScene.Position(moved.position),NativeRobotScene.Position(initial.position))>.025f,"camera handle controller motion drives three-dimensional goal");
        Require(Mathf.Abs(Quaternion.Angle(NativeRobotScene.Rotation(moved.rotation_xyzw),NativeRobotScene.Rotation(initial.rotation_xyzw))-10)<.1f,"camera handle preserves roll");
        head.rotation_xyzw=new float[]{0,Mathf.Sin(.2f),0,Mathf.Cos(.2f)};
        scene.ApplyCamera(frame,align,head,true,false);scene.PlaceImage(image);
        Require(Quaternion.Angle(windowRotation,image.rotation)<.001f,"stick camera window does not follow physical head turn");
        scene.ApplyCamera(frame,align,head,true,true);scene.PlaceImage(image);
        Require(Quaternion.Angle(windowRotation,image.rotation)<.001f,"head turn reprojects locally without dragging delayed camera image");
        var changedCamera=frame.Copy();
        var cameraPan=Quaternion.AngleAxis(5,Vector3.forward);
        var cf=cameraPan*new Vector3(frame.camera.forward[0],frame.camera.forward[1],frame.camera.forward[2]);var cu=cameraPan*new Vector3(frame.camera.up[0],frame.camera.up[1],frame.camera.up[2]);
        changedCamera.camera.forward=new[]{cf.x,cf.y,cf.z};changedCamera.camera.up=new[]{cu.x,cu.y,cu.z};
        scene.ApplyCamera(changedCamera,align,head,true,true);scene.PlaceImage(image);
        Require(Quaternion.Angle(windowRotation,image.rotation)>4.9f,"capture motor orientation moves image rays in head mode");
        var surface=(ImmersiveCameraView)Field("immersiveView");
        var heldBeforeToggle=left.Goal(scene);
        var imagePose=image.localToWorldMatrix;
        var alignBefore=scene.Aligned;
        var actionsBefore=((System.Collections.Generic.Queue<string>)Field("actions")).Count;
        typeof(QuestTeleop).GetMethod("ToggleCameraSurface",flags).Invoke(component,null);
        Require(!surface.Curved,"right-stick surface handler switches to monitor");
        Require(image.localToWorldMatrix==imagePose&&scene.Aligned==alignBefore,"surface toggle preserves image pose and calibration");
        Require(((System.Collections.Generic.Queue<string>)Field("actions")).Count==actionsBefore,"surface toggle queues no robot action");
        var heldAfterToggle=left.Goal(scene);
        Require(Vector3.Distance(NativeRobotScene.Position(heldBeforeToggle.position),NativeRobotScene.Position(heldAfterToggle.position))<1e-6f&&Quaternion.Angle(NativeRobotScene.Rotation(heldBeforeToggle.rotation_xyzw),NativeRobotScene.Rotation(heldAfterToggle.rotation_xyzw))<.001f,"surface toggle preserves held wrist target");
        var zedFrame=new CameraFrame{width=1920,height=1200,fovx_deg=104.9725f,fovy_deg=78.29885f};
        Require(CameraLens.TryCreate(zedFrame,out var zedLens),"current ZED X lens accepted");
        var cornerRay=zedLens.Ray(1,1);
        surface.SetLens(zedLens);surface.SetCurved(false);
        var flatCorner=surface.SurfacePoint(1,1);
        Require(Vector3.Angle(flatCorner,cornerRay)<.02f,"large flat retains full ZED X angular coverage");
        var click=(UnityEngine.InputSystem.InputAction)Field("surfaceToggle");
        Require(click.bindings[0].path=="<XRController>{RightHand}/thumbstickClicked","surface toggle uses right thumbstick click");
        Require(!((Transform)Field("rightAim")).GetComponent<UnityEngine.XR.Interaction.Toolkit.Interactors.XRRayInteractor>().enableUIInteraction,"right click cannot activate a menu button");
        Require(((Transform)Field("leftAim")).GetComponent<UnityEngine.XR.Interaction.Toolkit.Interactors.XRRayInteractor>().enableUIInteraction,"left-stick menu remains available");
        typeof(QuestTeleop).GetMethod("ToggleCameraSurface",flags).Invoke(component,null);
        Require(surface.Curved,"second surface press restores curved");
        var stable=left.Goal(scene);
        Require(Vector3.Distance(NativeRobotScene.Position(stable.position),NativeRobotScene.Position(moved.position))<.00001f&&Quaternion.Angle(NativeRobotScene.Rotation(stable.rotation_xyzw),NativeRobotScene.Rotation(moved.rotation_xyzw))<.01f,"view/head mode changes cannot pull a held wrist goal");

        left.Step(scene,wrist,marker,true,false,true,wrist);
        Require(scene.ApplyCamera(frame,align,head,true,false),"monitor comparison uses exact source frame");scene.PlaceImage(image);
        typeof(QuestTeleop).GetMethod("ToggleCameraSurface",flags).Invoke(component,null);
        var stationaryMonitor=image.rotation;
        Require(scene.ApplyCamera(changedCamera,align,head,true,true),"monitor accepts head-camera motor frame");scene.PlaceImage(image);
        Require(Quaternion.Angle(image.rotation,stationaryMonitor)<.001f,"A mode switch preserves displayed pose in both shapes");
        Require(scene.ApplyCamera(frame,align,head,true,false),"restore exact monitor capture");scene.PlaceImage(image);
        scene.Place(marker,wrist.position,wrist.rotation_xyzw);
        left.Step(scene,wrist,marker,true,false,true,wrist);Physics.SyncTransforms();
        var actualMonitor=image.InverseTransformPoint(left.transform.position);
        var opticalPoint=Quaternion.Inverse(optical)*(NativeRobotScene.Position(wrist.position)-NativeRobotScene.Position(frame.camera.position));
        var sourcePixel=new Vector2(.5f+opticalPoint.x/opticalPoint.z/(2*Mathf.Tan(frame.fovx_deg*Mathf.Deg2Rad/2)),.5f-opticalPoint.y/opticalPoint.z/(2*Mathf.Tan(frame.fovy_deg*Mathf.Deg2Rad/2)));
        var monitorExpected=Quaternion.Inverse(image.rotation)*(scene.transform.TransformPoint(NativeRobotScene.Position(wrist.position))-image.position);
        Require(Vector3.Distance(actualMonitor,monitorExpected)<1e-5f,"large flat cube retains measured wrist depth");
        Require(Mathf.Abs(left.transform.localScale.x-.09f)<1e-6f,"both views retain reachable cube size");
        left.Step(scene,wrist,marker,true,true,true,wrist);
        Require(manager.IsSelectPossible((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left),"monitor handle can be grabbed by corresponding controller");
        manager.SelectEnter((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left);
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        var monitorStart=left.Goal(scene);
        Require(Vector3.Distance(NativeRobotScene.Position(monitorStart.position),NativeRobotScene.Position(wrist.position))<1e-5f,"monitor grab starts at actual robot wrist without jump");
        marker.position+=new Vector3(.02f,.01f,.03f);marker.rotation=Quaternion.AngleAxis(10,Vector3.forward)*marker.rotation;
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        var monitorMoved=left.Goal(scene);
        Require(Vector3.Distance(NativeRobotScene.Position(monitorMoved.position),NativeRobotScene.Position(monitorStart.position))>.025f,"monitor grab controls 3D robot motion");
        Require(Mathf.Abs(Quaternion.Angle(NativeRobotScene.Rotation(monitorStart.rotation_xyzw),NativeRobotScene.Rotation(monitorMoved.rotation_xyzw))-10)<.1f,"monitor grab preserves roll");
        typeof(QuestTeleop).GetMethod("ToggleCameraSurface",flags).Invoke(component,null);
        var backImmersive=left.Goal(scene);
        Require(Vector3.Distance(NativeRobotScene.Position(backImmersive.position),NativeRobotScene.Position(monitorMoved.position))<1e-5f,"switching back while held preserves monitor robot target");
        left.Step(scene,wrist,marker,true,false,true,wrist);
        left.Step(scene,wrist,marker,true,false,true,wrist);
        Require(Mathf.Abs(left.transform.localScale.x-.09f)<1e-6f,"released immersive handle restores full size");

        left.Step(scene,wrist,marker,true,false,true,wrist);Require(!left.Held,"camera grip release holds instead of throwing");
        scene.Place(marker,wrist.position,wrist.rotation_xyzw);left.Step(scene,wrist,marker,true,false,true,wrist);Physics.SyncTransforms();left.Step(scene,wrist,marker,true,true,true,wrist);
        manager.SelectEnter((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left);
        var regrab=left.Goal(scene);Require(Vector3.Distance(NativeRobotScene.Position(regrab.position),NativeRobotScene.Position(wrist.position))<.00001f,"camera-mode re-grab rebases without jump");
        var missing=frame.Copy();missing.camera=null;
        Require(!scene.ApplyCamera(missing,align,head,true,true),"missing camera geometry fails closed");
        left.Step(scene,wrist,marker,true,true,false,wrist);Require(!left.Held,"lost paired feedback releases camera grip");

        var recoveryAge=typeof(QuestTeleop).GetMethod("RecoveryAge",System.Reflection.BindingFlags.Static|System.Reflection.BindingFlags.NonPublic);
        double RecoverAge(double local,double remote)=>(double)recoveryAge.Invoke(null,new object[]{local,remote});
        Require(System.Math.Abs(RecoverAge(.2,double.PositiveInfinity)-.2)<1e-12,"cleared reconnect clock uses retained local feedback age for grip recovery");
        Require(System.Math.Abs(RecoverAge(.2,double.NaN)-.2)<1e-12,"missing reconnect metadata cannot prematurely cancel retained grip");
        Require(System.Math.Abs(RecoverAge(.2,.7)-.7)<1e-12,"known remote age contributes to two second recovery deadline");
        Require(RecoverAge(-.2,-.1)==0,"grip recovery age cannot be negative");
        // Exercise the actual XR selection and goal path across timed feedback gaps.
        void GrabForRecovery() {
            Require(scene.ApplyCamera(frame,align,head,true,true),"recovery fixture camera ready");
            scene.Place(marker,wrist.position,wrist.rotation_xyzw);
            left.Step(scene,wrist,marker,true,false,true,wrist);Physics.SyncTransforms();
            left.Step(scene,wrist,marker,true,true,true,wrist);
            manager.SelectEnter((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left);
            Require(left.Held,"recovery starts from an actual selected cube");
        }
        GrabForRecovery();
        Require(!left.Step(scene,wrist,marker,true,true,false,wrist,true,100,.25)&&left.Held&&left.Recovering,"short gap holds motion without releasing selected grip");
        Require(left.IsSelectableBy((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct),"XR manager retains the existing suspended selection");
        marker.position+=new Vector3(.3f,-.2f,.1f);marker.rotation=Quaternion.AngleAxis(45,Vector3.forward)*marker.rotation;
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        var measured=new WristStatus{position=new[]{wrist.position[0]+.001f,wrist.position[1],wrist.position[2]},rotation_xyzw=wrist.rotation_xyzw};
        var recoveryIntent=left.Goal(scene);
        Require(left.Step(scene,wrist,marker,true,true,true,measured,true,101.74)&&left.Held&&!left.Recovering,"gap below two seconds automatically resumes held grip");
        var resumed=left.Goal(scene);
        Require(Vector3.Distance(NativeRobotScene.Position(resumed.position),NativeRobotScene.Position(recoveryIntent.position))<1e-5f,"recovery retains controller translation accumulated during gap");
        Require(Quaternion.Angle(NativeRobotScene.Rotation(resumed.rotation_xyzw),NativeRobotScene.Rotation(recoveryIntent.rotation_xyzw))<.01f,"recovery retains controller roll accumulated during gap");
        left.Step(scene,wrist,marker,true,false,true,wrist);
        GrabForRecovery();
        left.Step(scene,wrist,marker,true,true,false,wrist,true,200);
        Require(!left.Step(scene,wrist,marker,true,true,false,wrist,true,201.001)&&left.Held&&left.Recovering,"held grip survives more than one second without motion");
        Require(!left.Step(scene,wrist,marker,true,true,false,wrist,true,201.999)&&left.Held&&left.Recovering,"held grip survives 1999 ms without motion");
        left.Step(scene,wrist,marker,true,true,true,wrist,true,202);
        Require(!left.Held&&!left.CanMove&&!left.Armed&&left.NeedsRegrab,"exactly two seconds detaches and requires fresh grab before movement");
        var parked=new GameObject("Expected parked hand").transform;scene.Place(parked,wrist.position,wrist.rotation_xyzw);
        Require(Vector3.Distance(left.transform.position,parked.position)<1e-5f,"expired cube returns to the captured robot hand immediately");
        left.Step(scene,wrist,marker,true,true,true,wrist,true,202.1);Require(!left.Armed&&!left.CanMove&&left.NeedsRegrab,"continued held button cannot re-grab after timeout");
        var timedOutPosition=left.transform.position;
        marker.position+=new Vector3(.1f,-.1f,.2f);
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        Require(!left.Step(scene,wrist,marker,true,true,true,wrist,true,210)&&!left.Held&&left.GetComponent<Renderer>().enabled&&!left.CanMove,"ten-second gap cannot restore expired selection");
        Require(Vector3.Distance(left.transform.position,timedOutPosition)<1e-5f,"expired cube stops following subsequent controller motion");
        Require(!left.IsSelectableBy((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct),"held button cannot select expired cube again");
        left.Step(scene,wrist,marker,true,true,false,wrist,true,211);
        Require(!left.Step(scene,wrist,marker,true,true,true,wrist,true,211.1)&&left.NeedsRegrab&&!left.CanMove,"another short outage cannot revive an expired grab");
        var savedSampleLeft=Field("sampleLeft");var savedSampleRight=Field("sampleRight");var savedSampleHead=Field("sampleHead");
        var savedConnected=Field("connected");var savedAllowed=Field("sampleAllowed");var savedNext=Field("nextSample");var savedOrigin=Field("originChanged");
        Set("sampleLeft",new TrackedPose{tracked=true});Set("sampleRight",new TrackedPose{tracked=true});Set("sampleHead",head);
        Set("connected",true);Set("sampleAllowed",true);Set("nextSample",0d);Set("originChanged",false);
        typeof(QuestTeleop).GetMethod("LateUpdate",flags).Invoke(component,null);
        var blockedPacket=(PosePacket)Field("outgoing");
        Require(blockedPacket!=null&&!blockedPacket.left.clutch,"actual late sender cannot revive an expired visual grab");
        Set("sampleLeft",savedSampleLeft);Set("sampleRight",savedSampleRight);Set("sampleHead",savedSampleHead);
        Set("connected",savedConnected);Set("sampleAllowed",savedAllowed);Set("nextSample",savedNext);Set("originChanged",savedOrigin);Set("outgoing",null);
        var alpha=left.GetComponent<Renderer>().sharedMaterial.color;
        Require(alpha.b>alpha.r,"expired left cube returns to its normal hand color instead of orange");
        left.Step(scene,wrist,marker,true,false,true,wrist,true,210.1);Require(!left.Held,"release ends expired attachment");
        Require(!left.NeedsRegrab,"fresh release clears expired re-grab state");
        GrabForRecovery();typeof(QuestTeleop).GetMethod("QueueAction",flags).Invoke(component,new object[]{"calibrate"});
        Require(!left.Held&&!left.CanMove,"explicit recenter cancels the held selection");
        Require(Vector3.Distance(left.transform.position,parked.position)<1e-5f,"explicit recenter parks the cube at the robot hand");
        UnityEngine.Object.DestroyImmediate(parked.gameObject);
        GrabForRecovery();left.Step(scene,wrist,marker,true,true,false,wrist,true,300);
        left.Step(scene,wrist,marker,true,false,false,wrist,true,300.1);Require(!left.Held,"release during a network gap cancels retained grip");
        GrabForRecovery();left.Step(scene,wrist,marker,true,true,false,wrist,true,400);
        left.Step(scene,wrist,marker,false,true,false,wrist,true,400.1);Require(!left.Held,"tracking loss cancels retained grip immediately");
        GrabForRecovery();left.Step(scene,wrist,marker,true,true,false,wrist,true,500);
        left.Step(scene,wrist,marker,true,true,false,wrist,false,500.1);Require(!left.Held,"operator Stop cancels retained grip immediately");

        int attachmentChecks=0;
        foreach(string side in new[]{"left","right"}) {
            var handle=(WristGrabTarget)Field(side+"Target");
            var hand=(Transform)Field(side+"Marker");
            var interactor=hand.GetComponent<UnityEngine.XR.Interaction.Toolkit.Interactors.XRDirectInteractor>();
            var source=side=="left"?frame.left:frame.right;
            var observedWrist=new WristStatus{position=source.position,rotation_xyzw=source.rotation_xyzw};
            foreach(bool monitorMode in new[]{false,true}) {
                scene.ResetAlignment();head.position=new float[3];head.rotation_xyzw=new float[]{0,0,0,1};
                Require(scene.ApplyCamera(frame,align,head,true,false),"attachment fixture camera valid");
                scene.Place(hand,source.position,source.rotation_xyzw);
                handle.Step(scene,observedWrist,hand,true,false,true,observedWrist);Physics.SyncTransforms();
                handle.Step(scene,observedWrist,hand,true,true,true,observedWrist);
                manager.SelectEnter((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)interactor,handle);
                handle.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
                var origin=hand.position;var orientation=hand.rotation;
                var offset=hand.InverseTransformPoint(handle.transform.position);
                var relative=Quaternion.Inverse(hand.rotation)*handle.transform.rotation;
                for(int axis=0;axis<3;axis++)foreach(int sign in new[]{-1,1})foreach(float distance in new[]{.05f,.2f,.5f}) {
                    var direction=axis==0?Vector3.right:axis==1?Vector3.up:Vector3.forward;
                    hand.position=origin+direction*sign*distance;
                    hand.rotation=Quaternion.AngleAxis(sign*distance*240,direction)*orientation;
                    handle.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
                    var goalBefore=handle.Goal(scene);
                    head.position=new[]{sign*.12f,.08f,0f};head.rotation_xyzw=new[]{0f,Mathf.Sin(.3f),0f,Mathf.Cos(.3f)};
                    scene.ApplyCamera(changedCamera,align,head,true,true);
                    var outside=new WristStatus{position=new[]{source.position[0],source.position[1]+100f,source.position[2]},rotation_xyzw=source.rotation_xyzw};
                    Require(!scene.Visible(outside.position),"measured wrist fixture outside capture");
                    Require(handle.Step(scene,outside,hand,true,true,true,observedWrist,true,600+attachmentChecks*.001),"held cube survives measured wrist outside capture");
                    Require(!handle.GetComponent<Renderer>().enabled&&handle.GetComponent<Collider>().enabled,"held acquisition ring hidden but interaction retained");
                    Require(Vector3.Distance(handle.transform.position,hand.TransformPoint(offset))<.0001f,"fast XYZ translation retains controller attach offset");
                    Require(Quaternion.Angle(handle.transform.rotation,hand.rotation*relative)<.05f,"fast signed roll pitch yaw retains attach rotation");
                    var goalAfter=handle.Goal(scene);
                    Require(Vector3.Distance(NativeRobotScene.Position(goalBefore.position),NativeRobotScene.Position(goalAfter.position))<1e-5f,"camera/head movement does not change held command");
                    Require(Quaternion.Angle(NativeRobotScene.Rotation(goalBefore.rotation_xyzw),NativeRobotScene.Rotation(goalAfter.rotation_xyzw))<.05f,"camera/head movement does not rotate held command");
                    attachmentChecks++;
                }
                // Display a held cube locally while feedback is missing, but send no motion.
                handle.Step(scene,observedWrist,hand,true,true,false,observedWrist,true,800);
                var beforeRecovery=handle.transform.position;
                hand.position+=new Vector3(.1f,-.2f,.05f);
                handle.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
                Require(!handle.Step(scene,observedWrist,hand,true,true,false,observedWrist,true,800.2)&&handle.Held&&!handle.GetComponent<Renderer>().enabled,"short network gap retains hidden local attachment without motion");
                var attachedBeforeResume=handle.transform.position;var retainedIntent=handle.Goal(scene);
                Require(handle.Step(scene,observedWrist,hand,true,true,true,observedWrist,true,800.3),"short gap resumes retained target");
                Require(Vector3.Distance(handle.transform.position,attachedBeforeResume)<1e-5f,"recovery cannot drop visible cube onto measured wrist");
                Require(Vector3.Distance(NativeRobotScene.Position(handle.Goal(scene).position),NativeRobotScene.Position(retainedIntent.position))<1e-5f,"recovery retains accumulated motion without visual jump");
                handle.Step(scene,observedWrist,hand,true,false,true,observedWrist);
                Require(!handle.Held,"release still ends selection");
            }
        }
        scene.ResetAlignment();head.position=new float[3];head.rotation_xyzw=new float[]{0,0,0,1};scene.ApplyCamera(frame,align,head,true,false);
        Debug.Log("QUEST_ATTACHMENT_CHECKS_PASSED "+attachmentChecks+" signed XYZ/rotation/size cases, both hands, both views, camera/head changes, two-second boundary/tracking/Stop tests retained");

        var calibrated=frame.Copy();
        var lenses=JsonUtility.FromJson<LensFixtures>(File.ReadAllText(Path.GetFullPath("../../docs/evidence/camera-lens-fixture.json")));
        calibrated.intrinsics=lenses.cases[1].intrinsics;
        calibrated.width=calibrated.intrinsics.width;calibrated.height=calibrated.intrinsics.height;
        Require(CameraLens.TryCreate(calibrated,out var calibratedLens),"explicit rectified intrinsics accepted");
        scene.ResetAlignment();Require(scene.ApplyCamera(calibrated,align,head,true,false),"native scene accepts same explicit lens as image");
        scene.PlaceImage(image);
        float[] RobotPoint(Vector3 cameraPoint) {
            var p=optical*cameraPoint+NativeRobotScene.Position(frame.camera.position);
            return new[]{p.z,-p.x,p.y};
        }
        Require(scene.Visible(RobotPoint(calibratedLens.Ray(.99f,.5f)*2)),"wrist near asymmetric right capture edge stays visible");
        Require(!scene.Visible(RobotPoint(calibratedLens.Ray(1.01f,.5f)*2)),"wrist beyond asymmetric edge stays hidden");
        var axisHandle=new GameObject("Offline optical-axis handle").transform;
        try {
            scene.Place(axisHandle,RobotPoint(Vector3.forward*2),new float[]{0,0,0,1});
            var local=Quaternion.Inverse(image.rotation)*(axisHandle.position-NativeRobotScene.TrackingPosition(head.position));
            var actual=calibratedLens.ImageUv(local);
            var expected=new Vector2(calibrated.intrinsics.cx/calibrated.width,calibrated.intrinsics.cy/calibrated.height);
            Require(Vector2.Distance(actual,expected)<1e-6f,"camera-origin 3D handle projects to calibrated principal point");
        } finally {UnityEngine.Object.DestroyImmediate(axisHandle.gameObject);}
        calibrated.intrinsics=lenses.cases[3].intrinsics;calibrated.width=calibrated.intrinsics.width;calibrated.height=calibrated.intrinsics.height;
        Require(scene.ApplyCamera(calibrated,align,head,true,false),"native cropped capture accepted");
        Require(!scene.Visible(RobotPoint(Vector3.forward*2)),"native crop hides optical axis outside captured coverage");
        calibrated.intrinsics.fx=0;
        Require(!scene.ApplyCamera(calibrated,align,head,true,false),"native invalid calibration blocks scene readiness");
        scene.ResetAlignment();Require(scene.ApplyCamera(frame,align,head,true,false),"legacy nominal scene restores after calibration fault");

        // The SDK upload buffer, not the last producer callback, identifies
        // the pixels. Distinct native buffer objects may reuse memory addresses.
        var info1=new LiveKit.Proto.VideoBufferInfo{Width=960,Height=600,DataPtr=123};var info2=info1.Clone();
        var receive=typeof(QuestTeleop).GetMethod("ReceiveVideoFrame",flags);
        receive.Invoke(component,new object[]{new LiveKit.VideoFrame(info1,1,(LiveKit.Proto.VideoRotation)0,new LiveKit.Proto.FrameMetadata{FrameId=11})});
        receive.Invoke(component,new object[]{new LiveKit.VideoFrame(info2,2,(LiveKit.Proto.VideoRotation)0,new LiveKit.Proto.FrameMetadata{FrameId=12})});
        var ids=(System.Collections.Concurrent.ConcurrentDictionary<LiveKit.Proto.VideoBufferInfo,long>)Field("decodedFrames");
        Require(ids[info1]==11&&ids[info2]==12,"uploaded-buffer identity preserves exact frame IDs despite reused addresses");

        head.rotation_xyzw=new float[]{0,0,0,1};scene.ResetAlignment();scene.ApplyCamera(frame,align,head,true,false);scene.PlaceImage(image);
        Set("displayCameraFrame",frame);Set("videoFov",scene.DisplayFovy);Set("robotMode",true);
        typeof(QuestTeleop).GetMethod("SizeVideo",flags).Invoke(component,null);
        var photo=new Texture2D(2,2);photo.LoadImage(File.ReadAllBytes(Path.Combine(artifacts,"camera-preview.jpg")));((UnityEngine.UI.RawImage)Field("robotView")).texture=photo;((ImmersiveCameraView)Field("immersiveView")).SetTexture(photo);
        var right=(WristGrabTarget)Field("rightTarget");var rm=(Transform)Field("rightMarker");var rw=new WristStatus{position=frame.right.position,rotation_xyzw=frame.right.rotation_xyzw};
        scene.Place(marker,wrist.position,wrist.rotation_xyzw);scene.Place(rm,rw.position,rw.rotation_xyzw);left.Step(scene,wrist,marker,true,false,true,wrist);right.Step(scene,rw,rm,true,false,true,rw);
        ((UnityEngine.UI.Text)Field("connectionText")).text="OFFLINE CAMERA PREVIEW";((UnityEngine.UI.Text)Field("statusText")).text="No live connection or physical controller input";
        var camera=Camera.main;camera.transform.rotation=Quaternion.identity;camera.fieldOfView=95;
        typeof(QuestTeleop).GetMethod("PlacePanel",flags).Invoke(component,null);
        foreach(var label in UnityEngine.Object.FindObjectsByType<UnityEngine.UI.Text>(FindObjectsSortMode.None))
            if(label.text=="OFFLINE 3D PREVIEW / NO ROBOT CONNECTION")label.text="OFFLINE CAMERA PREVIEW / NO ROBOT CONNECTION";
        var target=new RenderTexture(1400,1100,24);camera.targetTexture=target;Canvas.ForceUpdateCanvases();camera.Render();RenderTexture.active=target;
        var picture=new Texture2D(1400,1100,TextureFormat.RGB24,false);picture.ReadPixels(new Rect(0,0,1400,1100),0,0);picture.Apply();File.WriteAllBytes(Path.Combine(artifacts,"quest-camera-preview.png"),picture.EncodeToPNG());
        typeof(QuestTeleop).GetMethod("ToggleCameraSurface",flags).Invoke(component,null);
        scene.Place(left.transform,wrist.position,wrist.rotation_xyzw);scene.Place(right.transform,rw.position,rw.rotation_xyzw);
        left.transform.localScale=right.transform.localScale=Vector3.one*scene.HandleSize;
        camera.Render();picture.ReadPixels(new Rect(0,0,1400,1100),0,0);picture.Apply();
        File.WriteAllBytes(Path.Combine(artifacts,"quest-camera-flat-preview.png"),picture.EncodeToPNG());
        typeof(QuestTeleop).GetMethod("ToggleCameraSurface",flags).Invoke(component,null);
        scene.Place(left.transform,wrist.position,wrist.rotation_xyzw);scene.Place(right.transform,rw.position,rw.rotation_xyzw);
        left.transform.localScale=right.transform.localScale=Vector3.one*scene.HandleSize;
        camera.transform.rotation=Quaternion.Euler(15,35,0);
        camera.Render();picture.ReadPixels(new Rect(0,0,1400,1100),0,0);picture.Apply();
        File.WriteAllBytes(Path.Combine(artifacts,"quest-camera-curved-edge-preview.png"),picture.EncodeToPNG());
        typeof(QuestTeleop).GetMethod("ToggleCameraSurface",flags).Invoke(component,null);
        scene.Place(left.transform,wrist.position,wrist.rotation_xyzw);scene.Place(right.transform,rw.position,rw.rotation_xyzw);
        left.transform.localScale=right.transform.localScale=Vector3.one*scene.HandleSize;
        camera.Render();picture.ReadPixels(new Rect(0,0,1400,1100),0,0);picture.Apply();
        File.WriteAllBytes(Path.Combine(artifacts,"quest-camera-flat-edge-preview.png"),picture.EncodeToPNG());
        typeof(QuestTeleop).GetMethod("ToggleCameraSurface",flags).Invoke(component,null);
        scene.Place(left.transform,wrist.position,wrist.rotation_xyzw);scene.Place(right.transform,rw.position,rw.rotation_xyzw);
        left.transform.localScale=right.transform.localScale=Vector3.one*scene.HandleSize;

        camera.transform.rotation=Quaternion.identity;
        scene.ApplyCamera(frame,align,head,true,false);scene.PlaceImage(image);
        scene.Place(marker,wrist.position,wrist.rotation_xyzw);
        left.Step(scene,wrist,marker,true,false,true,wrist);Physics.SyncTransforms();left.Step(scene,wrist,marker,true,true,true,wrist);
        manager.SelectEnter((UnityEngine.XR.Interaction.Toolkit.Interactors.IXRSelectInteractor)direct,left);
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        marker.position+=new Vector3(.08f,.12f,0);marker.rotation=Quaternion.AngleAxis(30,Vector3.forward)*marker.rotation;
        left.ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
        left.Step(scene,wrist,marker,true,true,true,wrist);
        ((UnityEngine.UI.Text)Field("statusText")).text="OFFLINE: held ring hidden; point marks local controller";
        camera.Render();picture.ReadPixels(new Rect(0,0,1400,1100),0,0);picture.Apply();
        File.WriteAllBytes(Path.Combine(artifacts,"quest-held-cube-preview.png"),picture.EncodeToPNG());
        left.Step(scene,wrist,marker,true,false,true,wrist);
        camera.targetTexture=null;RenderTexture.active=null;UnityEngine.Object.DestroyImmediate(target);UnityEngine.Object.DestroyImmediate(picture);UnityEngine.Object.DestroyImmediate(photo);
        Debug.Log("QUEST_CAMERA_CHECKS_PASSED camera projection, direct selection, no grab jump, 3D motion, roll, full capture FOV, true camera-depth handles, local head reprojection, measured motor orientation, frozen grab frame, release and exact upload-buffer IDs; offline only");
    }
}
