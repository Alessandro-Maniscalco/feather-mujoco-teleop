using System.Linq;
using UnityEngine;
using UnityEngine.XR.Interaction.Toolkit;
using UnityEngine.XR.Interaction.Toolkit.Interactables;
using UnityEngine.XR.Interaction.Toolkit.Interactors;

public class WristGrabTarget : XRGrabInteractable {
    public bool Armed {get;private set;}
    public bool Near {get;private set;}
    public bool ReadyToGrab {get;private set;}
    public bool Held=>isSelected;
    public bool CanMove=>Held&&canGrab;
    static ulong nextGrabId;
    ulong grabId;
    public ulong GrabId=>Held?grabId:0;
    public bool NeedsRegrab=>(Held||expiredSelection)&&requireRelease&&!suspended;
    bool previousGrip,canGrab,requireRelease,suspended,expiredSelection;
    double feedbackLostAt;
    public const double RecoverySeconds=2;
    public double RecoveryRemaining(double now)=>suspended?System.Math.Max(0,RecoverySeconds-(now-feedbackLostAt)):0;
    public bool Recovering=>suspended;
    public void ResetSelection() {
        expiredSelection|=Held;
        ReadyToGrab=false;Armed=canGrab=suspended=false;requireRelease=true;
        if(Held)foreach(var interactor in interactorsSelecting.ToArray())interactionManager.SelectExit(interactor,this);
        if(currentScene!=null&&lastVisualWrist!=null)currentScene.Place(transform,lastVisualWrist.position,lastVisualWrist.rotation_xyzw);
    }
    Color baseColor;
    Renderer surface;
    Transform requested;
    BoxCollider box;
    NativeRobotScene currentScene;
    WristStatus currentGoal,lastVisualWrist;
    Matrix4x4 grabInverse;
    Quaternion grabRotation,grabGoalRotation;
    Vector3 grabBias;
    static Mesh RingMesh() {
        var vertices=new System.Collections.Generic.List<Vector3>();var triangles=new System.Collections.Generic.List<int>();
        for(int plane=0;plane<3;plane++)for(int i=0;i<32;i++) {
            int start=vertices.Count;
            for(int edge=0;edge<2;edge++)for(int radius=0;radius<2;radius++) {
                float a=(i+edge)*Mathf.PI/16,r=radius==0?.38f:.5f;
                var v=new Vector3(r*Mathf.Cos(a),r*Mathf.Sin(a),0);
                vertices.Add(plane==0?v:plane==1?new Vector3(v.x,0,v.y):new Vector3(0,v.x,v.y));
            }
            triangles.AddRange(new[]{start,start+1,start+2,start+2,start+1,start+3});
        }
        var mesh=new Mesh{name="Wrist acquisition rings"};mesh.SetVertices(vertices);mesh.SetTriangles(triangles,0);mesh.RecalculateNormals();mesh.RecalculateBounds();return mesh;
    }
    public static WristGrabTarget Create(string side,Color color,int layer) {
        var go=new GameObject(side+" wrist ring",typeof(MeshFilter),typeof(MeshRenderer),typeof(BoxCollider));go.SetActive(false);
        go.GetComponent<MeshFilter>().sharedMesh=RingMesh();go.transform.localScale=Vector3.one*.09f;
        var rb=go.AddComponent<Rigidbody>();rb.isKinematic=true;rb.useGravity=false;
        var target=go.AddComponent<WristGrabTarget>();target.baseColor=color;target.surface=go.GetComponent<Renderer>();target.box=go.GetComponent<BoxCollider>();
        target.surface.material=new Material(Shader.Find("Sprites/Default")){color=new Color(color.r,color.g,color.b,.4f)};
        target.surface.sharedMaterial.renderQueue=3100;
        target.interactionLayers=layer;target.selectMode=InteractableSelectMode.Single;target.movementType=MovementType.Instantaneous;
        target.useDynamicAttach=true;target.matchAttachPosition=true;target.matchAttachRotation=true;target.snapToColliderVolume=false;target.throwOnDetach=false;target.attachEaseInTime=0;target.smoothPosition=false;target.smoothRotation=false;
        var ghost=GameObject.CreatePrimitive(PrimitiveType.Sphere);ghost.name=side+" requested wrist";ghost.transform.localScale=Vector3.one*.014f;
        if(Application.isPlaying)Object.Destroy(ghost.GetComponent<Collider>());else Object.DestroyImmediate(ghost.GetComponent<Collider>());ghost.GetComponent<Renderer>().material=new Material(Shader.Find("Unlit/Color")){color=Color.white};
        target.requested=ghost.transform;target.selectEntered.AddListener(_=>target.CaptureGrab());go.SetActive(true);return target;
    }
    void CaptureGrab() {
        grabId=++nextGrabId;
        if(currentScene?.CameraPresentation!=true||currentGoal==null)return;
        grabInverse=currentScene.transform.worldToLocalMatrix;grabRotation=Quaternion.Inverse(currentScene.transform.rotation);
        var initial=currentScene.PoseInFrame(transform,grabInverse,grabRotation);
        grabBias=new Vector3(currentGoal.position[0]-initial.position[0],currentGoal.position[1]-initial.position[1],currentGoal.position[2]-initial.position[2]);
        grabGoalRotation=Quaternion.Inverse(new Quaternion(initial.rotation_xyzw[0],initial.rotation_xyzw[1],initial.rotation_xyzw[2],initial.rotation_xyzw[3]))*
                         new Quaternion(currentGoal.rotation_xyzw[0],currentGoal.rotation_xyzw[1],currentGoal.rotation_xyzw[2],currentGoal.rotation_xyzw[3]);
    }
    public TrackedPose Goal(NativeRobotScene scene) {
        if(!scene.CameraPresentation)return scene.TargetPose(transform);
        if(!Held||currentGoal==null)return new TrackedPose{position=currentGoal?.position??new float[3],rotation_xyzw=currentGoal?.rotation_xyzw??new float[]{0,0,0,1},tracked=true};
        var result=scene.PoseInFrame(transform,grabInverse,grabRotation);
        result.position[0]+=grabBias.x;result.position[1]+=grabBias.y;result.position[2]+=grabBias.z;
        var q=(new Quaternion(result.rotation_xyzw[0],result.rotation_xyzw[1],result.rotation_xyzw[2],result.rotation_xyzw[3])*grabGoalRotation).normalized;
        result.rotation_xyzw=new[]{q.x,q.y,q.z,q.w};return result;
    }
    public void RefreshCameraFeedback(NativeRobotScene scene) {
        if(!scene.Ready||!scene.CameraPresentation)return;
        // The camera origin can move after Dynamic input sampling. Refresh only
        // captured feedback; selection, frozen grab offsets and goals stay intact.
        if(!Held&&lastVisualWrist!=null)scene.Place(transform,lastVisualWrist.position,lastVisualWrist.rotation_xyzw);
    }
    public bool Step(NativeRobotScene scene,WristStatus wrist,Transform controller,bool tracked,bool grip,bool allowed,WristStatus current=null,bool recoverable=false,double recoveryTime=double.NaN,double feedbackAge=0) {
        currentScene=scene;currentGoal=current??wrist;
        bool valid=scene.Ready&&wrist?.position?.Length==3&&wrist.rotation_xyzw?.Length==4;
        if(valid)lastVisualWrist=wrist;
        if(valid&&!Held){transform.localScale=Vector3.one*scene.HandleSize;scene.Place(transform,wrist.position,wrist.rotation_xyzw);}
        float distance=valid&&tracked?Vector3.Distance(controller.position,box.ClosestPoint(controller.position)):float.PositiveInfinity;
        Near=distance<.055f;
        double now=double.IsNaN(recoveryTime)?Time.realtimeSinceStartupAsDouble:recoveryTime;
        // Camera visibility gates acquisition, not an existing local selection.
        bool usable=valid&&allowed&&tracked&&(Held||scene.Visible(wrist.position));
        bool timedOut=suspended&&now-feedbackLostAt>=RecoverySeconds;
        bool retain=Held&&!requireRelease&&recoverable&&tracked&&grip&&!timedOut&&(!allowed||!valid||suspended);
        if(!usable&&retain) {
            if(!suspended)feedbackLostAt=now-System.Math.Max(0,feedbackAge);
            suspended=now-feedbackLostAt<RecoverySeconds;
            if(!suspended){Armed=false;requireRelease=true;expiredSelection=true;}
        } else if(usable&&suspended&&retain) {
            // Preserve the original frame/bias and pursue the latest local goal.
            ProcessInteractable(UnityEngine.XR.Interaction.Toolkit.XRInteractionUpdateOrder.UpdatePhase.Dynamic);
            suspended=false;Armed=true;
        } else {
            suspended=false;
            if(timedOut||!usable){Armed=false;requireRelease=true;if(timedOut)expiredSelection=true;}
            else if(!grip){Armed=false;requireRelease=false;expiredSelection=false;}
            else if(!requireRelease&&!previousGrip&&Near)Armed=true;
        }
        previousGrip=grip;canGrab=usable&&Armed&&!suspended&&!timedOut;
        bool keepLocalAttachment=Held&&recoverable&&tracked&&grip&&!requireRelease;
        if(!canGrab&&!suspended&&Held&&!keepLocalAttachment)foreach(var interactor in interactorsSelecting.ToArray())interactionManager.SelectExit(interactor,this);
        // Expired/reset selections return to the captured robot hand immediately.
        // Fresh button release is still required, so a held button cannot re-grab.
        if(valid&&!Held){transform.localScale=Vector3.one*scene.HandleSize;scene.Place(transform,wrist.position,wrist.rotation_xyzw);
            distance=tracked?Vector3.Distance(controller.position,box.ClosestPoint(controller.position)):float.PositiveInfinity;Near=distance<.055f;}
        else if(!Held&&lastVisualWrist!=null)scene.Place(transform,lastVisualWrist.position,lastVisualWrist.rotation_xyzw);
        if(valid&&wrist.target?.Length==3&&wrist.target_rotation_xyzw?.Length==4)scene.Place(requested,wrist.target,wrist.target_rotation_xyzw);
        requested.gameObject.SetActive(valid&&Held&&!scene.CameraPresentation);
        // The selected XR transform stays attached locally, even when feedback
        // briefly pauses or camera reprojection moves the measured wrist.
        bool visible=Held&&tracked||valid&&scene.Visible(wrist.position);
        surface.enabled=visible&&!Held;box.enabled=visible;
        // Discrete high-contrast acquisition cue. A close controller alone
        // cannot light green while feedback/tracking or release gates hold.
        ReadyToGrab=usable&&Near&&!requireRelease&&!Held;
        var tint=ReadyToGrab?new Color(.2f,1f,.15f,1f):
            usable?new Color(baseColor.r,baseColor.g,baseColor.b,.55f):new Color(.35f,.38f,.42f,.4f);
        surface.sharedMaterial.color=tint;
        return CanMove;
    }
    public override bool IsSelectableBy(IXRSelectInteractor interactor)=>(canGrab||(suspended&&interactor.IsSelecting(this)))&&base.IsSelectableBy(interactor);
}
