using System;
using System.IO;
using UnityEngine;
using UnityEngine.Rendering;

[Serializable] public class SceneMesh { public int offset,vertices,triangles;public bool normals; }
[Serializable] public class SceneGeom { public int id,mesh; public float[] rgba; }
[Serializable] public class SceneModel { public string revision; public SceneMesh[] meshes; public SceneGeom[] geoms; }
[Serializable] public class MeasuredScene { public string revision; public float[] poses,camera_position,joint_positions,base_position,base_rotation_xyzw; }
[Serializable] public class SceneAlignment { public float[] head_origin,robot_eye,head_rotation_xyzw; public float yaw_rad,motion_scale; public long calibration_sequence; }

public class NativeRobotScene : MonoBehaviour {
    public SceneModel Model {get;private set;}
    public bool Ready {get;private set;}
    public bool Aligned {get;private set;}
    Transform[] geometry;
    bool previewPlaced;
    SceneAlignment current;
    public bool CameraPresentation {get;private set;}
    public bool ReferenceOutsideImage {get;set;}
    public bool CameraWorldAnchored {get;set;}
    bool worldAnchorSet;Vector3 worldRobotOrigin;Quaternion worldRobotRotation;
    public const float ImageDistance=20f;
    Vector3 viewOrigin, cameraOrigin;
    Quaternion viewRotation=Quaternion.identity,opticalRotation=Quaternion.identity;
    float viewFovy=80;
    CameraLens viewLens;
    public Quaternion DisplayRotation=>viewRotation;
    public float HandleSize=>.09f;
    public float DisplayFovy=>viewFovy;
    bool cameraAnchored,previousHeadControl;
    long cameraCalibration;
    Quaternion bodyToView=Quaternion.identity;
    Quaternion fixedImageRotation=Quaternion.identity;
    enum CameraDirection { Toward,Down,Up,Left,Right }
    (int,CameraDirection,bool) acquisitionState;
    string acquisitionHint;
    public static Vector3 Position(float[] p)=>new Vector3(-p[1],p[2],p[0]);
    public static Quaternion Rotation(float[] q)=>new Quaternion(q[1],-q[2],-q[0],q[3]).normalized;
    public static Vector3 TrackingPosition(float[] p)=>new Vector3(p[0],p[1],p[2]);
    public void Load(string sceneResource="RobotScene",string geometryResource="RobotGeometry") {
        Model=JsonUtility.FromJson<SceneModel>(Resources.Load<TextAsset>(sceneResource).text);
        var bytes=Resources.Load<TextAsset>(geometryResource).bytes;
        var meshes=new Mesh[Model.meshes.Length];
        using(var reader=new BinaryReader(new MemoryStream(bytes)))for(int i=0;i<meshes.Length;i++) {
            var spec=Model.meshes[i];reader.BaseStream.Position=spec.offset;
            var verts=new Vector3[spec.vertices];var triangles=new int[spec.triangles*3];
            for(int v=0;v<verts.Length;v++)verts[v]=new Vector3(reader.ReadSingle(),reader.ReadSingle(),reader.ReadSingle());
            for(int t=0;t<triangles.Length;t++)triangles[t]=reader.ReadInt32();
            var mesh=new Mesh{indexFormat=IndexFormat.UInt32};mesh.vertices=verts;mesh.triangles=triangles;
            if(spec.normals){var normals=new Vector3[verts.Length];for(int n=0;n<normals.Length;n++)normals[n]=new Vector3(reader.ReadSingle(),reader.ReadSingle(),reader.ReadSingle());mesh.normals=normals;}else mesh.RecalculateNormals();
            var uv=new Vector2[verts.Length];for(int u=0;u<uv.Length;u++)uv[u]=new Vector2(verts[u].x/8,verts[u].z/8);mesh.uv=uv;
            mesh.RecalculateBounds();meshes[i]=mesh;
        }
        geometry=new Transform[Model.geoms.Length];
        for(int i=0;i<geometry.Length;i++) {
            var spec=Model.geoms[i];var go=new GameObject("Measured geometry "+spec.id,typeof(MeshFilter),typeof(MeshRenderer));go.transform.SetParent(transform,false);
            go.GetComponent<MeshFilter>().sharedMesh=meshes[spec.mesh];
            go.GetComponent<MeshRenderer>().material=new Material(Shader.Find("Standard")){color=new Color(spec.rgba[0],spec.rgba[1],spec.rgba[2],1)};
            if(spec.id==0){
                var grid=new Texture2D(64,64,TextureFormat.RGB24,false);grid.wrapMode=TextureWrapMode.Repeat;
                for(int y=0;y<64;y++)for(int x=0;x<64;x++)grid.SetPixel(x,y,((x/32+y/32)%2==0)?new Color(.22f,.25f,.28f):new Color(.33f,.37f,.4f));
                grid.Apply();go.GetComponent<MeshRenderer>().sharedMaterial.mainTexture=grid;go.GetComponent<MeshRenderer>().sharedMaterial.mainTextureScale=Vector2.one*16;
            }
            geometry[i]=go.transform;
        }
        gameObject.SetActive(false);
    }
    public bool Apply(MeasuredScene state,SceneAlignment alignment,TrackedPose head,bool calibrated) {
        CameraPresentation=false;
        Ready=state!=null&&state.revision==Model.revision&&state.poses?.Length==geometry.Length*7;
        if(!Ready){gameObject.SetActive(false);Aligned=false;return false;}
        gameObject.SetActive(true);
        for(int i=0;i<geometry.Length;i++) {
            int o=i*7;var p=state.poses;
            geometry[i].localPosition=new Vector3(-p[o+1],p[o+2],p[o]);
            geometry[i].localRotation=new Quaternion(p[o+4],-p[o+5],-p[o+3],p[o+6]);
            geometry[i].GetComponent<Renderer>().enabled=true;
        }
        Aligned=calibrated&&alignment!=null&&alignment.motion_scale>=QuestTeleop.MinimumGain&&alignment.motion_scale<=QuestTeleop.MaximumGain;
        if(Aligned)SetAlignment(alignment);
        else if(!previewPlaced&&head.tracked&&state.camera_position?.Length==3) {
            var q=head.rotation_xyzw;var rotation=new Quaternion(q[0],q[1],q[2],q[3]);
            SetAlignment(new SceneAlignment{head_origin=head.position,robot_eye=state.camera_position,yaw_rad=rotation.eulerAngles.y*Mathf.Deg2Rad,motion_scale=1});
            previewPlaced=true;
        }
        return true;
    }
    public static bool TryAnchorYaw(Quaternion head,out Quaternion yaw){
        var right=head*Vector3.right;
        if(right.x*right.x+right.z*right.z<.01f){yaw=Quaternion.identity;return false;}
        yaw=Quaternion.Euler(0,Mathf.Atan2(-right.z,right.x)*Mathf.Rad2Deg,0);return true;
    }
    public bool ApplyCamera(CameraFrame frame,SceneAlignment alignment,TrackedPose head,bool calibrated,bool headControl,float previewGain=float.NaN) {
        CameraPresentation=true;
        bool lensValid=CameraLens.TryCreate(frame,out var lens);
        Ready=frame?.view=="robot"&&lensValid&&
              Finite(frame.camera?.position,3)&&Finite(frame.camera?.forward,3)&&Finite(frame.camera?.up,3)&&
              Finite(frame.left?.position,3)&&Finite(frame.left?.rotation_xyzw,4)&&Finite(frame.right?.position,3)&&Finite(frame.right?.rotation_xyzw,4);
        Aligned=calibrated&&Finite(alignment?.head_origin,3)&&Finite(alignment?.head_rotation_xyzw,4)&&alignment.motion_scale>=QuestTeleop.MinimumGain&&alignment.motion_scale<=QuestTeleop.MaximumGain;
        if(Aligned&&!float.IsNaN(previewGain)) {
            if(float.IsInfinity(previewGain)||previewGain<QuestTeleop.MinimumGain||previewGain>QuestTeleop.MaximumGain){Ready=Aligned=false;gameObject.SetActive(false);return false;}
            alignment=new SceneAlignment{head_origin=alignment.head_origin,robot_eye=alignment.robot_eye,
                head_rotation_xyzw=alignment.head_rotation_xyzw,yaw_rad=alignment.yaw_rad,
                motion_scale=previewGain,calibration_sequence=alignment.calibration_sequence};
        }
        gameObject.SetActive(Ready);
        foreach(var item in geometry)item.GetComponent<Renderer>().enabled=false;
        if(!Ready)return false;
        if(CameraWorldAnchored&&!head.tracked&&!worldAnchorSet){Ready=false;Aligned=false;gameObject.SetActive(false);return false;}
        current=alignment;
        // Monoscopic video has no translational scene depth. Follow the center
        // eye position, but reproject rotations locally inside the captured FoV.
        viewOrigin=TrackingPosition(head.position);
        cameraOrigin=Position(frame.camera.position);
        opticalRotation=Quaternion.LookRotation(Position(frame.camera.forward),Position(frame.camera.up));
        if(!cameraAnchored||!Aligned||(Aligned&&cameraCalibration!=alignment.calibration_sequence)) {
            var q=Aligned?alignment.head_rotation_xyzw:head.rotation_xyzw;
            fixedImageRotation=new Quaternion(q[0],q[1],q[2],q[3]).normalized;
            bodyToView=fixedImageRotation*Quaternion.Inverse(opticalRotation);
            cameraCalibration=Aligned?alignment.calibration_sequence:0;
            cameraAnchored=true;previousHeadControl=headControl;
        }
        if(headControl!=previousHeadControl) {
            // Preserve the displayed pose on A. Head mode subsequently uses
            // measured capture orientation, never the commanded motor angle.
            if(headControl)bodyToView=viewRotation*Quaternion.Inverse(opticalRotation);
            else fixedImageRotation=viewRotation;
            previousHeadControl=headControl;
        }
        viewRotation=headControl?bodyToView*opticalRotation:fixedImageRotation;
        viewLens=lens;viewFovy=lens.VerticalFov;
        transform.rotation=viewRotation*Quaternion.Inverse(opticalRotation);
        transform.localScale=Vector3.one/(Aligned?alignment.motion_scale:1);
        transform.position=viewOrigin-transform.rotation*cameraOrigin*transform.localScale.x;
        if(CameraWorldAnchored){
            if(!worldAnchorSet){
                var h=head.rotation_xyzw;var headRotation=new Quaternion(h[0],h[1],h[2],h[3]);
                // Robot +Z stays gravity-up. Recenter changes yaw/origin only,
                // never disguises the physical camera pitch as headset pitch.
                if(!TryAnchorYaw(headRotation,out worldRobotRotation)){Ready=Aligned=false;return false;}
                worldRobotOrigin=TrackingPosition(head.position)-worldRobotRotation*cameraOrigin*transform.localScale.x;
                worldAnchorSet=true;
            }
            transform.SetPositionAndRotation(worldRobotOrigin,worldRobotRotation);
            viewOrigin=transform.TransformPoint(cameraOrigin);
            viewRotation=worldRobotRotation*opticalRotation;
        }
        return true;
    }
    public void ShareWorldAnchor(NativeRobotScene source){
        worldAnchorSet=source.worldAnchorSet;worldRobotOrigin=source.worldRobotOrigin;worldRobotRotation=source.worldRobotRotation;
    }
    public void PlaceImage(Transform image) =>image.SetPositionAndRotation(viewOrigin,DisplayRotation);
    static bool Finite(float[] values,int count) {
        if(values?.Length!=count)return false;
        foreach(float value in values)if(float.IsNaN(value)||float.IsInfinity(value))return false;
        return true;
    }
    public bool Visible(float[] p) {
        if(!CameraPresentation||ReferenceOutsideImage)return true;
        var point=Quaternion.Inverse(opticalRotation)*(Position(p)-cameraOrigin);
        return viewLens.Visible(point);
    }
    CameraDirection OutsideDirection(float[] p) {
        var point=Quaternion.Inverse(opticalRotation)*(Position(p)-cameraOrigin);
        if(point.z<=.05f)return CameraDirection.Toward;
        var uv=viewLens.ImageUv(point);
        float x=uv.x<0?uv.x:uv.x>1?uv.x-1:0;
        float y=uv.y<0?uv.y:uv.y>1?uv.y-1:0;
        if(Mathf.Abs(y)>=Mathf.Abs(x)&&y!=0)return y>0?CameraDirection.Down:CameraDirection.Up;
        return x==0?CameraDirection.Toward:x<0?CameraDirection.Left:CameraDirection.Right;
    }
    public string AcquisitionHint(float[] left,float[] right,bool leftHeld,bool rightHeld,bool headControl) {
        if(!Ready||!CameraPresentation||leftHeld||rightHeld||!Finite(left,3)||!Finite(right,3))return null;
        int missing=(Visible(left)?0:1)|(Visible(right)?0:2);
        if(missing==0)return null;
        var direction=OutsideDirection(missing==2?right:left);
        if(missing==3&&direction!=OutsideDirection(right))direction=CameraDirection.Toward;
        var state=(missing,direction,headControl);
        if(state==acquisitionState&&acquisitionHint!=null)return acquisitionHint;
        acquisitionState=state;
        string action=headControl?direction switch {
            CameraDirection.Down=>"Look down, or press A for stick control.",
            CameraDirection.Up=>"Look up, or press A for stick control.",
            CameraDirection.Left=>"Look left, or press A for stick control.",
            CameraDirection.Right=>"Look right, or press A for stick control.",
            _=>"Press A, then aim with the right stick."
        }:direction switch {
            CameraDirection.Down=>"Right stick: tilt down.",
            CameraDirection.Up=>"Right stick: tilt up.",
            CameraDirection.Left=>"Right stick: turn left.",
            CameraDirection.Right=>"Right stick: turn right.",
            _=>"Aim with the right stick to find a wrist."
        };
        acquisitionHint=$"{(missing==3?"WRISTS":missing==1?"LEFT WRIST":"RIGHT WRIST")} OFF CAMERA · {action}";
        return acquisitionHint;
    }
    public void ResetAlignment(){Aligned=false;previewPlaced=false;current=null;cameraAnchored=false;worldAnchorSet=false;}
    public void SetAlignment(SceneAlignment a) {
        current=a;
        transform.rotation=Quaternion.Euler(0,a.yaw_rad*Mathf.Rad2Deg,0);
        transform.localScale=Vector3.one/a.motion_scale;
        transform.position=TrackingPosition(a.head_origin)-transform.rotation*Position(a.robot_eye)/a.motion_scale;
    }
    public void Place(Transform target,float[] position,float[] rotation) {
        var displayed=transform.TransformPoint(Position(position));
        target.SetPositionAndRotation(displayed,transform.rotation*Rotation(rotation));
    }
    public TrackedPose TargetPose(Transform cube) {
        var p=transform.InverseTransformPoint(cube.position);var q=Quaternion.Inverse(transform.rotation)*cube.rotation;
        return new TrackedPose{position=new[]{p.z,-p.x,p.y},rotation_xyzw=new[]{-q.z,q.x,-q.y,q.w},tracked=true};
    }
    public TrackedPose PoseInFrame(Transform cube,Matrix4x4 inverse,Quaternion inverseRotation) {
        var p=inverse.MultiplyPoint3x4(cube.position);var q=inverseRotation*cube.rotation;
        return new TrackedPose{position=new[]{p.z,-p.x,p.y},rotation_xyzw=new[]{-q.z,q.x,-q.y,q.w},tracked=true};
    }
    public float Gain=>current?.motion_scale??1;
    public static WristStatus BaseWrist(WristStatus wrist,MeasuredScene state) {
        if(wrist==null||state?.base_position?.Length!=3||state.base_rotation_xyzw?.Length!=4)return null;
        var inv=Quaternion.Inverse(Rotation(state.base_rotation_xyzw));
        var p=inv*(Position(wrist.position)-Position(state.base_position));var q=inv*Rotation(wrist.rotation_xyzw);
        return new WristStatus{position=new[]{p.z,-p.x,p.y},rotation_xyzw=new[]{-q.z,q.x,-q.y,q.w},
                               target=new[]{p.z,-p.x,p.y},target_rotation_xyzw=new[]{-q.z,q.x,-q.y,q.w}};
    }
}
