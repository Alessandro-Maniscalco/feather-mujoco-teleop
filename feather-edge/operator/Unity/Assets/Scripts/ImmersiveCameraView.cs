using UnityEngine;
using System.Collections.Generic;

// Calibrated rays on equally large flat/cylindrical surfaces. Mono shares one
// image; synchronized SBS selects its corresponding image and rays per eye.
public class ImmersiveCameraView : MonoBehaviour {
    Mesh mesh;
    Material material;
    CameraLens lastLens;
    CameraLens rightLens;
    bool stereo;
    bool lensSet;
    float imageAspect=1.6f;
    GameObject frame;
    Material frameMaterial;
    Mesh bezel;
    public const float FlatDistance=1.5f;
    public const float CurvedRadius=1.5f;
    public static Vector3 CurvedPoint(Vector3 ray)=>ray*(CurvedRadius/Mathf.Sqrt(ray.x*ray.x+ray.z*ray.z));
    public Vector3 SurfacePoint(float u,float v) {
        var ray=lastLens.Ray(u,v);return Curved?CurvedPoint(ray):ray*(FlatDistance/ray.z);
    }
    public Vector3 RightSurfacePoint(float u,float v) {
        var ray=(stereo?rightLens:lastLens).Ray(u,v);return Curved?CurvedPoint(ray):ray*(FlatDistance/ray.z);
    }
    public bool Stereo=>stereo;
    public bool Curved { get; private set; } = true;
    public void SetCurved(bool value) {
        if(Curved==value)return;
        Curved=value;
        if(lensSet)Rebuild();
    }
    public static Vector3 Ray(float u,float v,float fovy,float fovx) {
        float t=Mathf.Tan(fovy*Mathf.Deg2Rad/2);
        return new Vector3((2*u-1)*Mathf.Tan(fovx*Mathf.Deg2Rad/2),(2*v-1)*t,1).normalized;
    }
    void Initialize() {
        if(mesh!=null)return;
        var filter=gameObject.AddComponent<MeshFilter>();
        mesh=new Mesh{name="Calibrated rectilinear camera rays"};filter.sharedMesh=mesh;
        var surface=gameObject.AddComponent<MeshRenderer>();
        material=new Material(Shader.Find("Feather/ImmersiveCamera"));surface.sharedMaterial=material;
        surface.shadowCastingMode=UnityEngine.Rendering.ShadowCastingMode.Off;surface.receiveShadows=false;
    }
    public void SetTexture(Texture texture){Initialize();material.mainTexture=texture;}
    public void SetTint(Color color){Initialize();material.SetColor("_Tint",color);}
    public void SetLens(CameraLens lens,float aspect=1.6f) {
        Initialize();
        if(lensSet&&!stereo&&lastLens.SameAs(lens)&&imageAspect==aspect)return;
        imageAspect=aspect;lastLens=rightLens=lens;stereo=false;material.SetFloat("_StereoSbs",0);lensSet=true;Rebuild();
    }
    public bool SetFrame(CameraFrame frame) {
        if(!CameraLens.TryCreate(frame,out var left))return false;
        if(frame.intrinsics?.stereo_layout==null){SetLens(left,frame.width/(float)frame.height);return true;}
        if(!CameraLens.TryStereo(frame,out left,out var right))return false;
        Initialize();
        if(lensSet&&stereo&&lastLens.SameAs(left)&&rightLens.SameAs(right))return true;
        lastLens=left;rightLens=right;stereo=true;lensSet=true;imageAspect=frame.width/(float)frame.height;
        material.SetFloat("_StereoSbs",1);Rebuild();return true;
    }
    void Rebuild() {
        material.SetVector("_LensLeft",lastLens.Projection);
        material.SetVector("_LensRight",rightLens.Projection);
        const int columns=64,rows=40;
        var vertices=new Vector3[(columns+1)*(rows+1)];var rightVertices=new List<Vector3>(vertices.Length);var uv=new Vector2[vertices.Length];
        var indices=new int[columns*rows*6];int index=0;
        for(int y=0;y<=rows;y++)for(int x=0;x<=columns;x++) {
            int i=y*(columns+1)+x;uv[i]=new Vector2((float)x/columns,(float)y/rows);
            vertices[i]=SurfacePoint(uv[i].x,uv[i].y);
            rightVertices.Add(RightSurfacePoint(uv[i].x,uv[i].y));
            if(x==columns||y==rows)continue;
            int next=i+columns+1;
            indices[index++]=i;indices[index++]=next;indices[index++]=i+1;
            indices[index++]=i+1;indices[index++]=next;indices[index++]=next+1;
        }
        mesh.Clear();mesh.vertices=vertices;mesh.uv=uv;mesh.SetUVs(1,rightVertices);mesh.triangles=indices;mesh.RecalculateBounds();
        var bounds=mesh.bounds;foreach(var point in rightVertices)bounds.Encapsulate(point);mesh.bounds=bounds;
        if(frame==null) {
            frame=new GameObject("Camera surface bezel",typeof(MeshFilter),typeof(MeshRenderer));frame.transform.SetParent(transform,false);
            frameMaterial=new Material(Shader.Find("Standard")){color=new Color(.18f,.32f,.40f)};
            frameMaterial.SetFloat("_Glossiness",.15f);frame.GetComponent<MeshRenderer>().sharedMaterial=frameMaterial;
            bezel=new Mesh{name="Calibrated surface border"};frame.GetComponent<MeshFilter>().sharedMesh=bezel;
        }
        var borderVertices=new List<Vector3>();var borderIndices=new List<int>();
        void Quad(Vector3 a,Vector3 b,Vector3 c,Vector3 d) {
            int n=borderVertices.Count;borderVertices.AddRange(new[]{a,b,c,d});borderIndices.AddRange(new[]{n,n+1,n+2,n,n+2,n+3});
        }
        for(int edge=0;edge<4;edge++)for(int i=0;i<64;i++) {
            float a=i/64f,b=(i+1)/64f;const float border=.006f;
            Vector2 A=edge switch{0=>new Vector2(a,0),1=>new Vector2(1,a),2=>new Vector2(1-a,1),_=>new Vector2(0,1-a)};
            Vector2 B=edge switch{0=>new Vector2(b,0),1=>new Vector2(1,b),2=>new Vector2(1-b,1),_=>new Vector2(0,1-b)};
            Vector2 outward=edge switch{0=>Vector2.down,1=>Vector2.right,2=>Vector2.up,_=>Vector2.left};
            Vector3 ia=SurfacePoint(A.x,A.y),ib=SurfacePoint(B.x,B.y),oa=SurfacePoint(A.x+outward.x*border,A.y+outward.y*border),ob=SurfacePoint(B.x+outward.x*border,B.y+outward.y*border);
            Vector3 iaf=ia-ia.normalized*.006f,ibf=ib-ib.normalized*.006f,oaf=oa-oa.normalized*.006f,obf=ob-ob.normalized*.006f;
            Vector3 iab=ia+ia.normalized*.02f,ibb=ib+ib.normalized*.02f,oab=oa+oa.normalized*.02f,obb=ob+ob.normalized*.02f;
            Quad(iaf,ibf,obf,oaf);Quad(oaf,obf,obb,oab);Quad(ibf,iaf,iab,ibb);Quad(oab,obb,ibb,iab);
        }
        bezel.Clear();bezel.SetVertices(borderVertices);bezel.SetTriangles(borderIndices,0);bezel.RecalculateNormals();bezel.RecalculateBounds();
        frame.SetActive(true);

    }
    void OnDestroy(){if(mesh!=null)Destroy(mesh);if(material!=null)Destroy(material);if(bezel!=null)Destroy(bezel);if(frameMaterial!=null)Destroy(frameMaterial);}
}
