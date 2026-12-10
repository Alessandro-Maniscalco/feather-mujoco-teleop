using System;
using System.IO;
using System.Collections.Generic;
using UnityEditor.SceneManagement;
using UnityEngine;

// Scripted source/eye geometry and shader checks. This does not establish
// physical eye tracking, headset decoding, binocular comfort or display age.
public static class StereoPreviewProbe {
    public static void Candidate(){Run();QuestBuild.FeedbackCandidate();}
    public static void Run() {
        int checks=0;
        void Require(bool ok,string message){checks++;if(!ok)throw new Exception("STEREO_PREVIEW_FAILED "+message);}
        byte[] Record() {
            using(var memory=new MemoryStream())using(var writer=new BinaryWriter(memory)) {
                writer.Write(0x32304346u);writer.Write(12u);writer.Write(120.25);
                writer.Write((ushort)1280);writer.Write((ushort)720);writer.Write((byte)1);writer.Write((byte)1);writer.Write((ushort)0);
                foreach(float value in new[]{525f,526f,631f,345f,615f,616f,642f,353f,.1204f,.00001f})writer.Write(value);
                return memory.ToArray();
            }
        }
        var wire=Record();var frame=CameraWire.Decode(wire,12);
        Require(wire.Length==64&&frame!=null,"explicit compact synchronized metadata");
        Require(frame.width==1280&&frame.height==720,"calibration is per eye, not SBS raster");
        Require(frame.intrinsics.stereo_layout=="side_by_side"&&frame.intrinsics.stereo_baseline_m>.12f,"measured baseline in metres");
        Require(!frame.left.visible&&!frame.right.visible,"preview has no robot registration");
        Require(CameraWire.Decode(wire,13)==null&&CameraWire.Decode(new byte[63],12)==null,"pair identity/length faults rejected");
        var bad=(byte[])wire.Clone();bad[20]=0;Require(CameraWire.Decode(bad,12)==null,"mono cannot be mistaken for stereo");
        bad=(byte[])wire.Clone();Array.Copy(BitConverter.GetBytes(120.4f),0,bad,56,4);Require(CameraWire.Decode(bad,12)==null,"millimetres cannot be mistaken for metres");
        Require(CameraLens.TryStereo(frame,out var left,out var right)&&!left.SameAs(right),"distinct eye intrinsics retained");
        Require(CameraLens.StereoRasterMatches(frame,2560,720)&&CameraLens.StereoRasterMatches(frame,1280,360),"full-pair scaling supported");
        Require(!CameraLens.StereoRasterMatches(frame,1280,720)&&!CameraLens.StereoRasterMatches(frame,2559,720),"missing eye/aspect and odd-width pair rejected");
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        var surface=new GameObject("Scripted synchronized camera pair").AddComponent<ImmersiveCameraView>();
        var camera=new GameObject("Scripted eye renderer").AddComponent<Camera>();
        camera.fieldOfView=95;camera.backgroundColor=Color.black;camera.clearFlags=CameraClearFlags.SolidColor;
        var target=new RenderTexture(1000,700,24);var texture=new Texture2D(256,72,TextureFormat.RGB24,false);
        texture.filterMode=FilterMode.Point;
        for(int y=0;y<72;y++)for(int x=0;x<256;x++) {
            int column=x%128;float guide=column%16==0||y%12==0?.3f:1f;
            texture.SetPixel(x,y,x<128?new Color(guide,.02f,.02f):new Color(.02f,.02f,guide));
        }
        texture.Apply();surface.SetTexture(texture);
        var material=surface.GetComponent<MeshRenderer>().sharedMaterial;
        var picture=new Texture2D(1000,700,TextureFormat.RGB24,false);
        string folder=Environment.GetEnvironmentVariable("QUEST_STEREO_PREVIEW_DIR");
        if(!string.IsNullOrWhiteSpace(folder))Directory.CreateDirectory(folder);
        camera.targetTexture=target;
        try {
            foreach(bool curved in new[]{false,true}) {
                surface.SetCurved(curved);Require(surface.SetFrame(frame)&&surface.Stereo,"stereo surface accepts calibrated pair");
                var mesh=surface.GetComponent<MeshFilter>().sharedMesh;
                var vertices=mesh.vertices;var uv=mesh.uv;var other=new List<Vector3>();mesh.GetUVs(1,other);
                for(int i=0;i<vertices.Length;i+=71) {
                    Require(Vector3.Distance(vertices[i].normalized,left.Ray(uv[i].x,uv[i].y))<1e-5f,"left eye angular scale");
                    Require(Vector3.Distance(other[i].normalized,right.Ray(uv[i].x,uv[i].y))<1e-5f,"right eye angular scale");
                }
                for(int eye=0;eye<2;eye++) {
                    material.SetFloat("_PreviewEye",eye);camera.Render();RenderTexture.active=target;
                    picture.ReadPixels(new Rect(0,0,1000,700),0,0);picture.Apply();
                    var pixel=picture.GetPixel(510,360);
                    Require(eye==0?pixel.r>.2f&&pixel.b<.1f:pixel.b>.2f&&pixel.r<.1f,"each eye receives only its corresponding half");
                    if(!string.IsNullOrWhiteSpace(folder))File.WriteAllBytes(Path.Combine(folder,(curved?"curved":"flat")+(eye==0?"-left.png":"-right.png")),picture.EncodeToPNG());
                }
            }
            var mono=new CameraFrame{width=1280,height=720,fovx_deg=101,fovy_deg=69};
            Require(surface.SetFrame(mono)&&!surface.Stereo&&material.GetFloat("_StereoSbs")==0,"mono rollback resets stereo sampling");
        } finally {
            material.SetFloat("_PreviewEye",-1);camera.targetTexture=null;RenderTexture.active=null;
            UnityEngine.Object.DestroyImmediate(surface.gameObject);UnityEngine.Object.DestroyImmediate(camera.gameObject);
            UnityEngine.Object.DestroyImmediate(target);UnityEngine.Object.DestroyImmediate(texture);UnityEngine.Object.DestroyImmediate(picture);
        }
        Debug.Log("QUEST_STEREO_PREVIEW_PASSED "+checks+" checks; scripted geometry and eye raster isolation, not hardware acceptance");
    }
}
