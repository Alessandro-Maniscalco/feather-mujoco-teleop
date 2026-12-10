using System;
using System.IO;

// Matches camera_metadata.py, little endian. Pixel and pose identities agree.
public static class CameraWire {
    static float[] Read(BinaryReader reader,int count) {
        var values=new float[count];
        for(int i=0;i<count;i++){
            values[i]=reader.ReadSingle();
            if(float.IsNaN(values[i])||float.IsInfinity(values[i]))throw new InvalidDataException("Camera pose is not finite");
        }
        return values;
    }
    static CameraFrame DecodeStereo(byte[] data,long frameId) {
        using(var reader=new BinaryReader(new MemoryStream(data,false))) {
            if(reader.ReadUInt32()!=0x32304346||reader.ReadUInt32()!=frameId)return null;
            var frame=new CameraFrame{frame_id=frameId,capture_time_s=reader.ReadDouble(),width=reader.ReadUInt16(),height=reader.ReadUInt16(),view="robot"};
            if(reader.ReadByte()!=1||reader.ReadByte()!=1||reader.ReadUInt16()!=0||
                double.IsNaN(frame.capture_time_s)||double.IsInfinity(frame.capture_time_s))return null;
            var values=Read(reader,10);
            frame.intrinsics=new CameraIntrinsics{width=frame.width,height=frame.height,
                fx=values[0],fy=values[1],cx=values[2],cy=values[3],eye="left",
                projection="rectified_pinhole",pixel_coordinates="continuous_image_edges",stereo_layout="side_by_side",
                stereo_baseline_m=values[8],clock_uncertainty_s=values[9],
                right_eye=new CameraEyeIntrinsics{width=frame.width,height=frame.height,
                    fx=values[4],fy=values[5],cx=values[6],cy=values[7],eye="right",
                    projection="rectified_pinhole",pixel_coordinates="continuous_image_edges"}};
            // Neutral display frame only. FC02 contains no robot mount or wrists.
            frame.camera=new FrameCameraPose{position=new float[3],forward=new float[]{1,0,0},up=new float[]{0,0,1}};
            HandScreenBox Invisible()=>new HandScreenBox{position=new float[3],rotation_xyzw=new float[]{0,0,0,1},center=new float[]{.5f,.5f},size=new float[2],visible=false};
            frame.left=Invisible();frame.right=Invisible();
            if(!CameraLens.TryStereo(frame,out var left,out _))return null;
            frame.fovx_deg=left.HorizontalFov;frame.fovy_deg=left.VerticalFov;
            return frame;
        }
    }
    public static CameraFrame Decode(byte[] data,long frameId) {
        if(data?.Length==64)return DecodeStereo(data,frameId);
        if(data==null||data.Length!=172)return null;
        using(var reader=new BinaryReader(new MemoryStream(data,false))) {
            if(reader.ReadUInt32()!=0x31304346||reader.ReadUInt32()!=frameId)return null;
            var frame=new CameraFrame{frame_id=frameId,capture_time_s=reader.ReadDouble(),width=reader.ReadUInt16(),height=reader.ReadUInt16()};
            byte view=reader.ReadByte(),left=reader.ReadByte(),right=reader.ReadByte(),intrinsics=reader.ReadByte();
            if(view>1||left>1||right>1||intrinsics>1||double.IsNaN(frame.capture_time_s)||double.IsInfinity(frame.capture_time_s))return null;
            frame.view=view==1?"robot":"overview";
            frame.camera=new FrameCameraPose{position=Read(reader,3),forward=Read(reader,3),up=Read(reader,3)};
            HandScreenBox Hand(byte visible)=>new HandScreenBox{visible=visible==1,position=Read(reader,3),rotation_xyzw=Read(reader,4),center=Read(reader,2),size=Read(reader,2)};
            frame.left=Hand(left);frame.right=Hand(right);
            var lens=Read(reader,2);frame.fovx_deg=lens[0];frame.fovy_deg=lens[1];
            var calibration=Read(reader,4);
            if(intrinsics==1)frame.intrinsics=new CameraIntrinsics{width=frame.width,height=frame.height,
                fx=calibration[0],fy=calibration[1],cx=calibration[2],cy=calibration[3],
                projection="rectified_pinhole",pixel_coordinates="continuous_image_edges",eye="mono"};
            return CameraLens.TryCreate(frame,out _)?frame:null;
        }
    }
}
