using UnityEngine;

[System.Serializable] public class CameraEyeIntrinsics {
    public int width,height;
    public float fx,fy,cx,cy;
    public string projection,pixel_coordinates,eye;
}
[System.Serializable] public class CameraIntrinsics : CameraEyeIntrinsics {
    public string stereo_layout;
    public CameraEyeIntrinsics right_eye;
    public float stereo_baseline_m,clock_uncertainty_s;
}

// Normalized continuous image-edge coordinates. Texture v increases upward;
// image rows increase downward. Each calibrated eye uses its own rays.
public readonly struct CameraLens {
    readonly float fx,fy,cx,cy;
    CameraLens(float fx,float fy,float cx,float cy){this.fx=fx;this.fy=fy;this.cx=cx;this.cy=cy;}
    static bool Finite(float value)=>!float.IsNaN(value)&&!float.IsInfinity(value);
    public Vector4 Projection=>new Vector4(fx,fy,cx,cy);
    public float HorizontalFov=>Mathf.Rad2Deg*(Mathf.Atan(cx/fx)+Mathf.Atan((1-cx)/fx));
    public float VerticalFov=>Mathf.Rad2Deg*(Mathf.Atan(cy/fy)+Mathf.Atan((1-cy)/fy));
    public static bool TryCreate(CameraFrame frame,out CameraLens lens) {
        lens=default;
        if(frame==null||frame.width<=0||frame.height<=0||frame.width>8192||frame.height>8192)return false;
        var i=frame.intrinsics;
        if(i!=null) {
            // A supplied malformed calibration never falls back to nominal FOV.
            if(i.width!=frame.width||i.height!=frame.height||i.projection!="rectified_pinhole"||
                i.pixel_coordinates!="continuous_image_edges"||(i.eye!="mono"&&i.eye!="left"&&i.eye!="right")||
                !Finite(i.fx)||!Finite(i.fy)||!Finite(i.cx)||!Finite(i.cy)||i.fx<=0||i.fy<=0)return false;
            lens=new CameraLens(i.fx/frame.width,i.fy/frame.height,i.cx/frame.width,i.cy/frame.height);
        } else {
            if(!Finite(frame.fovx_deg)||!Finite(frame.fovy_deg)||frame.fovx_deg<=10||frame.fovx_deg>=170||frame.fovy_deg<=10||frame.fovy_deg>=150)return false;
            lens=new CameraLens(.5f/Mathf.Tan(frame.fovx_deg*Mathf.Deg2Rad/2),.5f/Mathf.Tan(frame.fovy_deg*Mathf.Deg2Rad/2),.5f,.5f);
        }
        return Finite(lens.HorizontalFov)&&Finite(lens.VerticalFov)&&lens.HorizontalFov>10&&lens.HorizontalFov<170&&lens.VerticalFov>10&&lens.VerticalFov<150;
    }
    public static bool TryStereo(CameraFrame frame,out CameraLens left,out CameraLens right) {
        right=default;
        if(!TryCreate(frame,out left))return false;
        var calibration=frame.intrinsics;
        if(calibration?.stereo_layout!="side_by_side"||calibration.eye!="left"||calibration.right_eye?.eye!="right"||
           !Finite(calibration.stereo_baseline_m)||calibration.stereo_baseline_m<.02f||calibration.stereo_baseline_m>.3f||
           !Finite(calibration.clock_uncertainty_s)||calibration.clock_uncertainty_s<0||calibration.clock_uncertainty_s>.02f)return false;
        var eye=calibration.right_eye;
        return TryCreate(new CameraFrame{width=frame.width,height=frame.height,
            intrinsics=new CameraIntrinsics{width=eye.width,height=eye.height,fx=eye.fx,fy=eye.fy,cx=eye.cx,cy=eye.cy,
                projection=eye.projection,pixel_coordinates=eye.pixel_coordinates,eye=eye.eye}},out right);
    }
    public static bool StereoRasterMatches(CameraFrame frame,int width,int height) {
        if(width<=0||height<=0||width%2!=0||!TryStereo(frame,out _,out _))return false;
        // Encoding may downscale the complete pair. It must retain its aspect,
        // both halves, and each eye's source-raster calibration.
        return Mathf.Abs(width/(float)height-2f*frame.width/frame.height)<=2f/height;
    }
    public Vector3 Ray(float u,float v)=>new Vector3((u-cx)/fx,(cy-(1-v))/fy,1).normalized;
    public Vector2 ImageUv(Vector3 point)=>new Vector2(fx*point.x/point.z+cx,cy-fy*point.y/point.z);
    public bool Visible(Vector3 point) {
        if(!Finite(point.x)||!Finite(point.y)||!Finite(point.z)||point.z<=.05f)return false;
        var uv=ImageUv(point);return uv.x>0&&uv.x<1&&uv.y>0&&uv.y<1;
    }
    public bool SameAs(CameraLens other)=>fx==other.fx&&fy==other.fy&&cx==other.cx&&cy==other.cy;
}
