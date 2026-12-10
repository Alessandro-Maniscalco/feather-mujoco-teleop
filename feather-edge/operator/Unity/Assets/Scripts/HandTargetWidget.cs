using UnityEngine;
using UnityEngine.UI;
using Newtonsoft.Json;

[System.Serializable] public class HandScreenBox {
    public bool visible;
    public float[] center, size;
    public float[] position,rotation_xyzw;
}
[System.Serializable] public class FrameCameraPose { public float[] position,forward,up; }
[System.Serializable] public class CameraFrame {
    // Unity inline class serialization replaces missing/null objects with
    // empty instances. Camera metadata needs absent vs invalid calibration.
    public static CameraFrame Parse(string json)=>JsonConvert.DeserializeObject<CameraFrame>(json);
    public CameraFrame Copy()=>Parse(JsonConvert.SerializeObject(this));
    public long frame_id;
    public string view;
    public int width,height;
    public float fovy_deg,fovx_deg;
    public double capture_time_s;
    public FrameCameraPose camera;
    public CameraIntrinsics intrinsics;
    public HandScreenBox left,right;
}

// A screen-space hand target. It gates the existing clutch, not finger joints.
public class HandTargetWidget : MonoBehaviour {
    RectTransform rect;
    Image fill;
    Image[] borders;
    Text label;
    Color color;
    string side;
    bool previousGrip;
    public bool Held {get;private set;}
    public bool Hover {get;private set;}

    public static HandTargetWidget Create(RectTransform parent,string side,Color color) {
        var go=new GameObject(side+" wrist target",typeof(RectTransform),typeof(Image),typeof(HandTargetWidget));
        go.transform.SetParent(parent,false);
        var widget=go.GetComponent<HandTargetWidget>();widget.rect=go.GetComponent<RectTransform>();
        widget.side=side;widget.color=color;widget.fill=go.GetComponent<Image>();widget.fill.raycastTarget=false;
        widget.borders=new Image[4];
        for(int i=0;i<4;i++) {
            var edge=new GameObject("Outline",typeof(RectTransform),typeof(Image));edge.transform.SetParent(go.transform,false);
            var r=edge.GetComponent<RectTransform>();
            r.anchorMin=i<2?new Vector2(0,i):new Vector2(i-2,0);
            r.anchorMax=i<2?new Vector2(1,i):new Vector2(i-2,1);
            r.sizeDelta=i<2?new Vector2(0,4):new Vector2(4,0);r.anchoredPosition=Vector2.zero;
            widget.borders[i]=edge.GetComponent<Image>();widget.borders[i].raycastTarget=false;
        }
        var text=new GameObject("Interaction state",typeof(RectTransform),typeof(Text));text.transform.SetParent(go.transform,false);
        var tr=text.GetComponent<RectTransform>();tr.anchorMin=new Vector2(.5f,1);tr.anchorMax=tr.anchorMin;tr.sizeDelta=new Vector2(300,36);tr.anchoredPosition=new Vector2(0,24);
        widget.label=text.GetComponent<Text>();widget.label.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        widget.label.fontSize=22;widget.label.alignment=TextAnchor.MiddleCenter;widget.label.raycastTarget=false;
        widget.Paint(false);go.SetActive(false);return widget;
    }

    public bool Step(HandScreenBox box,Transform aim,bool tracked,bool grip,bool allowed) {
        bool valid=PlaceBox(box);
        Hover=valid&&tracked&&ContainsRay(aim);
        if(!tracked||!allowed||!grip)Held=false;
        else if(!previousGrip&&Hover)Held=true;
        previousGrip=grip;
        Paint(allowed&&tracked);
        return Held;
    }

    public bool PlaceBox(HandScreenBox box) {
        bool valid=box!=null&&box.visible&&box.center?.Length==2&&box.size?.Length==2;
        gameObject.SetActive(valid);
        if(valid) {
            var parent=(RectTransform)rect.parent;
            rect.anchoredPosition=new Vector2((box.center[0]-.5f)*parent.rect.width,(.5f-box.center[1])*parent.rect.height);
            rect.sizeDelta=new Vector2(box.size[0]*parent.rect.width,box.size[1]*parent.rect.height);
        }
        return valid;
    }

    bool ContainsRay(Transform aim) {
        if(aim==null)return false;
        var ray=new Ray(aim.position,aim.forward);var plane=new Plane(rect.forward,rect.position);
        if(!plane.Raycast(ray,out float distance)||distance<0)return false;
        var point=rect.InverseTransformPoint(ray.GetPoint(distance));return rect.rect.Contains(new Vector2(point.x,point.y));
    }
    void Paint(bool allowed) {
        var tint=!allowed?new Color(.48f,.52f,.57f):Held?Color.white:Hover?Color.Lerp(color,Color.white,.6f):color;
        foreach(var border in borders)border.color=tint;
        fill.color=new Color(tint.r,tint.g,tint.b,0f);
        label.color=tint;label.text=side+"  "+(!allowed?"CALIBRATE / ENABLE":Held?"HELD":Hover?"GRIP TO MOVE":"AIM HERE");
    }
}
