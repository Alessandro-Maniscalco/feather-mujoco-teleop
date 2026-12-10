using UnityEngine;

// R3 owns the stick while lifting. Camera routing resumes only after neutral.
public sealed class RightStickRouter {
    bool held,used,awaitNeutral;
    double began;
    public void Reset(){held=used=false;awaitNeutral=true;}
    public void Route(Vector2 stick,bool pressed,bool tracked,double now,out Vector2 camera,out float lift,out bool toggleView){
        camera=Vector2.zero;lift=0;toggleView=false;
        if(!tracked){Reset();return;}
        stick=Vector2.ClampMagnitude(stick,1);
        bool neutral=stick.sqrMagnitude<.0225f;
        if(pressed){
            if(!held){began=now;used=false;}
            held=true;awaitNeutral=true;used|=!neutral;
            lift=Mathf.Abs(stick.y)>.15f?stick.y:0;
            return;
        }
        if(held){
            held=false;
            toggleView=!used&&neutral&&now-began<=.35;
        }
        if(awaitNeutral){if(neutral)awaitNeutral=false;return;}
        camera=stick;
    }
}
