using System;
using System.Runtime.InteropServices;
using UnityEngine;
using UnityEngine.XR.OpenXR;
using UnityEngine.XR.OpenXR.Features;
#if UNITY_EDITOR
using UnityEditor;
using UnityEditor.XR.OpenXR.Features;
#endif

#if UNITY_EDITOR
[OpenXRFeature(UiName="Teleoperation display cadence",BuildTargetGroups=new[]{BuildTargetGroup.Android},
    Company="Feather Operator",Desc="Requests 90 Hz when the runtime supports it, otherwise keeps its supported rate.",
    Version="1.0.0",FeatureId="teleop.display.cadence",OpenxrExtensionStrings="XR_FB_display_refresh_rate")]
#endif
public sealed class CameraRefreshFeature : OpenXRFeature {
    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    delegate int GetProc(ulong instance,[MarshalAs(UnmanagedType.LPStr)]string name,out IntPtr function);
    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    delegate int RequestRate(ulong session,float rate);
    RequestRate request;
    protected override bool OnInstanceCreate(ulong instance) {
        if(!OpenXRRuntime.IsExtensionEnabled("XR_FB_display_refresh_rate"))return false;
        var get=Marshal.GetDelegateForFunctionPointer<GetProc>(xrGetInstanceProcAddr);
        if(get(instance,"xrRequestDisplayRefreshRateFB",out var pointer)!=0||pointer==IntPtr.Zero)return false;
        request=Marshal.GetDelegateForFunctionPointer<RequestRate>(pointer);return true;
    }
    protected override void OnSessionBegin(ulong session) {
        int result=request==null?-1:request(session,90);
        Debug.Log("QUEST_DISPLAY requested_hz=90 xr_result="+result+"; actual cadence requires runtime measurement");
    }
}
