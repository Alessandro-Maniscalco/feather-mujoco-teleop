using System;
using UnityEngine;
using FeatherTeleop.Protobuf;

// Pure scripted contracts. No SDK, camera, device or physical actuator access.
public static class PhysicalControlProbe {
    public static void Candidate(){Run();StereoPreviewProbe.Candidate();}
    public static void Run() {
        int checks=0;void Check(bool value,string why){checks++;if(!value)throw new Exception("PHYSICAL_CONTROL_FAILED "+why);}
        WristStatus Wrist(float y)=>new WristStatus{position=new[]{.7f,y,.8f},rotation_xyzw=new float[]{0,0,0,1},observed_s=40,age_upper_s=.03};
        var caps=new PhysicalCapabilities{version=1,owner_qualified=true,path_qualified=true,stop_qualified=true,
            measured_feedback=true,wrist_goals=true,wrist_goal_control=true,calibration=true,camera_registration=true};
        var status=new ServerStatus{source_kind="physical_robot",protocol_version=2,runtime_epoch="scripted-owner",
            model_sha256=new string('a',64),capabilities=caps,control_eligible=true,measured_robot_feedback_qualified=true,
            physical_extrinsics_qualified=true,hands=new HandsStatus{left=Wrist(.4f),right=Wrist(-.4f)}};
        var state=new StateMessage{SimulationOnly=false,ActuatorEnabled=true};
        Check(PhysicalSourceGate.ValidState(state,status)&&PhysicalSourceGate.Qualified(status),"explicit declared physical contract accepted");
        state.SimulationOnly=true;Check(!PhysicalSourceGate.ValidState(state,status),"simulator cannot be physical feedback");state.SimulationOnly=false;
        status.source_kind="physical_preview";Check(!PhysicalSourceGate.ValidState(state,status),"camera preview cannot be robot feedback");status.source_kind="physical_robot";
        caps.version=0;Check(!PhysicalSourceGate.ValidState(state,status),"missing capability version rejected");caps.version=1;
        foreach(string key in new[]{"owner_qualified","path_qualified","stop_qualified","measured_feedback","wrist_goals","wrist_goal_control","calibration","camera_registration"}) {
            var field=typeof(PhysicalCapabilities).GetField(key);field.SetValue(caps,false);
            Check(!PhysicalSourceGate.Qualified(status),key+" independently inhibits movement");field.SetValue(caps,true);
        }
        status.control_eligible=false;Check(!PhysicalSourceGate.Qualified(status),"shadow is non-executing");status.control_eligible=true;
        status.hands.left.observed_s=0;Check(!PhysicalSourceGate.Qualified(status),"call-time/default pose cannot be measured feedback");status.hands.left.observed_s=40;
        status.hands.right.age_upper_s=.251;Check(!PhysicalSourceGate.Qualified(status),"stale individual wrist inhibits control");status.hands.right.age_upper_s=.03;
        status.hands.left.rotation_xyzw=new float[4];Check(!PhysicalSourceGate.Qualified(status),"invalid quaternion inhibits control");status.hands.left.rotation_xyzw=new float[]{0,0,0,1};
        status.model_sha256="unknown";Check(!PhysicalSourceGate.Qualified(status),"missing model fingerprint inhibits control");status.model_sha256=new string('a',64);
        var pixels=new CameraFrame{frame_id=7,capture_time_s=40,width=1280,height=720,view="robot",fovx_deg=101,fovy_deg=69,
            camera=new FrameCameraPose{position=new float[3],forward=new float[]{1,0,0},up=new float[]{0,0,1}},
            left=new HandScreenBox{position=new float[3],rotation_xyzw=new float[]{0,0,0,1}},
            right=new HandScreenBox{position=new float[3],rotation_xyzw=new float[]{0,0,0,1}}};
        Check(!PhysicalSourceGate.TryRegister(status,pixels,out _),"capability booleans alone cannot register wrists");
        var pose=pixels.Copy();pose.camera.position=new float[]{.1f,0,.9f};pose.left.position=status.hands.left.position;pose.right.position=status.hands.right.position;
        status.camera_registration=new PhysicalCameraRegistration{version=1,runtime_epoch=status.runtime_epoch,registration_epoch="scripted-camera",
            model_sha256=status.model_sha256,mount_sha256=new string('b',64),sample_before_s=39.99,sample_after_s=40.01,frame=pose};
        status.registration_binding=new PhysicalRegistrationBinding{version=1,runtime_epoch=status.runtime_epoch,registration_epoch="scripted-camera",
            model_sha256=status.model_sha256,mount_sha256=status.camera_registration.mount_sha256};
        Check(PhysicalSourceGate.TryRegister(status,pixels,out var registered),"exact source pair and qualified model/mount record accepted");
        Check(registered.camera.position[0]==.1f&&pixels.camera.position[0]==0&&registered.width==pixels.width,"geometry merged without changing decoded source or raster");
        pose.frame_id=8;Check(!PhysicalSourceGate.TryRegister(status,pixels,out _),"other video frame cannot supply wrist registration");pose.frame_id=7;
        pose.capture_time_s=40.02;Check(!PhysicalSourceGate.TryRegister(status,pixels,out _),"other capture time cannot supply wrist registration");pose.capture_time_s=40;
        status.camera_registration.runtime_epoch="retired-owner";Check(!PhysicalSourceGate.TryRegister(status,pixels,out _),"retired SDK owner cannot rebase geometry");status.camera_registration.runtime_epoch=status.runtime_epoch;
        status.camera_registration.mount_sha256="unknown";Check(!PhysicalSourceGate.TryRegister(status,pixels,out _),"unknown mount cannot be registered");status.camera_registration.mount_sha256=new string('b',64);
        status.camera_registration.sample_after_s=40.1;Check(!PhysicalSourceGate.TryRegister(status,pixels,out _),"wide model observation bracket rejected");status.camera_registration.sample_after_s=40.01;
        pose.camera.forward=new float[]{0,0,1};Check(!PhysicalSourceGate.TryRegister(status,pixels,out _),"parallel camera axes rejected");pose.camera.forward=new float[]{1,0,0};
        PosePacket Packet()=>new PosePacket{left=new TrackedPose{clutch=true},right=new TrackedPose{clutch=true},left_grab_id=3,right_grab_id=4,
            wrist_targets_base_frame=true,wrist_targets_robot_frame=true,camera_teleop=true,camera_yaw_axis=1,camera_pitch_axis=1,
            base_forward_axis=1,base_turn_axis=1,torso_lift_axis=1,hand_control_enabled=true,left_closure=1,right_closure=1,action="calibrate"};
        var packet=Packet();PhysicalSourceGate.RestrictPacket(packet,status,true);
        Check(packet.left.clutch&&packet.left_grab_id==3&&packet.action=="calibrate","qualified arm calibration/grip mapping retained");
        Check(!packet.camera_teleop&&packet.camera_yaw_axis==0&&packet.base_forward_axis==0&&packet.torso_lift_axis==0&&!packet.hand_control_enabled,"unbound head/base/torso/grippers suppressed");
        packet=Packet();PhysicalSourceGate.RestrictPacket(packet,status,false);
        Check(!packet.left.clutch&&!packet.right.clutch&&packet.left_grab_id==0&&!packet.wrist_targets_base_frame&&packet.action=="","unregistered pixels cannot enable any wrist movement");
        foreach(string action in new[]{"enable","disable","home","initialize"})Check(!PhysicalSourceGate.CanAction(status,action,true),"no SDK lifecycle request: "+action);
        status.control_eligible=false;Check(PhysicalSourceGate.CanAction(status,"stop",false),"Stop survives loss of motion capability");
        var cache=new PhysicalRegistrationCache(2);
        Check(cache.Accept(status.camera_registration,status.registration_binding,40.02)&&cache.Count==1,"per-frame proof arrives before delayed video");
        Check(cache.Get(7,40.25)?.frame.frame_id==7&&cache.Get(8,40.25)==null,"delayed pixels use exact proof, unknown ID never substitutes latest");
        Check(!cache.Accept(status.camera_registration,status.registration_binding,40.03),"reordered/repeated proof discarded");
        Check(cache.Get(7,40.6)==null,"expired proof cannot be reused");
        var old=status.camera_registration.registration_epoch;status.camera_registration.registration_epoch="retired-camera";
        Check(!cache.Accept(status.camera_registration,status.registration_binding,40.03),"retired camera binding discarded");status.camera_registration.registration_epoch=old;
        Debug.Log("QUEST_PHYSICAL_CONTROL_PASSED "+checks+" checks; injected protocol/geometry only, no physical acceptance");
    }
}
