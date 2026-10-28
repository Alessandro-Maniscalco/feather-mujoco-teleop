"""Test-only measured torso/source geometry; no control or model construction."""
import math
import numpy as np
from teleop_v2.camera_mount import ZED_X_NOMINAL_MOUNT,optical_in_head
POLICY='original_capture_torso_coherent_v1'
GEOMETRY=dict(mount_hash=ZED_X_NOMINAL_MOUNT,head_origin_base_z_m=1.687776,
 optical_in_head=optical_in_head(ZED_X_NOMINAL_MOUNT).reshape(-1).tolist(),
 source='pinned scene.xml base/column/neck/head chain; nominal camera mount')

def measured_torso(capture):
    if capture.get('mount_hash')!=GEOMETRY['mount_hash'] or capture.get('source',{}).get('clock_epoch')!='local-monotonic':raise ValueError('torso_capture_identity')
    matrices=[]
    for key in ('base_world','left_world','right_world'):
        matrix=np.asarray(capture.get(key),dtype=float)
        if matrix.shape!=(16,) or not np.isfinite(matrix).all():raise ValueError('torso_capture_transform')
        matrix=matrix.reshape(4,4);r=matrix[:3,:3]
        if not np.array_equal(matrix[3],[0,0,0,1]) or not np.allclose(r.T@r,np.eye(3),atol=1e-8,rtol=0) or abs(np.linalg.det(r)-1)>1e-8:raise ValueError('torso_capture_rigid_transform')
        matrices.append(matrix)
    base,left,right=matrices
    if not np.allclose(left[:3,:3],right[:3,:3],atol=1e-10,rtol=0):raise ValueError('torso_stereo_rotation')
    center=left.copy();center[:3,3]=(left[:3,3]+right[:3,3])/2
    value=float((np.linalg.inv(base)@center@np.linalg.inv(np.asarray(GEOMETRY['optical_in_head']).reshape(4,4)))[2,3]-GEOMETRY['head_origin_base_z_m'])
    if not -.57515<=value<=-.0252:raise ValueError('torso_capture_lift_range')
    return value

def goal_position(motif,side,phase_s):
    t=phase_s if phase_s<=2 else 2+(phase_s-2)%10
    t=max(0.,t);i=min(10799,math.floor(t*60));a,b=motif[i:i+2];u=min(1.,max(0.,(t-a['time_s'])/(b['time_s']-a['time_s'])))
    return (1-u)*np.asarray(a['goals'][side]['position'])+u*np.asarray(b['goals'][side]['position'])

def goal_orientation(motif,side,phase_s):
    t=max(0.,phase_s if phase_s<=2 else 2+(phase_s-2)%10);i=min(10799,math.floor(t*60));a,b=motif[i:i+2];u=min(1.,max(0.,(t-a['time_s'])/(b['time_s']-a['time_s'])))
    q0=np.asarray(a['goals'][side]['orientation']);q1=np.asarray(b['goals'][side]['orientation']);dot=float(q0@q1)
    if dot<0:q1=-q1;dot=-dot
    # Match the source's pinned THREE.Quaternion.slerp interpolation policy.
    # Small angles use normalized lerp; the spherical branch is not renormalized.
    if dot<.9995:
        angle=math.acos(dot)
        return (math.sin((1-u)*angle)*q0+math.sin(u*angle)*q1)/math.sin(angle)
    q=(1-u)*q0+u*q1
    return q/np.linalg.norm(q)
