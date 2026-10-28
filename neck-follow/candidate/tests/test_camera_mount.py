"""Synthetic calibration and exact measured snapshot render, no Quest claim."""
from dataclasses import replace
import json
import numpy as np
import pytest
from teleop_v2.camera_mount import HEAD_MOUNT,HEAD_CALIBRATION,WORLD_MOUNT,measured_head_camera,optical_in_head
from teleop_v2.domain import FrameReference
from teleop_v2.plant import MujocoPlant
from teleop_v2.rendering import SceneSnapshot,RenderWorker,StereoProfile
from test_rendering import wait_frame


def fiducial_errors(frame,points,expected_eyes,profile):
    pixels=np.frombuffer(frame.pixels,np.uint8).reshape(frame.height,frame.width,3).astype(float)
    errors=[]
    for side,offset in (('left',0),('right',profile.width)):
        eye=pixels[:,offset:offset+profile.width];intr=profile.eye(side)
        for index,(point,_) in enumerate(points):
            optical=np.linalg.inv(expected_eyes[side])@np.r_[point,1.]
            expected=np.array([intr.fx*optical[0]/optical[2]+intr.cx,intr.fy*optical[1]/optical[2]+intr.cy])
            weight=np.minimum(eye[:,:,index],eye[:,:,2])-eye[:,:,1-index]
            weight=np.where(weight>80,weight,0.)
            if weight.sum()==0:raise ValueError('missing independent fiducial')
            yy,xx=np.indices(weight.shape)
            measured=np.array([((xx+.5)*weight).sum(),((yy+.5)*weight).sum()])/weight.sum()
            errors.append(float(np.linalg.norm(measured-expected)))
    return errors


def test_asymmetric_measured_transform_and_optical_axes_are_independent_of_control_gain():
    # Known90degree robot-body yaw: body+X maps world+Y, body+Y maps-X.
    rotation=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
    result=measured_head_camera([1.,2.,3.],rotation)
    np.testing.assert_allclose(result[:3,3],[1.03,2.04,3.03],atol=1e-15,rtol=0)
    np.testing.assert_allclose(result[:3,0],[1.,0.,0.],atol=1e-15,rtol=0)
    np.testing.assert_allclose(result[:3,2],[0.,np.cos(np.deg2rad(65)),-np.sin(np.deg2rad(65))],atol=1e-15,rtol=0)
    assert np.linalg.det(result[:3,:3])==pytest.approx(1)
    assert 'gain' not in HEAD_CALIBRATION and 'ipd' not in HEAD_CALIBRATION
    with pytest.raises(TypeError):HEAD_CALIBRATION['downward_pitch_degrees']=0


@pytest.mark.parametrize('fault',['position_shape','rotation_shape','nan','reflection','scale'])
def test_invalid_head_geometry_cannot_produce_capture_pose(fault):
    p=np.zeros(3);r=np.eye(3)
    if fault=='position_shape':p=np.zeros(4)
    elif fault=='rotation_shape':r=np.zeros((4,4))
    elif fault=='nan':p[0]=np.nan
    elif fault=='reflection':r[0,0]=-1
    elif fault=='scale':r[0,0]=1.000001
    with pytest.raises(ValueError):measured_head_camera(p,r)


def test_head_camera_uses_frozen_measured_head_pose_and_matches_explicit_per_eye_render(tmp_path):
    plant=MujocoPlant();observation=plant.observe();profile=StereoProfile()
    body=plant.model.mj.body('head_link_1').id
    # Independent homogeneous composition from the acquisition's MuJoCo FK.
    world=np.eye(4);world[:3,3]=plant.data.xpos[body];world[:3,:3]=plant.data.xmat[body].reshape(3,3)
    a=np.deg2rad(65);local=np.array([[0.,-np.sin(a),np.cos(a),.04],[-1.,0.,0.,-.03],[0.,-np.cos(a),-np.sin(a),.03],[0.,0.,0.,1.]])
    expected=world@local
    points=tuple((tuple((expected@np.array([x,-.05,.8,1.]))[:3]),color)
        for x,color in ((-.13,(1.,0.,1.,1.)),(.13,(0.,1.,1.,1.))))
    head=RenderWorker(plant.model.xml,plant.model.identity,profile,camera_mount=HEAD_MOUNT,oracle_points=points)
    plain=RenderWorker(plant.model.xml,plant.model.identity,profile,oracle_points=points)
    try:
        ref=FrameReference('measured-head',1,profile.identity)
        snapshot=SceneSnapshot.from_observation(observation,ref,camera_mount=HEAD_MOUNT)
        assert snapshot.camera_center_world is None
        with pytest.raises(ValueError):head.offer(replace(snapshot,camera_mount=WORLD_MOUNT))
        with pytest.raises(ValueError):head.offer(replace(snapshot,camera_center_world=tuple(np.eye(4).flat)))
        with pytest.raises(ValueError):SceneSnapshot.from_observation(observation,ref,tuple(np.eye(4).flat),camera_mount=HEAD_MOUNT)
        assert head.offer(snapshot)
        assert plain.offer(SceneSnapshot.from_observation(observation,ref,tuple(expected.flat)))
        first,reference=wait_frame(head),wait_frame(plain)
        # Separate EGL workers can differ by one8bit rounding level even with
        # identical transforms/source. Require every channel within that bound
        # and the original independent quarter-pixel spatial criterion below.
        delta=np.abs(np.frombuffer(first.pixels,np.uint8).astype(np.int16)-np.frombuffer(reference.pixels,np.uint8).astype(np.int16))
        assert np.max(delta)<=1
        assert first.capture.mount_hash==HEAD_MOUNT and reference.capture.mount_hash==WORLD_MOUNT
        assert first.capture.source==snapshot.source and first.capture.wrists_world==snapshot.wrists_world
        expected_eyes={}
        for side,sign in (('left',-1),('right',1)):
            eye=expected.copy();eye[:3,3]+=sign*.032*expected[:3,0]
            expected_eyes[side]=eye
            np.testing.assert_allclose(np.array(getattr(first.capture,side+'_world')).reshape(4,4),eye,atol=1e-14,rtol=0)
            assert getattr(first.capture,side)==profile.eye(side)
        head_errors=fiducial_errors(first,points,expected_eyes,profile)
        reference_errors=fiducial_errors(reference,points,expected_eyes,profile)
        assert max(head_errors)<=.25
        assert max(reference_errors)<=.25
        (tmp_path/'projection.json').write_text(json.dumps({'maximum_rgb_difference':int(np.max(delta)),
            'head_projection_errors_px':head_errors,'reference_projection_errors_px':reference_errors,
            'camera_world':expected.tolist(),'source_ns':snapshot.source.original,
            'camera_mount':HEAD_MOUNT,'plant_steps':plant.revision},indent=2)+'\n')
        # An independently initialized translated/yawed plant supplies a new
        # measurement. Rendering it cannot mutate either plant or reuse old FK.
        qpos=observation.qpos.copy();qpos[:3]=[.1,-.2,.05];qpos[3:7]=[np.cos(.2),0.,0.,np.sin(.2)]
        moved=MujocoPlant(plant.model,initial_qpos=qpos);new=moved.observe()
        snapshot2=SceneSnapshot.from_observation(new,FrameReference('measured-head',2,profile.identity),camera_mount=HEAD_MOUNT)
        assert head.offer(snapshot2);second=wait_frame(head)
        moved_world=np.eye(4);moved_world[:3,3]=moved.data.xpos[body];moved_world[:3,:3]=moved.data.xmat[body].reshape(3,3)
        center=moved_world@local;center[:3,3]-=.032*center[:3,0]
        np.testing.assert_allclose(np.array(second.capture.left_world).reshape(4,4),center,atol=1e-14,rtol=0)
        assert second.capture.source.original==new.sample_ns and second.capture.left_world!=first.capture.left_world
        assert plant.revision==moved.revision==0
        np.testing.assert_array_equal(plant.data.qpos,observation.qpos)
        np.testing.assert_array_equal(moved.data.qpos,qpos)
    finally:
        for worker in (head,plain):
            receipt=worker.close(timeout_s=10)
            assert receipt['exit_code']==0 and not receipt['forced'] and not receipt['alive']


@pytest.mark.parametrize('fault',['none','shift','swap','missing'])
def test_independent_raster_oracle_rejects_pixel_shift_eye_swap_or_missing_marker(fault):
    from types import SimpleNamespace
    profile=StereoProfile(64,48,64,48,left_crop=(0,0),right_crop=(0,0))
    intr=profile.eye('left');left=np.eye(4);right=np.eye(4);right[0,3]=3/intr.fx
    points=tuple((((x+.5-intr.cx)/intr.fx,(24.5-intr.cy)/intr.fy,1.),color)
        for x,color in ((20,(1.,0.,1.,1.)),(44,(0.,1.,1.,1.))))
    pixels=np.zeros((48,128,3),np.uint8)
    for offset,shift in ((0,0),(64,-3)):
        for x,color in ((20,(255,0,255)),(44,(0,255,255))):pixels[24,offset+x+shift]=color
    if fault=='shift':pixels=np.roll(pixels,1,axis=1)
    elif fault=='swap':pixels=np.concatenate((pixels[:,64:],pixels[:,:64]),axis=1)
    elif fault=='missing':pixels[:,:64]=0
    frame=SimpleNamespace(pixels=pixels.tobytes(),width=128,height=48)
    if fault=='missing':
        with pytest.raises(ValueError):fiducial_errors(frame,points,{'left':left,'right':right},profile)
    else:
        assert (max(fiducial_errors(frame,points,{'left':left,'right':right},profile))<=.25) is (fault=='none')
