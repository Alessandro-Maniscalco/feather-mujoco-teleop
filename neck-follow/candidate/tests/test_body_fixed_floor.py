"""Fixed-world floor has no uncertain robot root; independent distance oracle."""
from dataclasses import replace
import math,json
import mujoco,numpy as np,pytest
from teleop_v2.body_geometry import BodyGeometry
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.model import PROJECT
from test_body_geometry import body


def test_fixed_floor_enclosure_is_explicit_and_cannot_reuse_other_policy_certificates(body):
    legacy,q=body;model=legacy.model
    fixed=BodyGeometry(model,root_translation_error_m=.0002,root_rotation_error_rad=.0006,
        root_pose_error_policy='fixed_world_floor_v1')
    assert np.array_equal(fixed.first,legacy.first)and np.array_equal(fixed.second,legacy.second)
    assert np.array_equal(fixed.clearances,legacy.clearances)and np.array_equal(fixed.levers,legacy.levers)
    assert fixed.proof_identity!=legacy.proof_identity
    wider=BodyGeometry(model,root_translation_error_m=.0002,root_rotation_error_rad=.0008,
        root_pose_error_policy='fixed_world_floor_v1')
    assert np.all(wider.required>=fixed.required)
    limits=BodyMotionProfile.load(PROJECT/'profiles/body-motion-rounded-interval-prospective.json')
    assert fixed.validator(limits).model.identity!=legacy.validator(limits).model.identity
    with pytest.raises(ValueError):BodyGeometry(model,root_pose_error_policy='unknown')


def test_all_floor_pairs_bound_measured_rigid_root_motion_against_exact_mujoco_distances(body):
    legacy,q=body;m=legacy.model.mj
    geometry=BodyGeometry(legacy.model,root_translation_error_m=.0002,root_rotation_error_rad=.0006,
        root_pose_error_policy='fixed_world_floor_v1')
    floor=m.geom('floor').id;assert m.geom_bodyid[floor]==0
    selected=np.flatnonzero((geometry.first==floor)|(geometry.second==floor));assert len(selected)>100
    data=mujoco.MjData(m);data.qpos[:]=q;mujoco.mj_forward(m,data)
    before=np.array([mujoco.mj_geomDistance(m,data,int(geometry.first[i]),int(geometry.second[i]),100.,None)for i in selected])
    # Detached geometry scratch, never actuator integration or a motion pass.
    for axis in(0,1):
        for sign in(-1,1):
            for dz in(-.0002,.0002):
                for yaw in(-.7,.7):
                    tilt=np.zeros(4);tilt[0]=math.cos(.0006/2);tilt[axis+1]=sign*math.sin(.0006/2)
                    heading=np.array((math.cos(yaw/2),0.,0.,math.sin(yaw/2)))
                    intermediate=np.empty(4);rotation=np.empty(4)
                    mujoco.mju_mulQuat(intermediate,tilt,q[3:7]);mujoco.mju_mulQuat(rotation,heading,intermediate)
                    data.qpos[:]=q;data.qpos[:3]+=np.array((.25,-.31,dz));data.qpos[3:7]=rotation;mujoco.mj_forward(m,data)
                    after=np.array([mujoco.mj_geomDistance(m,data,int(geometry.first[i]),int(geometry.second[i]),100.,None)for i in selected])
                    assert np.all(after>=before-geometry.scene_error[selected]-1e-10),float(np.min(after-before+geometry.scene_error[selected]))
