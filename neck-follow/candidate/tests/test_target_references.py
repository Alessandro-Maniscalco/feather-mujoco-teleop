"""Persistent local references: no source authority or collision qualification."""
import json
from pathlib import Path
from dataclasses import replace
import numpy as np
import pytest
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_groups import GroupProfile
from teleop_v2.motion import JointState
from teleop_v2.target_references import TargetExecutor,TargetBodyReferences,TargetWheelReferences
from teleop_v2.body_dynamics import DynamicsLimits
ROOT=Path(__file__).resolve().parents[1]
@pytest.fixture(scope="module")
def profile():return BodyMotionProfile.load(ROOT/"profiles/body-motion-owner40-v070-prospective.json")
@pytest.mark.parametrize("axis,goal",[(0,.4),(1,1.1)])
def test_latest_replacement_retains_exact_current_position_velocity_acceleration(profile,axis,goal):
 r=TargetExecutor(JointState.create([0.,1.]),GroupProfile(profile,"head"));now=1000000000
 for i in range(400):
  if i%20==0:
   before=r.state;r.replace([goal if axis==0 else .1,goal if axis==1 else 1.],now+200000000,now)
   for k in("position","velocity","acceleration"):np.testing.assert_array_equal(getattr(r.state,k),getattr(before,k))
  before=r.state;candidate=r.preview(now+2000000);r.adopt()
  assert np.all(abs(candidate.velocity)<=r.profile.reference_velocity+1e-9)
  assert np.all(abs(candidate.acceleration)<=r.profile.reference_acceleration+1e-9)
  assert np.all(abs(candidate.acceleration-before.acceleration)<=r.profile.reference_jerk*.002+1e-9)
  now+=2000000
 assert abs(r.state.position[axis]-goal)<.002
def test_original_deadline_triggers_one_analytic_brake_without_target_or_timestamp_renewal(profile):
 r=TargetExecutor(JointState.create([0.,1.]),GroupProfile(profile,"head"));now=1000000000;expiry=now+200000000
 r.replace([.5,1.],expiry,now);positions=[]
 for i in range(600):
  r.preview(now+2000000);r.adopt();positions.append(r.state.position.copy());now+=2000000
  if now>=expiry:assert r.mode!="pursuit"
 assert r.mode=="hold"and r.deadline_ns==expiry and np.max(abs(r.state.velocity))==0 and np.max(abs(r.state.acceleration))==0
 assert r.state.position[0]<.5
def test_velocity_mode_continues_after_target_speed_is_reached_until_original_expiry(profile):
 r=TargetExecutor(JointState.create([-.3]),GroupProfile(profile,"torso"),velocity=True);now=1000000000
 for i in range(300):
  if i%20==0:r.replace([.02],now+200000000,now,velocity=True)
  r.preview(now+2000000);r.adopt();now+=2000000
 assert r.state.position[0]>-.292 and r.mode=="pursuit"and abs(r.state.velocity[0]-.02)<1e-10
@pytest.mark.parametrize("kind",["position","velocity","deadline","nan"])
def test_invalid_target_never_changes_executing_state(profile,kind):
 r=TargetExecutor(JointState.create([0.,1.]),GroupProfile(profile,"head"));before=r.state
 target=[3.,1.]if kind=="position"else[2.,0.]if kind=="velocity"else[float("nan"),1.]if kind=="nan"else[.1,1.]
 with pytest.raises(ValueError):r.replace(target,1000000000 if kind=="deadline"else 1200000000,1000000000,velocity=kind=="velocity")
 for k in("position","velocity","acceleration"):np.testing.assert_array_equal(getattr(r.state,k),getattr(before,k))
def test_wheel_twist_is_proportional_and_new_heading_waits_for_completed_stop():
 limits=DynamicsLimits.load(ROOT/"profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json").wheels
 r=TargetWheelReferences(JointState.create([0.,0.,0.]),limits);now=1000000000
 for i in range(80):
  if i%20==0:r.replace([1.,.5,-.25],now+200000000,now)
  r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
 np.testing.assert_allclose(r.state.velocity,r.state.velocity[0]*np.array([1.,.5,-.25]),rtol=0,atol=1e-10)
 with pytest.raises(ValueError,match="twist_change"):r.replace([.5,1.,0.],now+200000000,now)
 r.brake()
 for i in range(600):r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
 assert r.at_rest
 r.replace([.5,1.,0.],now+200000000,now)

def test_active_independent_wheel_targets_change_twist_and_keep_limits_expiry_stop():
 limits=replace(DynamicsLimits.load(ROOT/"profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json").wheels,
     brake_policy="independent_axis_v1")
 r=TargetWheelReferences(JointState.create([0.,0.,0.]),limits,enforce_brake_envelope=False)
 now=1000000000;deadline=now+200000000
 r.replace([1.,.5,-.25],deadline,now)
 for i in range(40):
  before=r.state;r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
  assert np.all(abs(r.state.velocity)<=limits.reference_velocity+1e-9)
  assert np.all(abs(r.state.acceleration)<=limits.reference_acceleration+1e-9)
  assert np.all(abs(r.state.acceleration-before.acceleration)<=limits.reference_jerk*.002+1e-9)
 r.replace([-.2,.8,.3],deadline,now)
 for _ in range(20):
  before=r.state;r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
  assert np.all(abs(r.state.velocity)<=limits.reference_velocity+1e-9)
  assert np.all(abs(r.state.acceleration-before.acceleration)<=limits.reference_jerk*.002+1e-9)
 assert r.reference.deadline_ns==deadline
 expiry=now+40000000;r.replace([-.8,.6,-.3],expiry,now)
 while now<expiry:
  before=r.state;r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
  assert np.all(abs(r.state.velocity)<=limits.reference_velocity+1e-9)
  assert np.all(abs(r.state.acceleration-before.acceleration)<=limits.reference_jerk*.002+1e-9)
 assert r.reference.mode!="pursuit"and r.reference.deadline_ns==expiry
 r.brake()
 for _ in range(600):
  if r.at_rest:break
  r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
 assert r.at_rest and np.max(abs(r.state.velocity))==0 and np.max(abs(r.state.acceleration))==0

@pytest.mark.parametrize("side",("left","right"))
def test_arm_slots_match_sdk_time_synchronization_and_reversal_stays_continuous(profile,side):
 from ruckig import Synchronization
 from test_simple_body_runtime import configuration
 # Qualified numerical arm profile; no plant/collision assertion.
 q=np.array([0.,.15,0.,-.1,0.,0.,0.]if side=="left"else[0.,-.15,0.,.1,0.,0.,0.])
 r=TargetExecutor(JointState.create(q),GroupProfile(profile,side),synchronize=True)
 assert r.request.synchronization==Synchronization.Time
 now=1000000000;goal=q+np.array([.2,.02,0.,0.,.03,0.,.01])
 for i in range(700):
  if i%20==0:
   before=r.state;r.replace(goal if i<200 else q,now+200000000,now)
   for k in("position","velocity","acceleration"):np.testing.assert_array_equal(getattr(r.state,k),getattr(before,k))
  previous=r.state;r.preview(now+2000000);r.adopt();now+=2000000
  assert np.all(abs(r.state.velocity)<=r.profile.reference_velocity+1e-9)
  assert np.all(abs(r.state.acceleration-previous.acceleration)<=r.profile.reference_jerk*.002+1e-9)
 np.testing.assert_allclose(r.state.position,q,atol=1e-9,rtol=0)
 assert r.at_rest

def _independent_wheel_references():
    limits=replace(DynamicsLimits.load(ROOT/"profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json").wheels,
        brake_policy="independent_axis_v1")
    return TargetWheelReferences(JointState.create([0.,0.,0.]),limits,enforce_brake_envelope=False)


def test_native_wheel_export_keeps_three_independent_profiles_and_brake_scales():
    import sys
    sys.path.insert(0,str(ROOT.parent/"minimal"))
    from native_execution import NativeExecution
    r=_independent_wheel_references()
    r.replace([.8,.4,-.3],1200000000,1000000000)
    native=object.__new__(NativeExecution)
    packed=native.export(r.reference,5)
    assert packed.shape==(3,64)
    np.testing.assert_array_equal(packed[:,60],np.ones(3))
    np.testing.assert_array_equal(packed[:,61],np.ones(3))
    np.testing.assert_allclose(packed[:,3],[.8,.4,-.3],rtol=0,atol=1e-12)


def test_native_wheel_brake_sync_changed_twist_then_stop_has_no_stale_fallback():
    r=_independent_wheel_references()
    ref=r.reference;now=1000000000;expired=now+200000000
    r.replace([.8,.4,-.3],expired,now)
    now=expired+20000000
    native_state=JointState.create([.1,-.2,.3],[.2,-.3,.4],[.1,-.1,.05])
    ref.native_sync(native_state,"braking")
    assert ref.mode=="braking" and ref._native_braking
    for field in("position","velocity","acceleration"):
        np.testing.assert_array_equal(getattr(ref.state,field),getattr(native_state,field))
    preview=ref.preview_brake()
    assert np.isfinite(preview.position).all() and np.isfinite(preview.velocity).all()
    new_deadline=now+200000000
    before=ref.state
    r.replace([-.2,.7,.25],new_deadline,now)
    assert ref.mode=="pursuit" and not ref._native_braking
    assert ref._executor._fallback is None
    for field in("position","velocity","acceleration"):
        np.testing.assert_array_equal(getattr(ref.state,field),getattr(before,field))
    r.brake()
    assert ref.mode=="braking" and ref._executor._brake is not None
    assert ref._executor._fallback is None
    for _ in range(700):
        if r.at_rest:break
        r.preview(now+2000000);r.adopt(now+2000000);now+=2000000
    assert r.at_rest
    assert np.max(abs(r.state.velocity))==0 and np.max(abs(r.state.acceleration))==0

