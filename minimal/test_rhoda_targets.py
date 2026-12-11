"""Selected Rhoda target gates only; no owner/plant/native service."""
from pathlib import Path
import math,sys
from dataclasses import replace
from types import SimpleNamespace
import numpy as np,pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'candidate/src'))
from teleop_v2.target_rejection import TargetValidator,TargetLimits
from teleop_v2.domain import Intent,SourceTime,GenerationStamp,FrameReference,PresentedFrame
from teleop_v2.mapping import Pose

def intent(x=0.,*,t=1_000_000_000,sequence=1,side='left',generation=1,yaw=0.):
 return Intent(side,'operator',GenerationStamp('session',generation,0,'config','model',0,1),sequence,SourceTime('xr',t,t,t+1_000_000_000,t),Pose((x,0.,0.),(0.,0.,math.sin(yaw/2),math.cos(yaw/2))),PresentedFrame(FrameReference('view',1,'profile'),t,t+500_000_000),'sim')
def measured(x=0.):return (np.array([x,0.,0.]),np.eye(3))
def validator(rate=0):return TargetValidator(source_clock_rate_bound_ppm=rate)

def test_realistic_half_metre_per_second_stream_is_accepted_in_robot_units():
 v=validator(100)
 for i in range(121):
  t=1_000_000_000+round(i/60*1e9);x=.5*i/60;row=intent(x,t=t,sequence=i+1)
  assert v.check(row,measured(x-.02),t+4_000_000) is None
 assert .5<=v.last_detail['linear_velocity_m_s']<.501

def test_current_measured_pose_not_previous_target_bounds_jump():
 v=validator();assert v.check(intent(.1),measured(.1),1_000_000_000) is None
 row=intent(.11,t=1_020_000_000,sequence=2)
 assert v.check(row,measured(-.2),row.source.original)=='target_pose_jump'
 assert v.history['left'][1]==1_000_000_000

def test_continuous_lag_can_recover_without_allowing_a_jump_or_a_new_grab_to_skip_checks():
 v=validator();start=1_000_000_000
 for i in range(9):
  t=start+50_000_000*i
  assert v.check(intent(.04*i,t=t,sequence=i+1),measured(),t,track_position_lag=True) is None
 t+=50_000_000
 assert v.check(intent(.32,t=t,sequence=10),measured(),t,track_position_lag=True) is None
 t+=50_000_000
 assert v.check(intent(.58,t=t,sequence=11),measured(),t,track_position_lag=True)=='target_pose_jump'
 assert v.check(intent(.32,t=t,sequence=1,generation=2),measured(),t,track_position_lag=True)=='target_pose_jump'

def test_inclusive_position_and_shortest_orientation_limits():
 v=validator();assert v.check_current(intent(.2,yaw=1.5),measured(),1_000_000_000) is None
 assert v.check_current(intent(.200001),measured(),1_000_000_000)=='target_pose_jump'
 assert v.check_current(intent(yaw=1.500001),measured(),1_000_000_000)=='target_orientation_jump'
 q=intent(yaw=1.5);q=replace(q,goal=Pose(q.goal.position,tuple(-x for x in q.goal.orientation)))
 assert v.check_current(q,measured(),1_000_000_000) is None

def test_fast_original_stream_rejects_even_after_slow_receipt():
 v=validator();a=intent();assert v.check(a,measured(),a.source.original) is None
 b=intent(.03,t=a.source.original+10_000_000,sequence=2)
 assert v.check(b,measured(),b.source.original+100_000_000)=='target_linear_velocity'
 assert v.history['left'][1]==a.source.original
 c=intent(.01,t=a.source.original+20_000_000,sequence=3)
 assert v.check(c,measured(),c.source.original) is None

def test_original200ms_expiry_and_future_clock_cannot_renew():
 row=intent();v=validator();assert v.check_current(row,measured(),row.source.original+199_999_999) is None
 assert v.check_current(row,measured(),row.source.original+200_000_000)=='target_source_stale'
 assert v.check_current(row,measured(),row.source.original-1)=='target_source_clock'
 assert not v.history

def test_commit_recheck_is_stateless_and_uses_current_measured_pose():
 v=validator();a=intent();v.check(a,measured(),a.source.original);saved=dict(v.history)
 b=intent(.05,t=a.source.original+100_000_000,sequence=2)
 assert v.check_current(b,measured(),b.source.original) is None and v.history==saved
 assert v.check_current(b,measured(-.2),b.source.original)=='target_pose_jump'
 assert v.history==saved

def test_grab_context_resets_velocity_history_and_arms_are_independent():
 v=validator();a=intent();v.check(a,measured(),a.source.original)
 b=intent(.15,t=a.source.original+1,sequence=1,generation=2)
 assert v.check(b,measured(.15),b.source.original) is None
 c=intent(-.1,t=a.source.original+2,sequence=1,side='right')
 assert v.check(c,measured(-.1),c.source.original) is None
 assert len(v.history)==2

@pytest.mark.parametrize('bad',[math.nan,math.inf,-math.inf])
def test_invalid_numbers_reject_without_poisoning_history(bad):
 v=validator();a=intent();v.check(a,measured(),a.source.original);saved=dict(v.history);forged=SimpleNamespace(**a.__dict__);forged.goal=SimpleNamespace(position=(bad,0.,0.),orientation=(0.,0.,0.,1.))
 assert v.check(forged,measured(),a.source.original)=='target_nonfinite' and v.history==saved

def test_rate_uncertainty_and_replay_keep_original_bounds():
 v=validator(100);a=intent();v.check(a,measured(),a.source.original);b=intent(.02,t=a.source.original+10_000_000,sequence=2)
 assert v.check(b,measured(),b.source.original)=='target_linear_velocity'
 assert v.check(a,measured(),a.source.original) is None
 assert v.check(replace(a,goal=Pose((.001,0,0),(0,0,0,1))),measured(),a.source.original)=='target_source_replay'

def test_policy_values_are_explicit_positive_and_bounded_clock_rate():
 with pytest.raises(ValueError):TargetLimits(position_jump_m=0)
 with pytest.raises(ValueError):TargetValidator(source_clock_rate_bound_ppm=None)
