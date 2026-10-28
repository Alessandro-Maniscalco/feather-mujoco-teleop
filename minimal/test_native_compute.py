"""Current native ingress clock and executor replacement checks."""
from pathlib import Path
from types import SimpleNamespace
import os,sys,time
import numpy as np
import pytest
HERE=Path(__file__).resolve().parent
CANDIDATE=Path(os.environ.get('TELEOP_MINIMAL_TEST_CANDIDATE',str(HERE.parent/'candidate' if (HERE.parent/'candidate').is_dir()else HERE.parent/'neck-follow/candidate')))
sys.path[:0]=[str(HERE),str(CANDIDATE/'src'),str(CANDIDATE/'tools')]
from test_runtime import rig,target




def empty_adapter(rt,f):
 from queue import Empty
 from browser_actions import BrowserActions
 from owner_heap import FrozenHistory
 def empty_clock():raise Empty
 a=BrowserActions.__new__(BrowserActions);a.closed=False;a.runtime=rt;a.dispatcher=f.dispatch
 a.route=SimpleNamespace(transport=SimpleNamespace(take_browser_clock_receipt=empty_clock),take_control_events=lambda:[])
 a.proof=f.proof;a._clock_failed=False;a.counts=dict(clock_proofs=0,clock_conflicts=0)
 a.rows=FrozenHistory(max_records=10,max_record_bytes=8192,max_total_bytes=65536)
 return a

def test_empty_native_pump_polls_original_clock_without_batch_or_journal(rig,monkeypatch):
 rt,f=rig;adapter=empty_adapter(rt,f);called=[]
 original=rt.actions.tick
 monkeypatch.setattr(rt.actions,"tick",lambda now:(called.append(now),original(now)))
 adapter.pump([])
 assert adapter.counts["empty_ingress_polls"]==1 and len(adapter.rows)==0 and not called
 rt._fence(time.monotonic_ns());assert called

def test_empty_native_pump_cannot_hide_input_expiry_before_actual_actuation(rig):
 rt,f=rig;f.acquire();target(rt,f,"left");rt.step();adapter=empty_adapter(rt,f)
 time.sleep(.205);adapter.pump([])
 applied=[];rt.step(sink=lambda o,g,r,w:applied.append(rt.body.mode("left")))
 assert applied and all(mode!="pursuit" for mode in applied)
 assert rt.plant.support_enabled and not rt.faults

def test_empty_native_pump_keeps_original_clock_expiry_fence(rig):
 from dataclasses import replace
 rt,f=rig;adapter=empty_adapter(rt,f)
 adapter.proof=replace(adapter.proof,expires_ns=time.monotonic_ns()-1)
 adapter.pump([]);assert not rt.supervisor.clock_valid
 rt._fence(time.monotonic_ns());assert not rt._common(time.monotonic_ns())

def test_repeated_preview_retains_exact_candidate_but_checks_original_deadline(rig):
 rt,f=rig;f.acquire();target(rt,f,"left")
 ref=rt.body._refs["left"];now=time.monotonic_ns()
 a=ref.preview(now+2_000_000);b=ref.preview(now+2_000_000)
 assert a is b and ref.state is not a
 c=ref.preview(ref.deadline_ns)
 assert ref.mode!="pursuit" and c is not a






@pytest.mark.parametrize("start_mode",["hold","pursuit","braking"])
def test_wheel_replacement_invalidates_full_pending_candidate_and_retains_deadline(start_mode):
 from teleop_v2.target_references import WheelTargetExecutor
 from teleop_v2.motion import JointState
 from teleop_v2.body_dynamics import DynamicsLimits
 limits=DynamicsLimits.load(CANDIDATE/"profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json").wheels
 r=WheelTargetExecutor(JointState.create([0.,0.,0.]),limits);now=1_000_000_000
 target=np.array([1.,.5,-.25])
 if start_mode!="hold":r.replace(target,now+200_000_000,now)
 if start_mode=="braking":
  for _ in range(30):r.preview(now+2_000_000);r.adopt(now+2_000_000);now+=2_000_000
  r.brake()
 a=r.preview(now+2_000_000);before=r.state
 assert r.mode==start_mode
 expiry=now+150_000_000
 r.replace(-target,expiry,now)
 b=r.preview(now+2_000_000)
 assert b is not a and r._candidate[0]=="pursuit"
 assert r.state is before and r.deadline_ns==expiry
 scalar=r._scalar.preview(now+2_000_000)
 for name,expected in (("position",r._anchor+r._basis*scalar.position[0]),("velocity",r._basis*scalar.velocity[0]),("acceleration",r._basis*scalar.acceleration[0])):
  np.testing.assert_array_equal(getattr(b,name),expected)
 assert r.preview(now+2_000_000) is b
 c=r.preview(expiry)
 assert c is not b and r.mode!="pursuit" and r.deadline_ns==expiry
