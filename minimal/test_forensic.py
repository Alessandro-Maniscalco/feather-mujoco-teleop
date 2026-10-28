"""Original execution authority must survive fresh midrow input independently."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from dataclasses import replace
import time
import pytest
from test_runtime import rig,target
from teleop_v2.body_inputs import BodyControls
from teleop_v2.body_groups import INDICES

@pytest.mark.parametrize('group',['head','torso','steering','wheels'])
@pytest.mark.parametrize('boundary',['original_deadline','proof_expiry','recorded_rev2200'])
def test_new_sample_cannot_extend_executing_reference(rig,group,boundary):
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right')
 assert f.action('head',presented_frame=f.shown(),head_orientation=(0.,0.,0.,1.)).accepted
 for controls in (BodyControls((0.,0.),(0.,0.),False,False),BodyControls((0.,-.8),(0.,-.8),False,False)):
  assert f.action('body',presented_frame=f.shown(),body_controls=controls).accepted
 now=time.monotonic_ns();fresh=rt.head.latest.source if group=='head'else rt.body_inputs.source
 age=(198_848_103 if group=='head'else 198_848_153)if boundary=='recorded_rev2200'else 190_000_000
 old=replace(fresh,earliest_ns=now-age,latest_ns=now-age+9_074_519,original_ns=fresh.original_ns-1,
  proof_expires_ns=now+(9_000_000 if boundary=='proof_expiry'else 1_000_000_000))
 end=min(old.earliest_ns+200_000_000,old.proof_expires_ns);horizon=now+2_000_000 if boundary=='recorded_rev2200'else end+848_103
 if group=='wheels':
  rt.wheels.replace([.1,.1,.1],old.earliest_ns+200_000_000,now);rt.wheel_source=old;rt.wheel_budget=10_000_000
 else:
  q=rt.body.state.position[INDICES[group]].copy();q[0]+=.0001
  rt._replace(group,q,old,now)
 rt.body.preview(now);rt.wheels.preview(now)
 assert rt.head.available(rt.head.latest,horizon)
 body=rt._fresh_body(now);assert body.base_active and body.torso_active
 old_deadline=rt.wheels.reference.deadline_ns if group=='wheels'else rt.body.deadline(group)
 # A still-valid executing reference survives an earlier fence, then its
 # original expiry is enforced even without another ingress or preview.
 rt._fence(now,end-1)
 assert (rt.wheels.reference.mode if group=='wheels'else rt.body.mode(group))=='pursuit'
 rt._fence(now,horizon)
 mode=rt.wheels.reference.mode if group=='wheels'else rt.body.mode(group)
 assert mode!='pursuit',(group,boundary,old_deadline,horizon)
 assert all(rt.body.mode(side)=='pursuit' for side in ('left','right'))
 assert (rt.wheels.reference.deadline_ns if group=='wheels'else rt.body.deadline(group))==old_deadline
 assert (rt.head.latest.source if group=='head'else rt.body_inputs.source)is fresh
 assert rt.plant.support_enabled and not rt.faults
