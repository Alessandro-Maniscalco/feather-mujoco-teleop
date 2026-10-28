"""Original freshness remains binding through reference braking and holding."""
import sys
from pathlib import Path
import pytest
from test_domain import Rig,MS,MotionMode

@pytest.mark.parametrize('mode',(MotionMode.ACTIVE,MotionMode.BRAKING,MotionMode.HOLDING))
@pytest.mark.parametrize('latest_fresh',(True,False))
def test_feedback_original_expiry_revokes_even_during_brake_or_hold(mode,latest_fresh):
 r=Rig();r.active();c=r.s.channels['left'];c.mode=mode;generation=c.generation;peer=r.s.channels['right'].generation;start=r.now
 for seq in(1,2):
  r.refresh(start+seq*100*MS,channels=('right',))
  if latest_fresh:assert r.s.submit_intent(r.intent(sequence=seq),r.now)
 r.refresh(start+250*MS,channels=('right',));r.s.tick(r.now)
 assert c.grabbed and c.generation==generation
 r.s.tick(r.now+1)
 assert not c.grabbed and c.release_required and c.generation==generation+1 and c.reason=='feedback_stale'
 assert r.s.channels['right'].generation==peer
 r.refresh(r.now+MS);assert not r.s.submit_intent(r.intent(sequence=3),r.now)
 assert r.s.begin_grab('left','held','operator',r.s.stamp('left'),r.POSE if hasattr(r,'POSE')else __import__('test_domain').POSE,r.seq['left'],r.now,geometry_qualified=True)is None

@pytest.mark.parametrize('mode',(MotionMode.BRAKING,MotionMode.HOLDING))
def test_video_expiry_revokes_during_brake_or_hold(mode):
 r=Rig();r.active();c=r.s.channels['left'];c.mode=mode;generation=c.generation;start=r.now
 for seq in range(1,5):
  r.refresh(start+seq*100*MS,frame=False);assert r.s.submit_intent(r.intent(sequence=seq),r.now);r.s.tick(r.now)
 r.refresh(start+499*MS,frame=False);r.s.tick(r.now);assert c.grabbed
 r.refresh(start+500*MS,frame=False);r.s.tick(r.now);assert not c.grabbed and c.generation==generation+1 and c.reason=='video_stale'

def test_expired_ordinary_input_alone_does_not_revoke_intact_braking_grab():
 r=Rig();r.active();c=r.s.channels['left'];generation=c.generation;r.refresh(r.now+201*MS);r.s.tick(r.now)
 assert c.mode==MotionMode.BRAKING and c.grabbed
 for _ in range(3):r.refresh();r.s.tick(r.now)
 assert c.grabbed and c.generation==generation

def test_grab_without_first_intent_is_revoked_on_feedback_loss():
 r=Rig();r.acquire();c=r.s.channels['left'];generation=c.generation;r.refresh(r.now+251*MS,channels=('right',));r.s.tick(r.now)
 assert not c.grabbed and c.generation==generation+1 and c.reason=='feedback_stale'
