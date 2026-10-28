"""An admitted original witness advances view evidence, never another lease."""
from dataclasses import replace
import pytest
from teleop_v2.domain import FrameReference,PresentedFrame,MotionMode,MS
from test_domain import Rig

@pytest.mark.parametrize('policy,adopted',[('explicit_action_v1',False),('admitted_intent_witness_v1',True)])
def test_fresh_intent_can_replace_an_expiring_separate_presentation(policy,adopted):
 r=Rig(presentation_policy=policy);r.acquire();old=replace(r.frame,valid_until_ns=r.now+10*MS);r.s.presentation=old
 r.refresh(r.now+20*MS,frame=False)
 ref=FrameReference('camera-1',99,'stereo');r.records[ref]=r.time();frame=PresentedFrame(ref,r.now,r.now+300*MS)
 intent=r.intent(frame=frame);assert r.s.submit_intent(intent,r.now)
 assert (r.s.presentation is frame)==adopted
 assert r.s.channels['left'].latest is intent
 r.s.tick(r.now)
 assert r.s.channels['left'].grabbed==adopted

@pytest.mark.parametrize('fault',['unknown','future','stale_capture','stale_input','stop','generation'])
def test_rejected_pose_cannot_renew_global_view_or_restore_grab(fault):
 r=Rig(presentation_policy='admitted_intent_witness_v1');r.acquire();old=r.s.presentation
 frame=r.frame;intent=r.intent()
 if fault=='unknown':frame=replace(frame,reference=FrameReference('unknown',9,'stereo'))
 if fault=='future':frame=replace(frame,presented_ns=r.now+1)
 if fault=='stale_capture':
  r.refresh(r.now+500*MS,frame=False);frame=replace(frame,presented_ns=r.now,valid_until_ns=r.now+1000*MS);intent=r.intent()
 if fault=='stale_input':intent=replace(intent,source=r.time(r.now-200*MS,epoch='xr'))
 if fault=='stop':r.s.stop('s','operator',r.s.session_epoch,r.now)
 if fault=='generation':intent=replace(intent,stamp=replace(intent.stamp,grab_generation=intent.stamp.grab_generation+1))
 intent=replace(intent,presented_frame=frame)
 assert not r.s.submit_intent(intent,r.now)
 assert r.s.presentation is old
 if fault=='stop':assert r.s.stop_latched and not r.s.channels['left'].grabbed

def test_repeated_witness_cannot_redate_original_capture():
 r=Rig(presentation_policy='admitted_intent_witness_v1');r.acquire();start=r.now;ref=r.ref
 for i,ms in enumerate((100,200,300,400)):
  r.refresh(start+ms*MS,frame=False)
  f=PresentedFrame(ref,r.now,r.now+1000*MS)
  assert r.s.submit_intent(r.intent(sequence=i,frame=f),r.now)
 r.refresh(start+500*MS,frame=False);last=r.s.presentation
 assert not r.s.submit_intent(r.intent(sequence=9,frame=PresentedFrame(ref,r.now,r.now+1000*MS)),r.now)
 assert r.s.presentation is last and r.s._video_reason(last,r.now)=='video_stale'
 r.s.tick(r.now);assert not r.s.channels['left'].grabbed


@pytest.mark.parametrize('policy,retained',[('intent_frame_v1',False),('current_display_after_admission_v1',True)])
def test_fresh_actual_view_does_not_expire_an_already_admitted_sample_under_selected_policy(policy,retained):
 r=Rig(presentation_policy='admitted_intent_witness_v1',execution_video_policy=policy);r.acquire()
 old=replace(r.frame,valid_until_ns=r.now+50*MS)
 intent=r.intent(frame=old);assert r.s.submit_intent(intent,r.now)
 r.s.channels['left'].mode=MotionMode.ACTIVE
 r.refresh(r.now+60*MS)
 assert r.s._video_reason(old,r.now)=='presentation_missing_or_expired'
 assert r.s._video_reason(r.s.presentation,r.now)is None
 r.s.tick(r.now)
 assert r.s.channels['left'].grabbed==retained
 assert r.s.channels['left'].latest is (intent if retained else None)
 assert intent.presented_frame is old


@pytest.mark.parametrize('fault',['expired_witness','unknown_witness','source_expired','display_expired'])
def test_current_display_policy_never_admits_bad_originals_or_renews_input(fault):
 r=Rig(presentation_policy='admitted_intent_witness_v1',execution_video_policy='current_display_after_admission_v1');r.acquire()
 intent=r.intent()
 if fault=='expired_witness':intent=replace(intent,presented_frame=replace(r.frame,valid_until_ns=r.now))
 if fault=='unknown_witness':intent=replace(intent,presented_frame=replace(r.frame,reference=FrameReference('unknown',99,'stereo')))
 if fault in('expired_witness','unknown_witness'):
  assert not r.s.submit_intent(intent,r.now);return
 assert r.s.submit_intent(intent,r.now);r.s.channels['left'].mode=MotionMode.ACTIVE
 if fault=='source_expired':r.refresh(r.now+200*MS)
 else:r.s.presentation=replace(r.frame,valid_until_ns=r.now)
 r.s.tick(r.now)
 assert r.s.channels['left'].mode==MotionMode.BRAKING
 assert r.s.channels['left'].reason==('source_expired'if fault=='source_expired'else'presentation_missing_or_expired')
