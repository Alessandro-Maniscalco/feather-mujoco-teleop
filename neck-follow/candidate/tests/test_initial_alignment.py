"""Selected first alignment identity; all plant observations are virtual."""
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace as NS
import importlib.util,json,sys,ast
import pytest
from teleop_v2.domain import Supervisor,SourceTime,Observation
from teleop_v2.actions import WireAction,ENABLE_HEALTH_STREAMS
from teleop_v2.model import SimulationProfile
from test_enable_health_handoff import Replay,CLOUD,ROOT
POLICY='enable_reserved_revision_exact500ms_v1'

def align_rig(selected=True):
 r=Replay(True,initial_alignment_policy=POLICY if selected else None)
 r.after_enable();at=r.now+1000;source=2031300000
 with r.d.ingress_batch(lambda:at+10000):
  for i,stream in enumerate(ENABLE_HEALTH_STREAMS):
   _,a=r.next(stream);side=stream.split(':')[1];stamp=r.s.stamp(side)if side in r.s.channels else replace(r.s.stamp('left'),grab_generation=0)
   assert r.send(replace(a,stamp=stamp,sequence=26,source_time_ns=source,action_id='current-'+stream),at+i,batch=False).accepted
  for i,side in enumerate(('left','right')):
   lease=r.d._leases['grip:'+side];a=WireAction('release','released-'+side,r.w.robot_id,r.w.participant_id,side,r.s.stamp(side),26,source,r.w.clock_epoch,False,lease.edge_generation,lease.edge_source_ns);assert r.send(a,at+10+i,batch=False).accepted
 r.now=at+10000
 a=WireAction('calibrate','align',r.w.robot_id,r.w.participant_id,'global',replace(r.s.stamp('left'),grab_generation=0),1,source,r.w.clock_epoch)
 return r,a

@pytest.mark.parametrize('selected',[False,True])
def test_composed_startup_initial_alignment_then_delayed_health(selected):
 r,a=align_rig(selected);revision=r.s.calibration_revision;ack=r.send(a,r.now+1000);assert ack.accepted and r.s.calibration_revision==revision+(not selected)
 assert r.s.calibrated and not r.d._enable_health_handoff
 # Client waits through a receipt delay: genuine samples retain old identity.
 with r.d.ingress_batch(lambda:2442333615347590):
  for i,stream in enumerate(ENABLE_HEALTH_STREAMS):
   _,old=r.next(stream);side=stream.split(':')[1];stamp=replace(a.stamp,grab_generation=2 if side!='global'else 0)
   old=replace(old,stamp=stamp,sequence=27,source_time_ns=2065300000,action_id='after-alignment-'+stream)
   reply=r.send(old,2442333615346590+i,batch=False);assert reply.accepted is selected
 assert all(not c.grabbed and c.anchor is None and c.latest is None for c in r.s.channels.values())
 if selected:assert all(c.tracked for c in r.s.channels.values())

@pytest.mark.parametrize('loss',['focused','healthy','clock_valid','tracking','grip','mapping','reset','operation','stop','session'])
def test_reservation_never_survives_loss_or_mapping_authority_changes(loss):
 r,a=align_rig();now=r.now+1000;revision=r.s.calibration_revision
 if loss in('focused','healthy','clock_valid'):r.s.set_health(now,**{loss:False});r.s.set_health(now,**{loss:True})
 elif loss=='tracking':r.s.set_tracking('left',False,now);r.s.set_tracking('left',True,now)
 elif loss=='grip':assert r.s.grip('left',True,r.w.participant_id,r.w.stamp.session_epoch,now);assert r.s.grip('left',False,r.w.participant_id,r.w.stamp.session_epoch,now)
 elif loss=='mapping':assert r.s.configure_mapping(3.,r.w.participant_id,r.w.stamp.session_epoch,now)
 elif loss=='reset':r.s._reset_serial+=1
 elif loss=='stop':assert r.s.stop('stop',r.w.participant_id,r.w.stamp.session_epoch,now)
 elif loss=='session':
  assert r.s.disconnect(r.w.stamp.session_epoch,now);assert r.s.connect(r.w.participant_id,'new-session',now,authenticated=True)
  for side in r.s.channels:r.s.set_tracking(side,True,now)
 else:assert r.s.disable_operation(r.w.participant_id,r.w.stamp.session_epoch,now)
 before=r.s.calibration_revision;assert r.s.calibrate(r.w.participant_id,r.s.session_epoch,now)
 assert r.s.calibration_revision==before+1 and r.s._initial_alignment_reservation is None


def test_real_enable_reserves_once_later_calibration_and_mapping_still_advance():
 from test_enable_actions import OperationRig
 r=OperationRig();r.s.initial_alignment_policy=POLICY;r.enable();reserved=r.s.calibration_revision
 assert r.s._initial_alignment_reservation==r.s._initial_alignment_context()
 assert r.s.calibrate('operator',r.s.session_epoch,r.now);assert r.s.calibration_revision==reserved
 assert r.s.calibrate('operator',r.s.session_epoch,r.now);assert r.s.calibration_revision==reserved+1
 assert r.s.configure_mapping(3.,'operator',r.s.session_epoch,r.now);assert r.s.calibration_revision==reserved+2


def test_constructor_profile_bootstrap_and_active_constructor_policy(monkeypatch):
 sys.path.insert(0,str(ROOT/'tools'))
 from browser_actions import BrowserActions
 from teleop_v2.actions import ActionDispatcher
 p=SimulationProfile.load(CLOUD);assert p.raw['initial_alignment_policy']==POLICY
 s=Supervisor(robot_id='sim',config_hash='cfg',model_hash='model',source_clock_epoch='browser',plant_clock_epoch='plant',resolve_capture=lambda _:None,require_enable=True,initial_alignment_policy=POLICY)
 assert s.connect('operator','session',1000000000,authenticated=True)
 runtime=NS(profile=p,supervisor=s,body_control_api='teleop-body-v1',configuration=NS(arm_control_policy='ik_position_v1',controls=NS(binding='direct-stick-robot-relative-v1')),dispatcher=lambda selection:ActionDispatcher(s,select=selection))
 b=BrowserActions(runtime,NS(render=NS(profile=NS(identity='camera'))));assert b.bootstrap['initial_alignment_policy']==POLICY
 minimal=next(parent/'minimal/runtime.py'for parent in ROOT.parents if(parent/'minimal/runtime.py').exists());tree=ast.parse(minimal.read_text());cls=next(n for n in tree.body if isinstance(n,ast.ClassDef)and n.name=='MinimalRuntime');ctor=next(n for n in cls.body if isinstance(n,ast.FunctionDef)and n.name=='__init__');call=next(n for n in ast.walk(ctor)if isinstance(n,ast.Call)and isinstance(n.func,ast.Name)and n.func.id=='Supervisor');kw=next(k.value for k in call.keywords if k.arg=='initial_alignment_policy')
 # Evaluate the exact active constructor keyword, never the plant constructor.
 assert eval(compile(ast.Expression(kw),str(minimal),'eval'),{'self':NS(profile=p)})==POLICY
 with pytest.raises(ValueError):Supervisor(robot_id='sim',config_hash='c',model_hash='m',source_clock_epoch='b',plant_clock_epoch='p',resolve_capture=lambda _:None,initial_alignment_policy=POLICY)

@pytest.mark.parametrize('value',[None,True,'unknown'])
def test_profile_policy_is_exact(tmp_path,value):
 raw=json.loads(CLOUD.read_text());raw['initial_alignment_policy']=value;p=tmp_path/'bad.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(p)


def test_selected_startup_requires_a_separate_fresh_acquisition_after_alignment():
 from teleop_v2.domain import FrameReference,PresentedFrame
 from teleop_v2.mapping import Pose
 r,a=align_rig();revision=r.s.calibration_revision;assert r.send(a,r.now+1000).accepted;assert r.s.calibration_revision==revision
 now=r.now+1000
 for side in r.s.channels:
  st=SourceTime('virtual-plant',now,now,now+1000000000)
  assert r.s.observe(Observation(side,2,(st,)*3,(0.,0.),(0.,0.),(0.,0.)),now)
  assert r.s.mark_rest(side,2,now,braking_reference_complete=True)
 assert not r.s.channels['left'].grabbed and r.s.channels['left'].latest is None
 ref=FrameReference('virtual-camera',2,'virtual-profile');r.s.resolve_capture.__self__[ref]=st
 assert r.s.present(PresentedFrame(ref,now,now+1000000000),r.w.participant_id,r.w.stamp.session_epoch,now)
 assert r.d._fresh_state('tracking:left',True,now)and r.d._fresh_state('focus:global',True,now)
 assert r.s.grip('left',True,r.w.participant_id,r.w.stamp.session_epoch,now)
 ack=r.s.begin_grab('left','new-physical-grip',r.w.participant_id,r.s.stamp('left'),Pose((0.,0.,0.),(0.,0.,0.,1.)),2,now,geometry_qualified=True)
 assert ack is not None and r.s.channels['left'].grabbed
 assert r.s.channels['left'].latest is None  # Even this explicit acquisition creates no pose intent.
