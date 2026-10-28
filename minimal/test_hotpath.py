"""Bounded active diagnostic waits for actual measured motion, never authority."""
from pathlib import Path
from types import SimpleNamespace
import sys,pstats
sys.path.insert(0,str(Path(__file__).resolve().parent))
from preview import ActiveOwnerProfile

def test_profile_ignores_quiet_acquisition_and_profiles_at_most_ten_cycles(tmp_path):
 p=ActiveOwnerProfile(tmp_path/"owner.pstats")
 observation=SimpleNamespace(revision=123,sample_ns=456,simulation_time_s=.246,arm_position=[0.]*20,arm_velocity=[0.]*20,arm_acceleration=[0.]*20)
 channels={n:SimpleNamespace(grabbed=True) for n in ("left","right")}
 runtime=SimpleNamespace(plant=SimpleNamespace(support_enabled=False),supervisor=SimpleNamespace(channels=channels),arm_intents=dict(left=None,right=None),last_observation=observation)
 p.begin_cycle(runtime);assert not p.running
 runtime.plant.support_enabled=True;p.begin_cycle(runtime);assert not p.running
 observation.arm_velocity[0]=.03;p.begin_cycle(runtime);assert not p.running
 observation.arm_velocity[7]=-.03;channels["right"].grabbed=False;p.begin_cycle(runtime);assert not p.running
 channels["right"].grabbed=True
 for _ in range(15):
  p.begin_cycle(runtime)
  if p.cycles<10:assert p.running
  p.end_cycle();assert not p.running
 receipt=p.close();assert receipt["complete"] and receipt["profiled_cycles"]==10
 assert receipt["trigger"]["physics_revision"]==123 and receipt["trigger"]["sample_ns"]==456
 assert receipt["trigger"]["measured_velocity"][0]==.03 and receipt["trigger"]["measured_velocity"][7]==-.03
 assert receipt["trigger"]["sources"]==dict(left=None,right=None)
 assert pstats.Stats(str(p.path)).total_calls>0

def test_profile_without_measured_motion_is_explicitly_incomplete(tmp_path):
 p=ActiveOwnerProfile(tmp_path/"empty.pstats");receipt=p.close()
 assert not receipt["complete"] and receipt["trigger"]is None and receipt["profiled_cycles"]==0


from test_runtime import rig,target,CANDIDATE
import pytest,time,hashlib
from dataclasses import replace,FrozenInstanceError

def test_configuration_identity_caches_only_deeply_immutable_configuration(monkeypatch):
 from runtime import configuration
 from teleop_v2.body_configuration import BodyConfiguration
 cfg=configuration(CANDIDATE);old=BodyConfiguration.identity.fget;calls=[]
 expected=hashlib.sha256((cfg.motion_policy+":"+old(cfg.base)).encode()).hexdigest()
 monkeypatch.setattr(BodyConfiguration,"identity",property(lambda self:(calls.append(self),old(self))[1]))
 assert all(cfg.identity==expected for _ in range(100)) and len(calls)==1
 with pytest.raises(FrozenInstanceError):cfg.base=cfg.base
 with pytest.raises(FrozenInstanceError):cfg.base.park_activation_cycles=2
 with pytest.raises(FrozenInstanceError):cfg.base.controls.binding="other"
 assert type(cfg.base.files)is tuple and all(type(x)is tuple and all(type(y)is str for y in x) for x in cfg.base.files)
 newer=replace(cfg,base=replace(cfg.base,park_activation_cycles=2))
 assert newer.identity!=cfg.identity and len(calls)==2

@pytest.mark.parametrize("loss",["stop","release"])
def test_loss_received_between_entry_polls_is_admitted_before_next_interval(rig,monkeypatch,loss):
 rt,f=rig;f.acquire();target(rt,f,"left");target(rt,f,"right");rt.step();f.health();rt.step();f.health()
 start=rt.last_observation.revision;queued=[];admitted=[];polls=[];samples=[]
 original=rt._bind_interval
 def bind(*args):
  original(*args)
  if rt.last_observation.revision==start+1 and not queued:queued.append(time.monotonic_ns())
 def ingress(_):
  polls.append(rt.last_observation.revision)
  if queued and not admitted:
   assert (f.state("b",True)if loss=="stop"else f.state("release",False,"left")).accepted
   admitted.append(time.monotonic_ns())
 monkeypatch.setattr(rt,"_bind_interval",bind)
 metrics=rt.step(health_ingress=ingress,sink=lambda o,g,r,w:samples.append(rt.last_applied_interval))
 assert admitted[0]-queued[0]<65_000_000
 assert len(polls)==metrics["ingress_calls"]==22 and max(b-a for a,b in zip(polls,polls[1:]))<=1
 left=lambda row:next(axis[1] for axis in row["axes"]if axis[0]=="left")
 assert left(samples[2])!="pursuit" and not rt.faults and rt.plant.support_enabled
 if loss=="stop":assert samples[2]["stop_latched"]
 else:assert next(axis[1] for axis in samples[2]["axes"]if axis[0]=="right")=="pursuit"

def test_slow_local_work_cannot_authorize_expired_input_when_extra_poll_is_absent(rig,monkeypatch):
 rt,f=rig;f.acquire();target(rt,f,"left");rt.step();f.health()
 start=rt.last_observation.revision;original=rt._arms;delayed=[];samples=[]
 def arms(now):
  if rt.last_observation.revision==start+1 and not delayed:delayed.append(True);time.sleep(.205)
  return original(now)
 monkeypatch.setattr(rt,"_arms",arms)
 rt.step(health_ingress=lambda _:None,sink=lambda o,g,r,w:samples.append(rt.last_applied_interval))
 assert next(axis[1] for axis in samples[1]["axes"]if axis[0]=="left")!="pursuit"
 assert rt.plant.support_enabled and not rt.faults
