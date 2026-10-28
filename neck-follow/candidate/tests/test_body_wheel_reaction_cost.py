"""Exact parent parity with real Python/native guards and native-work counts."""
from pathlib import Path
import hashlib,sys,types
import mujoco,numpy as np,pytest
import test_body_wheel_reaction as t
from teleop_v2.body_dynamics import BodyMeasuredGuard
RAW=(Path(__file__).parent/"fixtures/wheel_reaction_parent_v2.py").read_bytes()
OLD=types.ModuleType("teleop_v2._wheel_reaction_parent_v2");OLD.__package__="teleop_v2";sys.modules[OLD.__name__]=OLD;exec(compile(RAW,"preserved_parent_body_plant.py","exec"),OLD.__dict__)

def parent_plant(shaped=True,row=None):
 p=t.plant(shaped,t.ROWS[0]if row is None else row);p._bound_wheel_reaction=types.MethodType(OLD.BodyPlant._bound_wheel_reaction,p);return p

def old_advance(p,a,b):return OLD.BodyPlant.advance_interval(p,t.JointState(*a["body_reference"]),t.JointState(*b["body_reference"]),t.JointState(*a["wheel_reference"]),t.JointState(*b["wheel_reference"]))

def test_full1021_same_allocator_parent_native_python_guard_and_observation_parity():
 p=t.plant(True,t.ROWS[0]);old=parent_plant()
 # Compare forward-stage reuse under the same current allocation semantics.
 # The historical exact-prior allocator is the release defect regression.
 old._bound_wheel_reaction=types.MethodType(type(p)._bound_wheel_reaction,old)
 guards={backend:BodyMeasuredGuard(p,t.DYN,p._body_observation(p.observe()),backend=backend)for backend in("python_v1","native_numeric_v1")};prior=None
 for a,b in zip(t.ROWS,t.ROWS[1:]):
  expected=old_advance(old,a,b);actual=t.advance(p,a,b)
  for name in("qpos","qvel","qacc","qacc_warmstart","actuator_force","qfrc_constraint","efc_force","ctrl"):
   assert np.array_equal(getattr(p.data,name),getattr(old.data,name)),(int(b["times"][2]),name)
  assert actual.original.model_identity==expected.original.model_identity and actual.original.revision==expected.original.revision
  assert actual.original.simulation_time_s==expected.original.simulation_time_s
  assert actual.original.sample_ns>0 and(prior is None or actual.original.sample_ns>prior);prior=actual.original.sample_ns
  for name in("qpos","qvel","qacc","actuator_force","arm_position","arm_velocity","arm_acceleration","base_position","base_rotation","arm_effort"):
   assert np.array_equal(getattr(actual.original,name),getattr(expected.original,name)),name
  for side in("left","right"):
   assert all(np.array_equal(x,y)for x,y in zip(actual.original.wrists[side],expected.original.wrists[side]))
  results={name:guard.check(actual,t.JointState(*b["body_reference"]),t.JointState(*b["wheel_reference"]))for name,guard in guards.items()}
  assert all(r.accepted for r in results.values()),(int(b["times"][2]),{k:r.reasons for k,r in results.items()})
  assert results["python_v1"].values.keys()==results["native_numeric_v1"].values.keys()
  for name,value in results["python_v1"].values.items():assert np.allclose(value,results["native_numeric_v1"].values[name],rtol=1e-10,atol=1e-10),name
 assert p.reaction_applied==old.reaction_applied>0

def test_ordinary_interval_removes_scratch_copy_and_forward_only(monkeypatch):
 p=t.plant(True,t.ROWS[0]);calls=[];forward=mujoco.mj_forward;copy=mujoco.mj_copyData;skip=mujoco.mj_forwardSkip;acquired=[]
 def f(m,d):
  calls.append(("forward","actual"if d is p.data else"scratch"));result=forward(m,d)
  acquired[:]=[d.qpos.copy(),d.qvel.copy()];return result
 def s(m,d,stage,sensors):
  assert stage==mujoco.mjtStage.mjSTAGE_VEL and sensors==0
  assert np.array_equal(d.qpos,acquired[0])and np.array_equal(d.qvel,acquired[1])
  calls.append(("acceleration_refresh","actual"if d is p.data else"scratch"));return skip(m,d,stage,sensors)
 def c(d,m,s):calls.append(("copy","actual"if d is p.data else"scratch"));return copy(d,m,s)
 monkeypatch.setattr(mujoco,"mj_forward",f);monkeypatch.setattr(mujoco,"mj_copyData",c);monkeypatch.setattr(mujoco,"mj_forwardSkip",s)
 t.advance(p,t.ROWS[0],t.ROWS[1]);assert calls==[("forward","actual"),("acceleration_refresh","actual")];assert p.reaction_attempts==0

def test_unselected_default_never_uses_forward_capture_or_response_path(monkeypatch):
 p=t.plant(False,t.ROWS[0]);old=parent_plant(False)
 def forbidden(*_args,**_kwargs):raise AssertionError("unselected_optimization")
 monkeypatch.setattr(p,"_capture_forwarded_end",forbidden);monkeypatch.setattr(p,"_bound_wheel_reaction",forbidden)
 for a,b in zip(t.ROWS[:51],t.ROWS[1:51]):
  x=t.advance(p,a,b);y=old_advance(old,a,b);assert np.array_equal(x.original.qacc,y.original.qacc)and np.array_equal(p.data.ctrl,old.data.ctrl)

def test_retained_forwarded_observation_remains_an_immutable_snapshot():
 p=t.plant(True,t.ROWS[0]);o=t.advance(p,t.ROWS[0],t.ROWS[1]);saved=(o.original.qpos.copy(),o.original.qacc.copy(),o.original.actuator_force.copy(),o.original.wrists["left"][0].copy())
 for a,b in zip(t.ROWS[1:31],t.ROWS[2:32]):t.advance(p,a,b)
 assert all(np.array_equal(x,y)for x,y in zip(saved,(o.original.qpos,o.original.qacc,o.original.actuator_force,o.original.wrists["left"][0])))
