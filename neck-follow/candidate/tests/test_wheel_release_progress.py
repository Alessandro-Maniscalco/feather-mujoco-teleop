"""Original simultaneous-motion turn-release regression under unchanged limits."""
from pathlib import Path
import json
import mujoco,numpy as np
from teleop_v2.body_plant import BodyPlant
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.body_dynamics import BodyMeasuredGuard
from teleop_v2.model import PROJECT
from teleop_v2.motion import JointState

F=json.loads((Path(__file__).parent/"fixtures/minimal_turn_release_v1.json").read_text())

def rig():
    c=F["configuration"].copy()
    c["files"]=tuple((str(PROJECT/"profiles"/Path(n).name),h)for n,h in c["files"])
    for k in ("initial_qpos","park_position","root_errors"):c[k]=tuple(c[k])
    c["controls"]=BodyInputPolicy(**c["controls"])
    cfg=BodyConfiguration(**c);p=cfg.plant();_,_,limits,_=cfg.load()
    row=F["rows"][0];m,d=p.model.mj,p.data
    m.actuator_gainprm[:]=p._gains;m.actuator_biasprm[:]=p._bias;p.support_enabled=True
    d.qpos[:7]=row["root_q"];d.qpos[p.body_qids]=row["q"];d.qpos[p.wheel_qids]=row["wheel_q"]
    d.qvel[:6]=row["root_v"];d.qvel[p.body_dofs]=row["v"];d.qvel[p.wheel_dofs]=row["wheel_v"]
    d.time=row["simulation_s"];p.revision=row["revision"];mujoco.mj_forward(m,d)
    bias=m.actuator_biasprm[:,0]+m.actuator_biasprm[:,1]*d.actuator_length+m.actuator_biasprm[:,2]*d.actuator_velocity
    force=np.empty(m.nu);force[p.body_actuators]=row["effort"];force[p.wheel_actuators]=row["wheel_effort"]
    d.ctrl[:]=(force-bias)/m.actuator_gainprm[:,0];mujoco.mj_forward(m,d)
    expected=np.r_[row["root_a"],np.zeros(m.nv-6)];expected[p.body_dofs]=row["a"];expected[p.wheel_dofs]=row["wheel_a"]
    assert np.max(abs(d.qacc-expected))<1e-7
    body=JointState(*(np.array(row["reference_"+k])for k in ("q","v","a")))
    wheels=JointState.create(np.array(row["wheel_q"]))
    p._interval_reference=body;p._interval_wheels=wheels
    guard=BodyMeasuredGuard(p,limits,p._body_observation(p.observe()))
    return p,guard,body,wheels

def test_zero_wheel_reference_releases_original_nonzero_acceleration():
    p,guard,body,wheels=rig();measured=[]
    for row in F["rows"][1:]:
        end=JointState(*(np.array(row["reference_"+k])for k in ("q","v","a")))
        o=p.advance_interval(body,end,wheels,wheels);verdict=guard.check(o,end,wheels)
        assert verdict.accepted,(row["revision"],verdict.reasons)
        measured.append(o.wheels.velocity.copy());body=end
    assert p.reaction_applied>0
    assert np.max(abs(measured[-1]))<.002
    assert np.max(abs(np.array(measured)))<.02
