"""Full-link CAD-aware mirror oracle and original right-posture history."""
from pathlib import Path
import json,time
import numpy as np
import pinocchio as pin
import pytest
from teleop_v2.model import ArmIK,RobotModel,SimulationProfile,PROJECT
from teleop_v2.ik_targets import ArmTargetCollision
from teleop_v2.mapping import quaternion_matrix
from teleop_v2.wheel_geometry import POLICY
from teleop_v2.target_references import TargetExecutor
from teleop_v2.body_groups import GroupProfile
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.motion import JointState

H=np.diag([1.,-1.,1.])
SIGNS=np.array([-1.,-1.,-1.,-1.,-1.,-1.,1.])
LINKS=("arm_base_link_1","shoulder_pitch_link_1","shoulder_yaw_link_1",
       "upper_arm_link_1","elbow_link_1","forearm_link_1",
       "wrist_yaw_link_1","wrist_pitch_link_1")

@pytest.fixture(scope="module")
def model():
 return RobotModel(profile=SimulationProfile.load(PROJECT/"profiles/normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json"),wheel_geometry_policy=POLICY)

@pytest.fixture(scope="module")
def cases():
 return json.loads((Path(__file__).parent/"fixtures/right_arm_posture_v1.json").read_text())

def mirrored(model,q):
 result=q.copy()
 result[model.qpos_ids[:7]]=q[model.qpos_ids[7:]]*SIGNS
 result[model.qpos_ids[7:]]=q[model.qpos_ids[:7]]*SIGNS
 return result

def placements(model,q):
 d=model.pin.createData()
 pin.forwardKinematics(model.pin,d,model.configuration(q))
 pin.updateFramePlacements(model.pin,d)
 return [x.copy()for x in d.oMf]

def chain_errors(model,left,right):
 zero=left.copy();zero[model.qpos_ids]=0.
 z=placements(model,zero);a=placements(model,left);b=placements(model,right)
 errors=[]
 for suffix in (*LINKS,"tcp"):
  ln="v2_left_tcp"if suffix=="tcp"else"left_"+suffix
  rn="v2_right_tcp"if suffix=="tcp"else"right_"+suffix
  i,j=model.pin.getFrameId(ln),model.pin.getFrameId(rn)
  # CAD link frames have fixed local offsets. Comparing homologous material
  # points avoids inventing a global mirror plane from the zero-pose TCP.
  correction=z[j].rotation.T@(H@z[i].translation-z[j].translation)
  local_reflection=z[i].rotation.T@H@z[j].rotation
  p=b[j].translation+b[j].rotation@correction
  rotation=H@a[i].rotation@local_reflection
  errors.append((ln,float(np.linalg.norm(p-H@a[i].translation)),
                 float(np.linalg.norm(pin.log3(rotation.T@b[j].rotation)))))
 return errors

@pytest.mark.parametrize("case_index",range(9))
def test_full_chain_reflection_accounts_for_cad_frame_offsets(model,cases,case_index):
 row=cases["paired"][case_index];q=np.array(row["initial_qpos"])
 q[model.qpos_ids]=row["previous_positions"]
 errors=chain_errors(model,q,mirrored(model,q))
 # Remaining URDF asymmetries:91um Wr-origin difference and microradian axes.
 assert max(e[1]for e in errors)<.00025,errors
 assert max(e[2]for e in errors)<.00001,errors

@pytest.mark.parametrize("case_index",range(9))
def test_equivalent_joint_fk_goals_keep_full_ik_posture_mirrored(model,cases,case_index):
 row=cases["paired"][case_index];q=np.array(row["initial_qpos"])
 q[model.qpos_ids]=row["previous_positions"];qr=mirrored(model,q)
 target=q.copy();target[model.qpos_ids]=row["target_positions"]
 target_r=mirrored(model,target)
 left=model.wrist_poses(target)["left"];right=model.wrist_poses(target_r)["right"]
 before=(left.homogeneous.copy(),right.homogeneous.copy())
 solver=ArmIK(model,position_validator=ArmTargetCollision(model),posture_preference=True)
 l=solver.solve(q,{"left":left},("left",))
 r=solver.solve(qr,{"right":right},("right",))
 assert l.converged and r.converged,(l.reason,r.reason)
 np.testing.assert_array_equal(left.homogeneous,before[0])
 np.testing.assert_array_equal(right.homogeneous,before[1])
 np.testing.assert_array_equal(l.positions[7:],q[model.qpos_ids[7:]])
 np.testing.assert_array_equal(r.positions[:7],qr[model.qpos_ids[:7]])
 q[model.qpos_ids]=l.positions;qr[model.qpos_ids]=r.positions
 errors=chain_errors(model,q,qr)
 assert max(e[1]for e in errors)<.005,errors
 assert max(e[2]for e in errors)<np.deg2rad(1.),errors
 assert np.max(abs(r.positions[7:]-SIGNS*l.positions[:7]))<np.deg2rad(1.)

def test_actual_right_history_chooses_mirrored_elbow_branch_with_fixed_goals(model,cases):
 profile=GroupProfile(BodyMotionProfile.load(PROJECT/"profiles/body-motion-owner40-v070-prospective.json"),"right")
 rows=cases["actual"];q=np.array(rows[0]["qpos"])
 executor=TargetExecutor(JointState.create(q[model.qpos_ids[7:]]),profile,synchronize=True,enforce_brake_envelope=False)
 solver=ArmIK(model,position_validator=ArmTargetCollision(model),posture_preference=True)
 now=rows[0]["received_ns"];converged=0;max_speed=0.
 for i,row in enumerate(rows):
  previous=q[model.qpos_ids[7:]].copy();q=np.array(row["qpos"]);q[model.qpos_ids[7:]]=previous
  goal=pin.SE3(quaternion_matrix(row["goal"]["orientation"]),np.array(row["goal"]["position"]))
  unchanged=goal.homogeneous.copy()
  r=solver.solve(q,{"right":goal},("right",),deadline_ns=time.monotonic_ns()+40_000_000)
  np.testing.assert_array_equal(goal.homogeneous,unchanged)
  if r.converged:
   converged+=1
   assert r.errors["right"][0]<solver.position_tolerance
   assert r.errors["right"][1]<solver.rotation_tolerance
   executor.replace(r.positions[7:],row["received_ns"]+200_000_000,row["received_ns"])
  else:executor.brake()
  until=rows[i+1]["received_ns"]if i+1<len(rows)else row["received_ns"]+40_000_000
  while now+2_000_000<=until:
   now+=2_000_000;state=executor.preview(now);q[model.qpos_ids[7:]]=state.position;executor.adopt()
   max_speed=max(max_speed,float(np.max(abs(state.velocity))))
 assert converged>=220
 assert q[model.qpos_ids[9]]>.5  # Right shoulder swivel follows the mirrored SDK branch.
 assert max_speed<=.7+1e-9
 assert np.all(q[model.qpos_ids]>=model.profile.lower)
 assert np.all(q[model.qpos_ids]<=model.profile.upper)

