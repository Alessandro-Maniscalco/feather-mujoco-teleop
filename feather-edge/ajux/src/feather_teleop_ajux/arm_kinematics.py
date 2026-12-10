"""Robot-local full-pose arm IK with measured joints, no MuJoCo or SDK driver.

Requires the site-approved URDF fingerprint and explicit TCP offsets. Output is
a joint goal, never a collision-qualified trajectory or permission to actuate.
Gravity, trajectory generation and actuation belong to the SDK owner.
"""
from __future__ import annotations
import hashlib
import math
import time
from pathlib import Path
import numpy as np
import pinocchio as pin
from .site_contract import SiteProfile, number


def transform(pose):
    """Base-frame metres, XYZW unit quaternion. Preserve all three rotations."""
    p = np.asarray(pose['position_m'], dtype=float)
    q = np.asarray(pose['quaternion_xyzw'], dtype=float)
    if p.shape != (3,) or q.shape != (4,) or not np.isfinite(p).all() or not np.isfinite(q).all():
        raise ValueError('Invalid Cartesian pose')
    norm = float(np.linalg.norm(q))
    if abs(norm - 1.) > .001:
        raise ValueError('Quaternion must be unit XYZW')
    x, y, z, w = q / norm
    rotation = np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                         [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                         [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    return pin.SE3(rotation, p)


class ArmKinematics:
    def __init__(self, profile: SiteProfile, urdf, tcp_bindings):
        """tcp_bindings: side -> {link, position_m, quaternion_xyzw}.

        All scalar URDF joints, including torso/head, must have measured or
        explicitly parked state at solve time. No neutral-pose guesses are used.
        The caller has already transformed Quest goals into the robot base.
        """
        if hashlib.sha256(Path(urdf).read_bytes()).hexdigest() != profile.model_sha256:
            raise ValueError('URDF does not match the approved model fingerprint')
        if set(tcp_bindings) != {'left','right'}:
            raise ValueError('Both explicit TCP bindings required')
        self.profile = profile
        self.model = pin.buildModelFromUrdf(str(urdf))
        self.joints = {}
        for jid in range(1, self.model.njoints):
            joint = self.model.joints[jid]
            if joint.nv != 1 or joint.nq not in (1,2):
                raise ValueError('Unsupported URDF joint: ' + self.model.names[jid])
            self.joints[self.model.names[jid]] = joint
        self.arm_names = {side: tuple(j.name for j in profile.joints if j.side == side) for side in ('left','right')}
        for j in profile.joints:
            if j.name not in self.joints:
                raise ValueError('Missing model arm joint: ' + j.name)
            joint = self.joints[j.name]
            if joint.nq == 1 and (j.lower < self.model.lowerPositionLimit[joint.idx_q] or
                                   j.upper > self.model.upperPositionLimit[joint.idx_q]):
                raise ValueError('Site limits exceed URDF limits: ' + j.name)
        self.frames = {}
        for side, binding in tcp_bindings.items():
            fid = self.model.getFrameId(binding['link'])
            if fid >= self.model.nframes:
                raise ValueError('Unknown TCP link: ' + binding['link'])
            body = self.model.frames[fid]
            self.frames[side] = self.model.addFrame(pin.Frame('teleop_'+side+'_tcp',body.parentJoint,fid,
                                      body.placement * transform(binding),pin.FrameType.OP_FRAME))
        self.data = self.model.createData()
        self.maps = {j.name:j for j in profile.joints}

    def configuration(self, measured):
        if set(measured) != set(self.joints):
            raise ValueError('Complete model joint observations required, including torso/head')
        q = pin.neutral(self.model)
        for name, joint in self.joints.items():
            angle = number(measured[name])
            if name in self.maps:
                j = self.maps[name]
                if not j.lower <= angle <= j.upper:
                    raise ValueError('Measured arm outside site limits')
            elif joint.nq == 1 and not self.model.lowerPositionLimit[joint.idx_q] <= angle <= self.model.upperPositionLimit[joint.idx_q]:
                raise ValueError('Measured non-arm joint outside model limits')
            if joint.nq == 1:q[joint.idx_q] = angle
            else:q[joint.idx_q:joint.idx_q+2] = [math.cos(angle),math.sin(angle)]
        return q

    def poses(self, measured):
        q = self.configuration(measured)
        pin.forwardKinematics(self.model,self.data,q)
        pin.updateFramePlacements(self.model,self.data)
        return {s: self.data.oMf[fid].copy() for s,fid in self.frames.items()}

    def pose_values(self, measured):
        """Serialisable measured FK in base-frame metres and XYZW."""
        return {side:dict(position_m=pose.translation.tolist(),
                          quaternion_xyzw=pin.Quaternion(pose.rotation).coeffs().tolist())
                for side,pose in self.poses(measured).items()}

    def solve(self, measured, goals, active_sides=('left','right'), iterations=30):
        """Bounded damped IK. Unreachable goals return converged=false, no targets.

        No second motor smoother. This bounded solve does not certify elbow
        clearance or executed SDK path, which the owner must validate separately.
        """
        started = time.perf_counter_ns()
        if set(goals) != {'left','right'} or not active_sides or any(s not in self.frames for s in active_sides):
            raise ValueError('Invalid arm identity or goal set')
        if type(iterations) is not int or not 1 <= iterations <= 60:
            raise ValueError('Invalid IK iteration budget')
        targets = {s:transform(p) for s,p in goals.items()}
        q = self.configuration(measured)
        angles = {name:number(measured[name]) for names in self.arm_names.values() for name in names}
        errors = {}
        for step in range(iterations):
            pin.computeJointJacobians(self.model,self.data,q)
            pin.updateFramePlacements(self.model,self.data)
            updates = {}
            for side in active_sides:
                current = self.data.oMf[self.frames[side]]
                relative = current.actInv(targets[side])
                error = pin.log6(relative).vector.copy()
                errors[side] = dict(position_m=float(np.linalg.norm(targets[side].translation-current.translation)),
                                    rotation_rad=float(np.linalg.norm(error[3:])))
                # Hold an already-converged arm while the other arm solves.
                # Jlog6 need not be evaluated at a vanishing rotation residual.
                if errors[side]['position_m'] < .001 and errors[side]['rotation_rad'] < math.radians(.5):
                    continue
                vids = [self.joints[n].idx_v for n in self.arm_names[side]]
                J = -pin.Jlog6(relative.inverse()) @ pin.getFrameJacobian(self.model,self.data,self.frames[side],pin.LOCAL)[:,vids]
                error[3:] *= .3
                J[3:] *= .3
                sv = float(np.linalg.svd(J,compute_uv=False)[-1])
                damping = max(.006,.03*(1.-min(1.,sv/.025)))
                delta = -J.T @ np.linalg.solve(J@J.T+damping*damping*np.eye(6),error)
                for name, dq in zip(self.arm_names[side],delta):
                    j = self.maps[name]
                    updates[name] = float(np.clip(angles[name]+np.clip(dq,-.15,.15),j.lower,j.upper))
            if all(e['position_m'] < .001 and e['rotation_rad'] < math.radians(.5) for e in errors.values()):
                return dict(converged=True,positions=dict(angles),errors=errors,iterations=step,
                            solve_ns=time.perf_counter_ns()-started,scope='IK goal only, requires exact-path admission')
            for name, angle in updates.items():
                angles[name] = angle
                joint = self.joints[name]
                if joint.nq == 1:q[joint.idx_q] = angle
                else:q[joint.idx_q:joint.idx_q+2] = [math.cos(angle),math.sin(angle)]
        return dict(converged=False,positions=None,errors=errors,iterations=iterations,
                    solve_ns=time.perf_counter_ns()-started,scope='Unresolved IK, no actuator command')
