"""Finite twenty-axis mathematical proposal, no input or execution authority."""
from dataclasses import dataclass,replace
import math,time
import numpy as np
from .body_geometry import BodyGeometry
from .body_limits import BodyMotionProfile
from .model import finite_vector
from .motion import JointState,MotionGenerator,BrakeTrajectory,PolynomialTrajectory,PolynomialPhase
from .planner import PathCertificate


@dataclass(frozen=True)
class BodyPlan:
    ordinary: PolynomialTrajectory
    scheduled: PolynomialTrajectory
    certificate: PathCertificate
    profile_identity: str
    neck_velocity_scale: float = 1.


class BodyPlanner:
    """Worker-private geometry/generator; the owner must separately admit leases.

    A proposed path never replaces the active reference here. Every ordinary
    point and every independently interrupted joint is geometrically enclosed;
    the scheduled forecast also explicitly reaches rest. Wheel/root dynamic
    bounds, original deadlines/identity and actual measured admission remain
    mandatory responsibilities of a future configured owner.
    """
    def __init__(self,geometry,profile):
        if type(geometry) is not BodyGeometry or type(profile) is not BodyMotionProfile:
            raise ValueError('typed_whole_body_geometry_and_motion_profile_required')
        self.geometry,self.profile=geometry,profile
        self.validator=geometry.validator(profile);self.generator=MotionGenerator(profile)
        reduced=replace(profile,axes=tuple(replace(axis,reference_velocity=axis.reference_velocity*.75)
            if i in (14,15) else axis for i,axis in enumerate(profile.axes)))
        self.generators=((1.,self.generator),(.75,MotionGenerator(reduced)))

    def propose(self,state,target,origin_qpos,ordinary_s,*,deadline_ns):
        if (type(state) is not JointState or type(ordinary_s) not in (int,float) or
                not math.isfinite(ordinary_s) or not 0<ordinary_s<=self.profile.max_candidate_s or
                type(deadline_ns) is not int or deadline_ns<0):
            raise ValueError('finite_typed_body_segment_and_worker_deadline_required')
        state=JointState.create(*(finite_vector(getattr(state,k),20,k) for k in ('position','velocity','acceleration')))
        origin=self.geometry._origin(origin_qpos)
        if np.any(abs(origin[self.geometry.qids]-state.position)>self.profile.tracking_error):
            return None
        if time.monotonic_ns()>=deadline_ns:return None
        paths=[]
        for scale,generator in self.generators:
            path=generator.propose(state,target)
            if path is not None:paths.append((scale,path.export()))
        if not paths:return None
        horizon=ordinary_s;minimum=min(horizon,self.profile.executor_period_s)
        # A long forecast near an operating boundary may have no complete
        # brake enclosure. Try a shorter finite segment, never less than one
        # owner period unless the requested/path horizon was already shorter.
        # Each attempt retains the SAME bounds, full independent-brake proof
        # and original worker deadline. A reduced neck-velocity alternative
        # starts from the SAME q/v/a and can begin decelerating sooner near
        # the down boundary. It never changes a configured limit or target.
        # At most four horizons and two generators are considered.
        while True:
            for scale,polynomial in paths:
                if time.monotonic_ns()>=deadline_ns:return None
                ordinary=polynomial.slice(0.,min(horizon,polynomial.duration))
                try:
                    if ordinary.duration<horizon:
                        end=ordinary.sample(ordinary.duration)
                        # A position-target trajectory has reached rest. Keep
                        # the terminal pose for the remainder of this finite
                        # interval, including exact zero-duration results.
                        # Only reference roundoff <=1e-12 is normalized. The
                        # entire hold and its brakes still receive full proof.
                        if max(np.max(abs(end.velocity)),np.max(abs(end.acceleration)))>1e-12:
                            return None
                        rest=horizon-ordinary.duration
                        hold=PolynomialTrajectory(rest,tuple((PolynomialPhase(rest,float(q),0.,0.,0.),)
                            for q in end.position))
                        ordinary=ordinary.then(hold)
                    brake=BrakeTrajectory(ordinary.sample(ordinary.duration),self.profile).export()
                    scheduled=ordinary.then(brake)
                    certificate=self.validator.validate_scheduled(scheduled,origin,deadline_ns=deadline_ns)
                except (ValueError,TimeoutError):
                    return None
                if time.monotonic_ns()>=deadline_ns:return None
                if certificate.accepted:
                    return BodyPlan(ordinary,scheduled,certificate,self.profile.identity,scale)
                if certificate.reason not in ('joint_or_brake_envelope','collision_enclosure'):return None
            if horizon<=minimum:return None
            horizon=max(minimum,horizon/2)
