"""Independent group curves covered by one complete twenty-axis proof.

A body job can update head, lift and steering together without synchronizing
their arrival times or source leases. The same mechanism supports a finite local
park. No input, operation or actuator authority is granted here.
"""
from dataclasses import dataclass
import math,time
import numpy as np
from .body_groups import (GROUPS,GroupPlan,BodyGroupPlanner,context_key,finite_interval)
from .body_groups import _predict_executor,_context_executor,reference_context,_forecast_origin
from .runtime import future_path
from .body_limits import BodyMotionProfile
from .body_geometry import BodyGeometry
from .model import finite_vector
from .motion import BrakeTrajectory,PolynomialTrajectory
from .rate_policy import rate_components


@dataclass(frozen=True)
class GroupTarget:
    mode: str
    values: tuple
    ordinary_s: float

    def __post_init__(self):
        if (self.mode not in ('position','velocity') or type(self.values) is not tuple or
                not self.values or any(type(x)not in(int,float)or not math.isfinite(x)for x in self.values)or
                type(self.ordinary_s)not in(int,float)or not math.isfinite(self.ordinary_s)or
                not 0<self.ordinary_s<=.2):
            raise ValueError('finite_independent_group_target_required')


@dataclass(frozen=True)
class ActivationForecast:
    original_key: str
    at_ns: int
    contexts: tuple
    key: str


class BodyBatchPlanner:
    def __init__(self,geometry,profile,*,search_policy='long_first_v1'):
        if type(geometry)is not BodyGeometry or type(profile)is not BodyMotionProfile:
            raise ValueError('matching_body_batch_geometry_and_profile_required')
        if (type(search_policy)is not str or search_policy not in('long_first_v1','owner_period_first_v1','half_first_v1','arm_head_half_body_full_v1','arm_two_cycle_head_half_body_full_v1','arm_two_cycle_head_full_body_full_v1')or
                search_policy!='long_first_v1'and profile.executor_period_s!=.04):
            raise ValueError('explicit_body_curve_search_policy_required')
        self.search_policy=search_policy
        self.single=BodyGroupPlanner(geometry,profile)
        self.profile,self.geometry=profile,geometry
        self.last_attempts=[]
        self._prediction_executors=None

    def predict(self,contexts,submitted_ns,delay_s):
        at=submitted_ns+round(delay_s*1e9)
        executors={n:_predict_executor(contexts[n],delay_s,submitted_ns,self.single.profiles[n])for n in GROUPS}
        predicted={n:reference_context(r,contexts[n].path_bytes)for n,r in executors.items()}
        result=ActivationForecast(context_key(contexts,submitted_ns,delay_s),at,tuple(predicted.items()),context_key(predicted,at,0.))
        # One decoded worker-private executor per exact predicted context.
        # Complete old forecasts are needed only for unchanged groups; new
        # targets get exact origins and their own complete ordinary/brake proof.
        # Object identity AND every context fingerprint are checked below.
        self._prediction_executors=(result,tuple(executors.items()))
        return result

    def propose(self,contexts,targets,origin_qpos,*,submitted_ns,delay_s,deadline_ns,prediction=None,prefer_slow_head=False,proof_budget_after_generation=False):
        if (type(proof_budget_after_generation)is not bool or type(prefer_slow_head)is not bool or type(contexts)is not dict or set(contexts)!=set(GROUPS)or
                type(targets)is not dict or not targets or not set(targets)<=set(GROUPS)or
                any(type(t)is not GroupTarget for t in targets.values())or
                type(submitted_ns)is not int or submitted_ns<0 or
                type(deadline_ns)is not int or deadline_ns<0 or
                type(delay_s)not in(int,float)or not math.isfinite(delay_s)or not 0<=delay_s<=4*self.profile.executor_period_s):
            raise ValueError('exact_body_batch_context_targets_and_deadline_required')
        for name,target in targets.items():
            finite_vector(target.values,len(self.single.profiles[name].names),'named group target')
            if target.ordinary_s>self.profile.max_candidate_s:
                raise ValueError('body_batch_horizon_outside_profile')
        self.last_attempts=[]
        if time.monotonic_ns()>=deadline_ns:return None
        origin=self.geometry._origin(origin_qpos)
        key=context_key(contexts,submitted_ns,delay_s)
        prediction=self.predict(contexts,submitted_ns,delay_s)if prediction is None else prediction
        if (type(prediction)is not ActivationForecast or prediction.original_key!=key or
                prediction.at_ns!=submitted_ns+round(delay_s*1e9)or
                context_key(dict(prediction.contexts),prediction.at_ns,0.)!=prediction.key):
            raise ValueError('matching_exact_activation_forecast_required')
        cached=self._prediction_executors
        executors=(dict(cached[1])if cached is not None and cached[0]is prediction else
            {n:_context_executor(dict(prediction.contexts)[n],0.,prediction.at_ns,self.single.profiles[n])for n in GROUPS})
        forecasts={n:future_path(executors[n],0.,prediction.at_ns)for n in GROUPS if n not in targets}
        origins={n:_forecast_origin(executors[n],prediction.at_ns)for n in targets}
        near_head_limit=False;high_head_acceleration=False;saturated_head_target=False
        if 'head'in targets:
            goal=np.asarray(targets['head'].values)
            boundary=(goal<=self.profile.lower[14:16]+2*self.profile.tracking_error[14:16])|(goal>=self.profile.upper[14:16]-2*self.profile.tracking_error[14:16])
            saturated_head_target=bool(np.any(boundary))
            near_head_limit=bool(np.any(boundary&(abs(goal-origins['head'].position)<=self.single.profiles['head'].max_brake_travel)))
            slow=self.single.generators['head'][1][1].profile
            high_head_acceleration=bool(np.any(abs(origins['head'].acceleration)>slow.reference_acceleration+1e-10))
        # At saturation or high incoming acceleration, test the existing alternative
        # before spending the original job budget rejecting the fast curve.
        # The selected full-head prefix can reach the saturation boundary
        # before its origin enters the final brake-travel band. Try the same
        # existing reduced-velocity candidate first there: repeated refinement
        # of an inadmissible fast brake must not consume its entire job slice.
        # This changes search order only; target, full proof and deadline stay.
        saturated_full_head=(self.search_policy=='arm_two_cycle_head_full_body_full_v1'and saturated_head_target)
        variants=((.75,1.)if prefer_slow_head or near_head_limit or high_head_acceleration or saturated_full_head else(1.,.75))if 'head'in targets else(1.,)
        divisors=((2,1,4,8)if self.search_policy=='half_first_v1'and not prefer_slow_head else
            (8,4,2,1)if self.search_policy=='owner_period_first_v1'and not prefer_slow_head else(1,2,4,8))
        # Position synthesis depends on the exact activation state and target,
        # not on the finite prefix horizon. Prepare each distinct polynomial
        # once, outside the proof search slice, under the SAME job deadline.
        # Velocity proposals remain horizon-dependent and are generated below.
        position_paths={}
        for divisor in divisors:
            for scale in variants:
                if time.monotonic_ns()>=deadline_ns:return None
                for name,target in targets.items():
                    variant=scale if name=='head'else 1.
                    identity=(name,variant)
                    if target.mode=='position'and identity not in position_paths:
                        if time.monotonic_ns()>=deadline_ns:return None
                        _,generator=self.single.generators[name][-1 if variant==.75 else 0]
                        goal=target.values
                        if name=='head'and variant==.75 and near_head_limit:
                            from .brake_enclosure import cartesian_enclosure
                            desired=np.asarray(goal)
                            boundary=(desired<=self.profile.lower[14:16]+2*self.profile.tracking_error[14:16])|(desired>=self.profile.upper[14:16]-2*self.profile.tracking_error[14:16])
                            # Far movement retains the requested target. Only
                            # the final brake-travel band needs bounded steps.
                            boundary&=abs(desired-origins[name].position)<=self.single.profiles[name].max_brake_travel
                            full=self.single.profiles[name]
                            for fraction in (1.,.5,.25,.125,.0625):
                                if time.monotonic_ns()>=deadline_ns:return None
                                goal=desired.copy();goal[boundary]=origins[name].position[boundary]+fraction*(desired[boundary]-origins[name].position[boundary])
                                path=generator.propose(origins[name],goal)
                                if path is None:return None
                                if not np.any(boundary):break
                                polynomial=path.export()
                                try:
                                    low,high,stop,travel,peak=cartesian_enclosure(polynomial,polynomial.duration,full,interval_s=.05,deadline_ns=deadline_ns)
                                except TimeoutError:return None
                                if (np.all(low-full.array('tracking_error')>=full.lower)and np.all(high+full.array('tracking_error')<=full.upper)and
                                        np.all(stop<=full.max_brake_time)and np.all(travel<=full.max_brake_travel)and np.all(peak<=full.motion_velocity)):break
                            # This selects a synthesis candidate only. The
                            # unchanged complete20-axis proof below is decisive.
                        else:path=generator.propose(origins[name],goal)
                        if path is None:return None
                        position_paths[identity]=path.export()
                began=time.monotonic_ns()
                if began>=deadline_ns:return None
                final=divisor==divisors[-1] and scale==variants[-1]
                # Retain the existing finite-prefix construction/proof slice.
                # Reusable position synthesis above and every retry still
                # share the unchanged absolute worker deadline.
                attempt_budget_ns=28_000_000 if self.profile.executor_period_s==.04 else 12_000_000
                # Keep one complete proof slice. A head-scale retry cannot
                # inherit its work; all attempts retain the absolute cutoff.
                attempt_deadline=deadline_ns if final else min(deadline_ns,began+attempt_budget_ns)
                ordinary={};scheduled={};rejected=False
                for name,target in targets.items():
                    group_divisor=(2 if not prefer_slow_head and (
                        self.search_policy=='arm_head_half_body_full_v1'and name in('left','right','head')or
                        self.search_policy=='arm_two_cycle_head_half_body_full_v1'and name=='head')else 1)
                    # Full-head search proves the available original prefix first;
                    # shorter complete alternatives still share the same deadline.
                    # Source expiry and admission floor this proof independently.
                    duration=max(min(target.ordinary_s,self.profile.executor_period_s),target.ordinary_s/(divisor*group_divisor))
                    if (self.search_policy in('arm_two_cycle_head_half_body_full_v1','arm_two_cycle_head_full_body_full_v1')and
                            not prefer_slow_head and name in('left','right')):
                        # Cover one missed owner update without forcing the
                        # geometry proof across the full available arm lease.
                        duration=min(target.ordinary_s,max(self.profile.executor_period_s,
                            2*self.profile.executor_period_s/divisor))
                    _,generator=self.single.generators[name][-1 if name=='head'and scale==.75 else 0]
                    state=origins[name]
                    if target.mode=='velocity':
                        parts=rate_components(generator,state,np.asarray(target.values),duration)
                        if parts is None:rejected=True;break
                        ordinary[name],scheduled[name]=parts
                    else:
                        path=position_paths[name,scale if name=='head'else 1.]
                        own=finite_interval(path,duration)
                        ordinary[name]=own
                        scheduled[name]=own.then(BrakeTrajectory(own.sample(own.duration),self.single.profiles[name]).export())
                if rejected:return None
                whole=PolynomialTrajectory.combine(*(scheduled[n]if n in scheduled else forecasts[n]for n in GROUPS))
                generation_finished=time.monotonic_ns()
                if proof_budget_after_generation:
                    # Give the bounded local park proof24ms after finite
                    # construction, capped by its original absolute worker
                    # deadline. No preparation or retry renews that deadline.
                    attempt_deadline=deadline_ns if final else min(deadline_ns,generation_finished+24_000_000)
                try:proof=self.single.validator.validate_scheduled(whole,origin,deadline_ns=attempt_deadline)
                except TimeoutError:proof=None
                finished=time.monotonic_ns()
                reason='validation_deadline'if proof is None or finished>=attempt_deadline else proof.reason
                self.last_attempts.append(dict(divisor=divisor,head_velocity_scale=scale,
                    started_ns=began,generation_finished_ns=generation_finished,finished_ns=finished,
                    deadline_ns=attempt_deadline,proof_queries=0 if proof is None else proof.queries,reason=reason))
                if finished>=deadline_ns:return None
                if proof is not None and proof.accepted and reason!='validation_deadline':
                    return tuple(GroupPlan(n,ordinary[n],whole,proof,self.profile.identity,
                        scale if n=='head'else 1.,key,tuple(self.last_attempts),prediction.key)for n in GROUPS if n in targets)
                if reason not in ('joint_or_brake_envelope','collision_enclosure','validation_deadline'):return None
        return None
