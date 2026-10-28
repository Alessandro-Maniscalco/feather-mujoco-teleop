"""Worker-private Cartesian/group/wheel proposals for the sole body owner."""
import time
from dataclasses import replace
import numpy as np
import pinocchio as pin
from .body_configuration import BodyConfiguration
from .body_geometry import BodyGeometry
from .body_batch import BodyBatchPlanner,GroupTarget
from .body_groups import GROUPS,INDICES,context_key
from .body_drive import WheelPlanner
from .wheel_motion import predict_context as wheel_prediction
from .mapping import quaternion_matrix
from .model import ArmIK
from .history_codec import estimate_packed
from .rate_policy import cartesian_rate,policy_for_profile
from .runtime import _PlannerStages


def planning_factory(configuration,channel):
    if type(configuration)is not BodyConfiguration or channel not in ('left','right','body','park'):
        raise ValueError('explicit_body_worker_configuration_required')
    plant=configuration.plant();model=plant.model
    profile,body,dynamics,_=configuration.load();geometry=configuration.geometry(model)
    planner=BodyBatchPlanner(geometry,body,search_policy=profile.raw.get('body_curve_search_policy','long_first_v1'));wheels=WheelPlanner(dynamics.wheels)
    ik=ArmIK(model);rates=policy_for_profile(profile);stage_times={}
    def compute(payload):
        stages=_PlannerStages(stage_times,True)
        now=time.monotonic_ns();deadline=payload['deadline_ns']
        if now>=deadline:return dict(accepted=False,reason='worker_deadline')
        contexts=payload['references'];submitted=payload['submitted_ns'];delay=payload['delay_s']
        prediction=planner.predict(contexts,submitted,delay)
        stages.mark('exact_reference_prediction')
        targets=dict(payload['targets']);estimate=None
        if channel in ('left','right'):
            if 'arm_intents'in payload:
                intents=payload['arm_intents']
                if (configuration.scheduling_policy not in('end_cycle_bilateral_v1','end_cycle_complete_batch_v1')or
                        configuration.arm_control_policy!='ik_position_v1'or
                        targets and(configuration.scheduling_policy!='end_cycle_complete_batch_v1'or
                            not set(targets)<={'head','torso','steering'})or
                        type(intents)is not tuple or len(intents)!=2 or
                        tuple(i.channel for i in intents)!=('left','right')):
                    return dict(accepted=False,reason='bilateral_job_identity')
                origin_qpos=payload['qpos'].copy()
                for name in GROUPS:origin_qpos[geometry.qids[INDICES[name]]]=dict(prediction.contexts)[name].state.position
                transforms={i.channel:pin.SE3(quaternion_matrix(i.goal.orientation),np.asarray(i.goal.position))for i in intents}
                solved=ik.solve(origin_qpos,transforms,active_sides=('left','right'),deadline_ns=deadline)
                stages.mark('bilateral_ik')
                if not solved.converged:return dict(accepted=False,reason='bilateral_ik:'+solved.reason)
                targets.update({i.channel:GroupTarget('position',tuple(float(x)for x in solved.positions[INDICES[i.channel]]),
                    payload['arm_ordinary_s'][i.channel])for i in intents})
                stages.mark('bilateral_position_targets')
            else:
                targets,estimate=single_arm(payload,channel,targets,prediction,stages,deadline)
                if targets is None:return estimate
        park_slow_first=(configuration.park_activation_cycles==4 and channel in('body','park')and
            (set(targets)=={'left','right','head','torso'}or
                profile.raw.get('operator_park_policy')=='arms_then_head_torso_v1'and
                payload.get('park_stage')in('arms','head_torso')))
        result=planner.propose(contexts,targets,payload['qpos'],submitted_ns=submitted,delay_s=delay,deadline_ns=deadline,
            prediction=prediction,prefer_slow_head=park_slow_first,proof_budget_after_generation=park_slow_first)
        stages.mark('native_curves_and_complete_body_proof')
        if result is None:return dict(accepted=False,reason='complete_body_proposal_rejected',attempts=planner.last_attempts)
        wheel_plan=None
        if payload.get('wheel_velocity')is not None:
            ws=payload['wheel_snapshot']
            predicted=wheel_prediction(ws.context,delay,submitted,dynamics.wheels)
            origin=predicted.state
            wheel_plan=wheels.propose(origin,payload['wheel_velocity'],payload['wheel_ordinary_s'],deadline_ns=deadline)
            if wheel_plan is None:return dict(accepted=False,reason='finite_wheel_proposal_rejected',attempts=planner.last_attempts)
            wheel_plan=replace(wheel_plan,activation_key=context_key({'wheels':predicted},
                submitted+round(delay*1e9),0.,names=('wheels',)))
            stages.mark('wheel_prediction_and_curve')
        if time.monotonic_ns()>=deadline:return dict(accepted=False,reason='worker_deadline',attempts=planner.last_attempts)
        primary_attempts=list(planner.last_attempts);head_plans=None
        optional=payload.get('optional_head')
        if optional is not None:
            if (profile.raw.get('body_ordinary_coupling_policy')!='optional_head_complete_batch_v1'or
                    channel not in('left','right')or type(optional)is not dict or
                    set(optional)!={'targets','deadlines','sources','frames','command_value'}or
                    type(optional['targets'])is not GroupTarget):
                return dict(accepted=False,reason='optional_head_job_identity')
            # Spend at most one third of the remaining original budget on the optional
            # COMPLETE graph; retain the other two thirds for returning the primary.
            # Neither a refusal nor an exhausted optional proof erases it.
            began=time.monotonic_ns();optional_deadline=began+max(0,deadline-began)//3
            if began<optional_deadline:
                try:
                    proposal=planner.propose(contexts,{**targets,'head':optional['targets']},payload['qpos'],
                        submitted_ns=submitted,delay_s=delay,deadline_ns=optional_deadline,prediction=prediction)
                    if proposal is not None and time.monotonic_ns()<optional_deadline:head_plans=proposal
                except (ValueError,TimeoutError):pass
            stages.mark('optional_complete_head_proof')
        if time.monotonic_ns()>=deadline:return dict(accepted=False,reason='worker_deadline',attempts=primary_attempts)
        return dict(accepted=True,plans=result,**({'head_plans':head_plans}if optional is not None else{}),wheels=wheel_plan,attempts=primary_attempts,
            rate_estimate=None if estimate is None else dict(admitted=estimate.admitted,reason=estimate.reason,
                samples=estimate.samples,linear=estimate.linear,angular=estimate.angular,expiry_ns=estimate.expiry_ns))

    def single_arm(payload,channel,targets,prediction,stages,deadline):
        estimate=None
        intent=payload['intent'];goal=intent.goal
        if (intent.channel!=channel or targets and
                (configuration.scheduling_policy not in('arm_body_batch_v1','end_cycle_arm_body_batch_v1','end_cycle_complete_batch_v1') or
                 not set(targets)<= {'head','torso','steering'})):
            return None,dict(accepted=False,reason='arm_job_identity')
        transform=pin.SE3(quaternion_matrix(goal.orientation),np.asarray(goal.position))
        origin_qpos=payload['qpos'].copy()
        for name in GROUPS:
            origin_qpos[geometry.qids[INDICES[name]]]=dict(prediction.contexts)[name].state.position
        solved=ik.solve(origin_qpos,{channel:transform},active_sides=(channel,),deadline_ns=deadline)
        stages.mark('ik')
        if not solved.converged:return None,dict(accepted=False,reason='ik:'+solved.reason)
        if configuration.arm_control_policy=='ik_position_v1':
            # Retain the solved reachable target instead of discarding it
            # and constructing a second velocity-based candidate. Ruckig
            # and the same complete20-axis proof still bind every segment.
            targets[channel]=GroupTarget('position',tuple(float(x)for x in solved.positions[INDICES[channel]]),payload['ordinary_s'])
            stages.mark('ik_position_target')
        else:
            estimate=estimate_packed(payload['source_history'],intent,payload['submitted_ns'],
                clock_rate_bound_ppm=profile.raw['source_clock_rate_bound_ppm'],
                linear_cap_m_s=rates['linear_task_cap_m_s'],angular_cap_rad_s=rates['angular_task_cap_rad_s'])
            velocity=cartesian_rate(model,origin_qpos,channel,transform,estimate.linear,estimate.angular)
            targets[channel]=GroupTarget('velocity',tuple(float(x)for x in velocity),payload['ordinary_s'])
            stages.mark('history_and_cartesian_rate')
        return targets,estimate
    compute.stage_times=stage_times
    return compute
