"""One robot-local active trajectory per axis; target replacement never rebases q/v/a."""
import uuid
import numpy as np
from ruckig import Ruckig,InputParameter,OutputParameter,Result,ControlInterface,Synchronization
from .motion import JointState,BrakeTrajectory
from .model import finite_vector
from .body_groups import GROUPS,INDICES,GroupProfile
from .wheel_motion import ProportionalWheelBrake,_ScalarProfile,_direction

def _frozen_state(state):
    # All executor states are owned finite copies. Replacement/adoption swaps
    # objects; no executor writes through these arrays.
    for values in(state.position,state.velocity,state.acceleration):values.setflags(write=False)
    return state

class TargetExecutor:
    def __init__(self,state,profile,*,velocity=False,synchronize=False,enforce_brake_envelope=True):
        self.profile=profile;self.state=_frozen_state(JointState.create(state.position,state.velocity,state.acceleration))
        self.enforce_brake_envelope=enforce_brake_envelope
        self.velocity_control=velocity;self.mode="hold";self.deadline_ns=0;self.pursuit_budget_ns=None
        self.otg=Ruckig(len(state.position),.002);self.request=InputParameter(len(state.position));self.output=OutputParameter(len(state.position))
        self.request.synchronization=Synchronization.Time if synchronize else Synchronization.No
        self.request.control_interface=ControlInterface.Velocity if velocity else ControlInterface.Position
        self.request.max_velocity=np.asarray(profile.reference_velocity).tolist()
        self.request.max_acceleration=np.asarray(profile.reference_acceleration).tolist()
        self.request.max_jerk=np.asarray(profile.reference_jerk).tolist()
        self.request.target_velocity=[0.]*len(state.position);self.request.target_acceleration=[0.]*len(state.position)
        self.request.target_position=self.state.position.tolist()
        self._brake=None;self._elapsed=0.;self._candidate=None;self._fallback=None;self._sync()
    def _sync(self):
        self.request.current_position=self.state.position.tolist();self.request.current_velocity=self.state.velocity.tolist();self.request.current_acceleration=self.state.acceleration.tolist()
    def replace(self,target,deadline_ns,now_ns,*,velocity=None,max_velocity=None):
        target=finite_vector(target,len(self.state.position),"local target")
        mode=self.velocity_control if velocity is None else velocity
        if type(mode)is not bool or type(deadline_ns)is not int or type(now_ns)is not int or not now_ns<deadline_ns<=now_ns+20_000_000_000:
            raise ValueError("finite_original_target_deadline_required")
        cap=self.profile.reference_velocity if max_velocity is None else finite_vector(max_velocity,len(target),"requested velocity cap")
        if np.any(cap<=0)or np.any(cap>self.profile.reference_velocity):raise ValueError("requested_velocity_cap_outside_profile")
        if mode:
            if np.any(abs(target)>self.profile.reference_velocity+1e-12):raise ValueError("velocity_target_outside_profile")
        elif np.any(target<self.profile.lower)or np.any(target>self.profile.upper):raise ValueError("position_target_outside_profile")
        self.request.max_velocity=np.asarray(cap).tolist()
        if self.mode=="braking":self._fallback=(self._brake,self._elapsed)
        elif self.mode!="pursuit":self._fallback=None
        self.velocity_control=mode;self.request.control_interface=ControlInterface.Velocity if mode else ControlInterface.Position
        if mode:self.request.target_velocity=target.tolist();self.request.target_acceleration=[0.]*len(target)
        else:self.request.target_position=target.tolist();self.request.target_velocity=[0.]*len(target);self.request.target_acceleration=[0.]*len(target)
        self._sync();self.deadline_ns=deadline_ns;self.mode="pursuit";self._brake=None;self._candidate=None
    def brake(self):
        if self.mode!="pursuit":return
        self._candidate=None;self.pursuit_budget_ns=None
        if self._fallback is not None:
            self._brake,self._elapsed=self._fallback;self._fallback=None;self.mode="braking";return
        if max(np.max(abs(self.state.velocity)),np.max(abs(self.state.acceleration)))<1e-14:self.mode="hold";return
        prepared=getattr(self,"_prepared_brake",None)
        self._brake=prepared[1]if prepared is not None and prepared[0]is self.state else BrakeTrajectory(self.state,self.profile,enforce_envelope=self.enforce_brake_envelope)
        self._elapsed=0.;self.mode="braking"
    def preview_brake(self):
        if self.mode=="hold":return self.state
        if self.mode=="braking":path,elapsed=self._brake,self._elapsed
        elif self._fallback is not None:path,elapsed=self._fallback
        else:
            prepared=getattr(self,"_prepared_brake",None)
            if prepared is None or prepared[0]is not self.state:
                path=BrakeTrajectory(self.state,self.profile,enforce_envelope=self.enforce_brake_envelope)
                prepared=(self.state,path);self._prepared_brake=prepared
            path,elapsed=prepared[1],0.
        return path.sample(min(elapsed+.002,path.duration))
    def preview(self,boundary_ns):
        if self.mode=="pursuit"and boundary_ns>=self.deadline_ns:self.brake()
        if self._candidate is not None:return self._candidate[1]
        if self.mode=="hold":self._candidate=("hold",self.state);return self.state
        if self.mode=="braking":
            state=self._brake.sample(min(self._elapsed+.002,self._brake.duration));self._candidate=("braking",_frozen_state(state));return state
        # Last adoption already passed output to this input; replacement
        # explicitly synchronizes once. Do not rewrite the same q/v/a twice.
        result=self.otg.update(self.request,self.output)
        if result not in(Result.Working,Result.Finished):raise ValueError("local_trajectory_generation_refused")
        # Ruckig may finish a few ULPs beyond an exact joint endpoint. The
        # validated position goal is the exact stationary terminal state;
        # retain strict plant bounds rather than widening their tolerance.
        state=_frozen_state(JointState.create(self.request.target_position)
            if result==Result.Finished and not self.velocity_control else
            JointState.create(self.output.new_position,self.output.new_velocity,self.output.new_acceleration))
        self._candidate=(result,state);return state
    def adopt(self):
        if self._candidate is None:raise ValueError("preview_before_local_reference_adoption")
        kind,state=self._candidate;self.state=_frozen_state(state);self._candidate=None
        if kind=="braking":
            self._elapsed+=.002
            if self._elapsed>=self._brake.duration-1e-12:self.mode="hold";self._brake=None
        elif kind!="hold":
            self._fallback=None
            self.output.pass_to_input(self.request)
            if kind==Result.Finished and not self.velocity_control:self.mode="hold"
    @property
    def at_rest(self):return self.mode=="hold"

class TargetBodyReferences:
    def __init__(self,state,profile,*,enforce_brake_envelope=True,input_lifetime_ns=200_000_000):
        if input_lifetime_ns not in (200_000_000,400_000_000,500_000_000):raise ValueError('explicit_reference_lifetime_required')
        self.input_lifetime_ns=input_lifetime_ns
        self.profile=profile;self.epoch=uuid.uuid4().hex;self._step_index=0;self._now=-1
        self._refs={n:TargetExecutor(JointState.create(state.position[INDICES[n]],state.velocity[INDICES[n]],state.acceleration[INDICES[n]]),GroupProfile(profile,n),synchronize=n in("left","right"),enforce_brake_envelope=enforce_brake_envelope)for n in GROUPS}
        self._revisions={n:0 for n in GROUPS};self._committed_brakes={};self._state_key=None;self._state_value=None
    @property
    def state(self):
        states=tuple(r.state for r in self._refs.values())
        if self._state_key is None or any(a is not b for a,b in zip(states,self._state_key)):
            self._state_value=_frozen_state(JointState.create(*(np.concatenate([getattr(s,k)for s in states])for k in("position","velocity","acceleration"))))
            self._state_key=states
        return self._state_value
    @property
    def at_rest(self):return all(r.at_rest for r in self._refs.values())
    def mode(self,n):return self._refs[n].mode
    def deadline(self,n):return self._refs[n].deadline_ns
    def stationary_at(self,n,target):
        r=self._refs[n];return r.at_rest and np.all(abs(r.state.position-np.asarray(target))<=1e-10)
    def replace(self,n,target,deadline_ns,now_ns,*,velocity=False,max_velocity=None):
        self._refs[n].replace(target,deadline_ns,now_ns,velocity=velocity,max_velocity=max_velocity);self._revisions[n]+=1
    def brake(self,n=None):
        for name in(GROUPS if n is None else(n,)):
            old=self._refs[name].mode;self._refs[name].brake()
            if old!=self._refs[name].mode:self._revisions[name]+=1
    def preview(self,boundary_ns):
        for r in self._refs.values():r.preview(boundary_ns)
        self._preview_state=_frozen_state(JointState.create(*(np.concatenate([getattr(r._candidate[1],k)for r in self._refs.values()])for k in("position","velocity","acceleration"))))
        return self._preview_state
    def executing_brakes(self,context):
        result={}
        for n,r in self._refs.items():
            retained=(r._brake,r._elapsed)if r.mode=="braking"else r._fallback
            if retained is None:continue
            path,elapsed=retained;cached=self._committed_brakes.get(n)
            if cached is None or cached[0]is not path or cached[1]!=context:
                from .committed_brake import CommittedBrake
                binding=CommittedBrake.from_state(n,path.initial,self.profile,context)
                # A certificate helper is an enclosure/identity witness, never
                # a second executor. Its original programme must agree exactly.
                for at in(0.,elapsed,min(path.duration,elapsed+.002)):
                    expected,actual=path.sample(at),binding.sample(at)
                    if any(not np.array_equal(getattr(expected,k),getattr(actual,k))for k in("position","velocity","acceleration")):
                        raise ValueError("committed_brake_programme_mismatch")
                cached=(path,context,binding);self._committed_brakes[n]=cached
            result[n]=(cached[2],elapsed)
        return result
    def preview_with_brakes(self,candidate,names):
        fields=[getattr(candidate,k).copy()for k in("position","velocity","acceleration")]
        for n in names:
            if n not in self._refs:continue
            brake=self._refs[n].preview_brake()
            for field,k in zip(fields,("position","velocity","acceleration")):field[INDICES[n]]=getattr(brake,k)
        return JointState.create(*fields)
    def adopt(self,now_ns):
        for n,r in self._refs.items():
            old=r.mode;r.adopt()
            r.pursuit_budget_ns=max(0,min(self.input_lifetime_ns,r.deadline_ns-now_ns))if r.mode=="pursuit"else None
            if old!=r.mode:self._revisions[n]+=1
        self._state_key=tuple(r.state for r in self._refs.values())
        self._state_value=self._preview_state
        self._step_index+=1;self._now=now_ns

class WheelTargetExecutor:
    """One normalized scalar OTG preserves the selected proportional wheel law."""
    def __init__(self,state,limits,*,enforce_brake_envelope=True,input_lifetime_ns=200_000_000):
        if input_lifetime_ns not in (200_000_000,400_000_000,500_000_000):raise ValueError('explicit_reference_lifetime_required')
        self.input_lifetime_ns=input_lifetime_ns
        self.enforce_brake_envelope=enforce_brake_envelope
        self.profile=limits;self.state=_frozen_state(JointState.create(state.position,state.velocity,state.acceleration))
        self.mode="hold";self.deadline_ns=0;self.pursuit_budget_ns=None
        self._scalar=None;self._basis=None;self._anchor=None;self._brake=None;self._elapsed=0.;self._candidate=None;self._fallback=None
    def replace(self,target,deadline_ns,now_ns):
        target=finite_vector(target,3,"wheel velocity target")
        if np.any(abs(target)>self.profile.reference_velocity_rad_s+1e-12):raise ValueError("wheel_target_outside_profile")
        if self._scalar is None or self.mode=="hold":
            basis,index,state=_direction(self.state,target)
            self._basis=basis;self._anchor=self.state.position.copy()
            self._scalar=TargetExecutor(state,_ScalarProfile(self.profile),velocity=True,enforce_brake_envelope=self.enforce_brake_envelope)
        else:
            index=int(np.argmax(abs(self._basis)))
            if np.max(abs(target-self._basis*target[index]))>1e-9:raise ValueError("wheel_twist_change_requires_completed_stop")
        index=int(np.argmax(abs(self._basis)))
        if self.mode=="braking":
            self._fallback=(self._brake,self._elapsed)
            self._scalar.state=JointState.create([(self.state.position[index]-self._anchor[index])/self._basis[index]],
                [self.state.velocity[index]],[self.state.acceleration[index]])
            self._scalar._sync()
        elif self.mode!="pursuit":self._fallback=None
        self._scalar.replace([float(target[index])],deadline_ns,now_ns,velocity=True)
        self.deadline_ns=deadline_ns;self.mode="pursuit";self._brake=None;self._candidate=None
    def brake(self):
        if self.mode!="pursuit":return
        self.pursuit_budget_ns=None;self._candidate=None
        if self._fallback is not None:
            self._brake,self._elapsed=self._fallback;self._fallback=None;self.mode="braking";return
        if max(np.max(abs(self.state.velocity)),np.max(abs(self.state.acceleration)))<1e-14:self.mode="hold";return
        prepared=getattr(self,"_prepared_brake",None)
        self._brake=prepared[1]if prepared is not None and prepared[0]is self.state else ProportionalWheelBrake(self.state,self.profile,enforce_envelope=self.enforce_brake_envelope)
        self._elapsed=0.;self.mode="braking"
    def preview(self,boundary_ns):
        if self.mode=="pursuit"and boundary_ns>=self.deadline_ns:self.brake()
        if self._candidate is not None:return self._candidate[1]
        if self.mode=="hold":self._candidate=("hold",self.state);return self.state
        if self.mode=="braking":state=self._brake.sample(min(self._elapsed+.002,self._brake.duration));kind="braking"
        else:
            s=self._scalar.preview(boundary_ns);state=JointState.create(self._anchor+self._basis*s.position[0],self._basis*s.velocity[0],self._basis*s.acceleration[0]);kind="pursuit"
        self._candidate=(kind,_frozen_state(state));return state
    def preview_brake(self):
        if self.mode=="hold":return self.state
        if self.mode=="braking":path,elapsed=self._brake,self._elapsed
        elif self._fallback is not None:path,elapsed=self._fallback
        else:
            prepared=getattr(self,"_prepared_brake",None)
            if prepared is None or prepared[0]is not self.state:
                path=ProportionalWheelBrake(self.state,self.profile,enforce_envelope=self.enforce_brake_envelope)
                prepared=(self.state,path);self._prepared_brake=prepared
            path,elapsed=prepared[1],0.
        return path.sample(min(elapsed+.002,path.duration))
    def adopt(self,now_ns):
        kind,state=self._candidate;self.state=_frozen_state(state);self._candidate=None
        if kind=="braking":
            self._elapsed+=.002
            if self._elapsed>=self._brake.duration-1e-12:self.mode="hold";self._brake=None;self._scalar=None
        elif kind=="pursuit":
            self._fallback=None
            self._scalar.adopt();self.mode=self._scalar.mode
        self.pursuit_budget_ns=max(0,min(self.input_lifetime_ns,self.deadline_ns-now_ns))if self.mode=="pursuit"else None


class IndependentWheelTargetExecutor:
    """Persistent per-wheel velocity OTG for the active non-strict swerve path."""
    def __init__(self,state,limits,*,enforce_brake_envelope=True,input_lifetime_ns=200_000_000):
        if input_lifetime_ns not in (200_000_000,400_000_000,500_000_000):raise ValueError('explicit_reference_lifetime_required')
        object.__setattr__(self,'input_lifetime_ns',input_lifetime_ns)
        if type(limits.brake_policy)is not str or limits.brake_policy!='independent_axis_v1':
            raise ValueError('independent_wheel_policy_required')
        object.__setattr__(self,'policy','independent_axis_v1')
        object.__setattr__(self,'_native_braking',False)
        object.__setattr__(self,'_executor',TargetExecutor(state,limits,velocity=True,
            enforce_brake_envelope=enforce_brake_envelope))
    def __getattr__(self,name):return getattr(self._executor,name)
    def __setattr__(self,name,value):
        if name in ('policy','_executor','_native_braking','input_lifetime_ns'):object.__setattr__(self,name,value)
        else:setattr(self._executor,name,value)
    def native_sync(self,state,mode):
        e=self._executor
        e.state=_frozen_state(JointState.create(state.position,state.velocity,state.acceleration))
        e.mode=mode;e._candidate=None;e._fallback=None;e._brake=None;e._elapsed=0.
        e._sync()
        object.__setattr__(self,'_native_braking',mode=='braking')
    def replace(self,target,deadline_ns,now_ns):
        e=self._executor
        if self._native_braking:
            # C owns the active brake. Its q/v/a are synchronized above, so
            # retarget from that state without retaining a stale local path.
            e.mode='hold';e._brake=None;e._elapsed=0.;e._fallback=None
            object.__setattr__(self,'_native_braking',False)
        e.replace(target,deadline_ns,now_ns,velocity=True)
    def brake(self):self._executor.brake()
    def _prepare_native_brake(self):
        e=self._executor
        if self._native_braking and e.mode=='braking' and e._brake is None:
            e._brake=BrakeTrajectory(e.state,e.profile,enforce_envelope=e.enforce_brake_envelope)
            e._elapsed=0.
    def preview(self,boundary_ns):
        self._prepare_native_brake()
        return self._executor.preview(boundary_ns)
    def preview_brake(self):
        self._prepare_native_brake()
        return self._executor.preview_brake()
    def adopt(self,now_ns):
        self._executor.adopt()
        self._executor.pursuit_budget_ns=(max(0,min(self.input_lifetime_ns,self._executor.deadline_ns-now_ns))
            if self._executor.mode=='pursuit'else None)


class TargetWheelReferences:
    def __init__(self,state,limits,*,enforce_brake_envelope=True,input_lifetime_ns=200_000_000):
        if limits.brake_policy=='independent_axis_v1':
            self.reference=IndependentWheelTargetExecutor(state,limits,enforce_brake_envelope=enforce_brake_envelope,input_lifetime_ns=input_lifetime_ns)
        elif limits.brake_policy=='proportional_twist_v1':
            self.reference=WheelTargetExecutor(state,limits,enforce_brake_envelope=enforce_brake_envelope,input_lifetime_ns=input_lifetime_ns)
        else:raise ValueError('explicit_wheel_reference_policy_required')
        self.epoch=uuid.uuid4().hex;self.revision=0;self.step=0;self._committed_brake=None
    @property
    def state(self):return self.reference.state
    @property
    def at_rest(self):return self.reference.mode=="hold"
    def brake(self):
        old=self.reference.mode;self.reference.brake()
        if old!=self.reference.mode:self.revision+=1
    def replace(self,target,deadline_ns,now_ns):self.reference.replace(target,deadline_ns,now_ns);self.revision+=1
    def executing_brakes(self,context):
        r=self.reference;retained=(r._brake,r._elapsed)if r.mode=="braking"else r._fallback
        if retained is None:return{}
        path,elapsed=retained;cached=self._committed_brake
        if cached is None or cached[0]is not path or cached[1]!=context:
            from .committed_brake import CommittedBrake
            binding=CommittedBrake.from_state("wheels",path.initial,r.profile,context)
            for at in(0.,elapsed,min(path.duration,elapsed+.002)):
                expected,actual=path.sample(at),binding.sample(at)
                if any(not np.array_equal(getattr(expected,k),getattr(actual,k))for k in("position","velocity","acceleration")):
                    raise ValueError("committed_wheel_brake_programme_mismatch")
            cached=(path,context,binding);self._committed_brake=cached
        return{"wheels":(cached[2],elapsed)}
    def preview_with_brake(self):
        return self.reference.preview_brake()
    def preview(self,boundary_ns):return self.reference.preview(boundary_ns)
    def adopt(self,now_ns):self.reference.adopt(now_ns);self.step+=1
