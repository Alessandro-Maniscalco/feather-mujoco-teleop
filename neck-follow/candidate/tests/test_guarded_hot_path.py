"""Guard arithmetic parity and original worker clocks; no formal timing claim."""
from types import SimpleNamespace
import numpy as np
import pytest
from test_region_runtime_real import real_setup
from test_simple_body_runtime import configuration
from teleop_v2.body_numeric_guard import NumericGuard
from teleop_v2.region_stopping_guard import RegionGuard
from teleop_v2.stopping_reserve import StoppingSet,stopping_set
from teleop_v2.motion import JointState
from teleop_v2.committed_brake import CommittedBrake
from teleop_v2.qualified_region import GROUPS
from teleop_v2.simple_body_runtime import SimpleBodyRuntime

FIELDS=('lower','upper','brake_time','brake_travel','total_travel','peak_velocity')

def original_bad(s,p):
    return np.flatnonzero((s.lower-p.tracking_error<p.lower)|(s.upper+p.tracking_error>p.upper)|
        (s.brake_time>p.max_brake_time)|(s.brake_travel>p.max_brake_travel)|
        (s.peak_velocity>p.motion_velocity+1e-10))


def test_native_stopping_limits_preserve_exact_boundary_arithmetic(real_setup):
    s=real_setup;check=NumericGuard(s.plant,s.configuration.load()[2]).region_checks(s.profile,s.wheels)
    p=s.profile;stop=stopping_set(s.state.position,np.zeros(20),np.zeros(20),p)
    for field,bound in (('lower',p.lower+p.tracking_error),('upper',p.upper-p.tracking_error),
            ('brake_time',p.max_brake_time),('brake_travel',p.max_brake_travel),
            ('peak_velocity',p.motion_velocity+1e-10)):
        for i in range(20):
            for toward in (-np.inf,np.inf):
                values={k:getattr(stop,k).copy()for k in FIELDS}
                values[field][i]=np.nextafter(bound[i],toward)
                changed=StoppingSet(**values)
                assert np.array_equal(check.stopping_bad(changed),original_bad(changed,p))
    w=s.wheels
    for i in range(3):
        for field,cap in (('brake_time',w.max_brake_time),('brake_travel',w.max_brake_travel),('peak_velocity',w.motion_velocity)):
            for toward in(-np.inf,np.inf):
                values={k:np.zeros(3)for k in FIELDS};values[field][i]=np.nextafter(np.broadcast_to(cap,(3,))[i],toward)
                b=StoppingSet(**values)
                expected=np.flatnonzero((b.brake_time>w.max_brake_time)|(b.brake_travel>w.max_brake_travel)|(b.peak_velocity>w.motion_velocity))
                assert np.array_equal(check.stopping_bad(b,wheel=True),expected)


def test_native_cell_keeps_refusal_axes_and_score_at_adjacent_boundaries(real_setup):
    s=real_setup;check=NumericGuard(s.plant,s.configuration.load()[2]).region_checks(s.profile,s.wheels)
    centre=s.certificate.centres[0];radius=s.certificate.radii[0];tracking=s.profile.tracking_error
    for i in range(20):
        for sign in(-1,1):
            for direction in(-np.inf,np.inf):
                low=centre.copy();high=centre.copy()
                target=low if sign<0 else high
                target[i]=np.nextafter(centre[i]+sign*(radius[i]-tracking[i]),direction)
                slack=radius-(np.maximum(abs(low-centre),abs(high-centre))+tracking)
                score,axes=check.native_cell(centre,radius,low,high)
                assert score==float(np.min(slack/radius))
                assert axes==tuple(map(int,np.flatnonzero(slack<0)))


def test_stationary_batch_requires_all_exact_body_and_wheel_fields(real_setup):
    s=real_setup;check=NumericGuard(s.plant,s.configuration.load()[2]).region_checks(s.profile,s.wheels)
    ref=s.state;wheel=JointState.create(np.zeros(3))
    assert check.evaluate(ref,ref,wheel,wheel,ref,wheel)[6]
    for group,n in(('body',20),('wheel',3)):
        for field in('position','velocity','acceleration'):
            for i in range(n):
                nxt=JointState.create(*(getattr(ref if group=='body'else wheel,k)for k in('position','velocity','acceleration')))
                getattr(nxt,field)[i]=np.nextafter(getattr(nxt,field)[i],np.inf)
                assert not check.evaluate(ref,ref,wheel,wheel,nxt if group=='body'else ref,nxt if group=='wheel'else wheel)[6]


def test_committed_envelope_canonicalization_preserves_mixed_groups_and_fresh_progression(real_setup):
    s=real_setup;p=s.profile;numeric=NumericGuard(s.plant,s.configuration.load()[2])
    guard=RegionGuard(s.certificate,p,s.wheels,expected_context=s.context,stopping_kernel=s.kernel,
        expected_stopping_kernel_identity=s.kernel.identity,numeric_guard=numeric)
    binding=CommittedBrake.from_state('left',JointState.create(s.state.position[:7],np.full(7,.02)),p,s.context)
    for step in range(20):
        t=step*.002;own=binding.sample(t)
        q=s.state.position.copy();v=np.zeros(20);a=np.zeros(20)
        q[:7]=own.position;v[:7]=own.velocity;a[:7]=own.acceleration;v[7]=.01
        state=JointState.create(q,v,a);bindings={'left':(binding,t)}
        actual,bad=guard._stop(state,('right',),bindings)
        base_v=v.copy();base_a=a.copy();base_v[:7]=0.;base_a[:7]=0.
        mask=np.zeros(20,dtype=bool);mask[list(GROUPS['right'])]=True
        base=s.kernel.stopping_set(q,base_v,base_a,p,reaction_s=guard.reaction_s,ordinary_mask=mask)
        fields={k:getattr(base,k).copy()for k in FIELDS}
        for k in FIELDS:fields[k][:7]=getattr(binding.box,k)
        expected=StoppingSet(**fields)
        assert all(np.array_equal(getattr(actual,k),getattr(expected,k))for k in FIELDS)
        assert np.array_equal(bad,original_bad(expected,p))
        broken=JointState.create(q,v,a);broken.velocity[0]+=1e-12
        wheel=JointState.create(np.zeros(3))
        with pytest.raises(ValueError,match='progression_mismatch'):
            guard._validated_brakes(bindings,broken,wheel,state,wheel,('right',),True)


@pytest.mark.parametrize('live',(False,True))
def test_region_worker_submission_uses_actual_receipt_after_extension(live):
    calls=[];clock=[1010];future=10000000
    class Service:
        def queue(self,request,now):calls.append(('queue',request,now))
        def dispatch(self,now):calls.append(('dispatch',now))
    class Guard:
        def extension_request(self,*args,**kwargs):clock[0]=2020;return 'request'
    rt=SimpleNamespace(region_service=Service(),_next_region_request_ns=0,_region_request_serial=0,
        body=SimpleNamespace(state='current',mode=lambda n:'pursuit'if n=='left'else'hold'),
        motion_guard=Guard(),_executing_brakes=lambda:{},_admission_clock=(lambda:clock[0])if live else None)
    SimpleBodyRuntime._request_region(rt,'next',future)
    submitted=2020 if live else future
    assert calls==[('queue','request',submitted),('dispatch',submitted)]
    assert rt._next_region_request_ns==future+20000000


def test_repeated_committed_progression_reuses_exact_envelope_and_changed_program_recomputes(real_setup,monkeypatch):
    s=real_setup;p=s.profile
    guard=RegionGuard(s.certificate,p,s.wheels,expected_context=s.context,stopping_kernel=s.kernel,
        expected_stopping_kernel_identity=s.kernel.identity,numeric_guard=NumericGuard(s.plant,s.configuration.load()[2]))
    original=guard._stopping_bad;checks=[]
    def counted(stop):checks.append(stop);return original(stop)
    monkeypatch.setattr(guard,'_stopping_bad',counted)
    def state(binding,t):
        own=binding.sample(t)
        return JointState.create(np.r_[own.position,s.state.position[7:]],np.r_[own.velocity,np.zeros(13)],np.r_[own.acceleration,np.zeros(13)])
    first=CommittedBrake.from_state('left',JointState.create(s.state.position[:7],np.full(7,.02)),p,s.context)
    a=guard._stop(state(first,0.),(),{'left':(first,0.)});count=len(checks)
    for t in(.002,.004,.006):
        b=guard._stop(state(first,t),(),{'left':(first,t)})
        assert all(np.array_equal(getattr(a[0],k),getattr(b[0],k))for k in FIELDS)
    assert len(checks)==count
    second=CommittedBrake.from_state('left',JointState.create(s.state.position[:7],np.full(7,.03)),p,s.context)
    changed,bad=guard._stop(state(second,0.),(),{'left':(second,0.)})
    assert len(checks)>count
    assert np.array_equal(changed.upper[:7],second.box.upper)
    assert not np.array_equal(changed.upper[:7],first.box.upper)
