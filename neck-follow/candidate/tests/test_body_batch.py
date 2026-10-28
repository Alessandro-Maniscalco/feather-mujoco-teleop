"""Shared proof, independent curves/deadlines and atomic owner admission."""
from dataclasses import replace
import time
import numpy as np
import pytest
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_references import BodyReferences
from teleop_v2.body_groups import INDICES
from test_body_groups import rig,inputs


def batch(rig,refs,now,delay=0.):
    single,plant,profile,q,initial,_=rig
    planner=BodyBatchPlanner(single.geometry,profile);snap=refs.snapshot(now,delay)
    head=tuple(float(x)for x in(initial.position[14:16]+[.2,-.2]))
    targets={'head':GroupTarget('position',head,.06),
        'torso':GroupTarget('velocity',(.01,),.17),
        'steering':GroupTarget('position',(.3,-.3,.2),.14)}
    plans=planner.propose(dict(snap.contexts),targets,q,submitted_ns=now,delay_s=delay,
        deadline_ns=time.monotonic_ns()+200_000_000)
    assert plans is not None,planner.last_attempts
    return planner,snap,plans


def test_body_batch_shares_one_complete_proof_but_not_arrival_times_or_expiry(rig):
    single,plant,p,_,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    _,snap,plans=batch(rig,refs,now)
    assert tuple(x.group for x in plans)==('head','torso','steering')
    assert all(x.certificate is plans[0].certificate for x in plans)
    assert all(x.complete_body is plans[0].complete_body for x in plans)
    deadlines={'head':now+50_000_000,'torso':now+180_000_000,'steering':now+150_000_000}
    assert refs.commit_many(plans,snap,now,deadlines)
    for i in range(30):refs.advance(now+(i+1)*2_000_000)
    assert refs.mode('head')!='pursuit'
    assert refs.mode('torso')==refs.mode('steering')=='pursuit'
    assert all(refs.deadline(n)==v for n,v in deadlines.items())
    assert refs.state.velocity[16]>0
    assert np.array_equal(refs.state.position[:14],initial.position[:14])
    for plan in plans:
        end=plan.scheduled.sample(plan.scheduled.duration)
        assert max(abs(end.velocity))<1e-9 and max(abs(end.acceleration))<1e-9


@pytest.mark.parametrize('bad',['deadline','proof','duplicate','mixed_path','origin','context'])
def test_one_bad_batch_member_never_partially_replaces_earlier_groups(rig,bad):
    _,plant,p,_,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    _,snap,plans=batch(rig,refs,now);deadlines={x.group:now+190_000_000 for x in plans}
    before=refs.snapshot(now,0.)
    if bad=='deadline':deadlines['steering']=now
    elif bad=='proof':plans=(*plans[:-1],replace(plans[-1],certificate=replace(plans[-1].certificate,accepted=False)))
    elif bad=='duplicate':plans=(*plans,plans[0])
    elif bad=='mixed_path':
        # A different valid full proof cannot be mixed into this atomic job.
        _,_,other=batch(rig,refs,now)
        plans=(*plans[:-1],replace(plans[-1],certificate=replace(other[-1].certificate,elapsed_ns=1)))
    elif bad=='origin':
        phases=plans[-1].complete_body.axes
        translated=tuple(replace(phase,position=phase.position+.01)for phase in phases[0])
        from teleop_v2.motion import PolynomialTrajectory
        whole=PolynomialTrajectory(plans[-1].complete_body.duration,(translated,*phases[1:]))
        plans=(*plans[:-1],replace(plans[-1],complete_body=whole))
    elif bad=='context':snap=replace(snap,key='wrong')
    try:accepted=refs.commit_many(plans,snap,now,deadlines)
    except ValueError:accepted=False
    assert not accepted
    after=refs.snapshot(now,0.)
    assert before.revisions==after.revisions and before.key==after.key
    assert refs.at_rest and np.array_equal(refs.state.position,initial.position)


def test_source_renewal_of_a_new_body_batch_cannot_restart_an_expired_arm(rig):
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    snap=refs.snapshot(now,0.);target=initial.position[:7].copy();target[0]+=.3
    left=single.propose('left',dict(snap.contexts),target,q,.08,submitted_ns=now,delay_s=0.,
        deadline_ns=time.monotonic_ns()+200_000_000)
    assert refs.commit(left,snap,now,now+80_000_000)
    for i in range(50):refs.advance(now+(i+1)*2_000_000)
    now+=100_000_000
    _,snap,plans=batch(rig,refs,now)
    assert refs.commit_many(plans,snap,now,{x.group:now+190_000_000 for x in plans})
    assert refs.deadline('left')==1_080_000_000 and refs.mode('left')!='pursuit'
    for i in range(100):refs.advance(now+(i+1)*2_000_000)
    assert refs.mode('left')=='hold' and refs.deadline('left')==1_080_000_000


@pytest.mark.parametrize('target',[GroupTarget('velocity',(.03,),.1),GroupTarget('position',(.1,.2),.1)])
def test_invalid_velocity_or_shape_never_produces_a_body_batch(rig,target):
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);snap=refs.snapshot(0,0.)
    planner=BodyBatchPlanner(single.geometry,p)
    try:result=planner.propose(dict(snap.contexts),{'torso':target},q,submitted_ns=0,delay_s=0.,
        deadline_ns=time.monotonic_ns()+200_000_000)
    except ValueError:result=None
    assert result is None and refs.at_rest


def test_projected_expiry_can_only_brake_earlier_and_does_not_redate_the_owner_clock(rig):
    _,plant,p,_,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    _,snap,plans=batch(rig,refs,now)
    assert refs.commit_many(plans,snap,now,{x.group:now+20_000_000 for x in plans})
    refs.advance(now+1_000_000,boundary_ns=now+30_000_000)
    assert all(refs.mode(n)!='pursuit'for n in ('head','torso','steering'))
    # Numerical execution consumed a2ms quantum, but no source/owner timestamp
    # was advanced to its prospective expiry boundary.
    assert refs.snapshot(now+2_000_000,0.).submitted_ns==now+2_000_000
    assert all(refs.deadline(n)==now+20_000_000 for n in ('head','torso','steering'))


class _ControlledProofClock:
    """Match candidate selection, while running the real complete proof.

    The planner sees explicit boundary instants. Each actual geometry proof
    independently gets a bounded500ms component allowance; its real result is
    never replaced. This is a numerical differential, not a timing pass.
    Production trial/worker deadlines are untouched and tested separately.
    """
    def __init__(self,planner,monkeypatch,expire_count=0,finish_offset_ns=0):
        import teleop_v2.body_batch as batch_module
        self.now=1_000_000_000;self.calls=[];self.expire_count=expire_count
        validate=planner.single.validator.validate_scheduled
        def complete(path,origin,*,deadline_ns):
            from teleop_v2.body_polynomial_codec import encode
            proof=validate(path,origin,deadline_ns=time.monotonic_ns()+500_000_000)
            assert proof.reason!='validation_deadline','Component proof exhausted its real bounded allowance'
            self.calls.append((encode(path),deadline_ns,proof))
            self.now=(deadline_ns+finish_offset_ns if len(self.calls)<=self.expire_count else self.now+1_000_000)
            return proof
        monkeypatch.setattr(batch_module,'time',self)
        monkeypatch.setattr(planner.single.validator,'validate_scheduled',complete)
    def monotonic_ns(self):return self.now
    def reset(self):
        self.now=1_000_000_000;self.calls=[]


@pytest.mark.parametrize('kind',['local','copied','replaced_by_later_prediction'])
@pytest.mark.parametrize('expired_attempts',[0,2,7])
def test_reused_prediction_and_strict_reconstruction_prove_identical_curves(rig,kind,expired_attempts,monkeypatch):
    import pickle
    from teleop_v2.body_polynomial_codec import encode
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity)
    now=1_000_000_000;snap=refs.snapshot(now,.03);contexts=dict(snap.contexts)
    planner=BodyBatchPlanner(single.geometry,p);prediction=planner.predict(contexts,now,.03)
    if kind=='copied':prediction=pickle.loads(pickle.dumps(prediction,protocol=5))
    elif kind=='replaced_by_later_prediction':planner.predict(contexts,now+1_000_000,.03)
    targets={'head':GroupTarget('position',tuple(float(x)for x in(initial.position[14:16]+[.1,-.1])),.17)}
    clock=_ControlledProofClock(planner,monkeypatch,expired_attempts)
    def propose(pred):
        clock.reset()
        plans=planner.propose(contexts,targets,q,submitted_ns=now,delay_s=.03,
            deadline_ns=now+500_000_000,prediction=pred)
        assert plans is not None,planner.last_attempts
        assert all(x['reason']=='validation_deadline'for x in planner.last_attempts[:expired_attempts])
        assert len(planner.last_attempts)==expired_attempts+1
        return plans,tuple(clock.calls)
    original,calls=propose(prediction)
    strict,reconstructed_calls=propose(pickle.loads(pickle.dumps(prediction,protocol=5)))
    assert encode(original[0].complete_body)==encode(strict[0].complete_body)
    assert original[0].activation_key==strict[0].activation_key
    assert original[0].attempts==strict[0].attempts
    assert original[0].certificate.accepted and strict[0].certificate.accepted
    for (path,deadline,proof),(other,other_deadline,other_proof)in zip(calls,reconstructed_calls,strict=True):
        assert path==other and deadline==other_deadline
        assert pickle.dumps(replace(proof,elapsed_ns=0),protocol=5)==pickle.dumps(replace(other_proof,elapsed_ns=0),protocol=5)


@pytest.mark.parametrize('predictor',['owner','lazy'])
def test_changed_trial_schedule_can_select_different_certified_curves_from_identical_prediction(rig,predictor,monkeypatch):
    import pickle
    import teleop_v2.body_batch as batch_module
    from teleop_v2.body_polynomial_codec import encode
    from test_body_prediction_sampling import owner_prediction
    if predictor=='owner':monkeypatch.setattr(batch_module,'_predict_executor',owner_prediction)
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    contexts=dict(refs.snapshot(now,.03).contexts);planner=BodyBatchPlanner(single.geometry,p)
    prediction=planner.predict(contexts,now,.03);original=pickle.dumps(prediction,protocol=5)
    targets={'head':GroupTarget('position',tuple(float(x)for x in(initial.position[14:16]+[.1,-.1])),.17)}
    clock=_ControlledProofClock(planner,monkeypatch)
    def search(expire):
        clock.reset();clock.expire_count=expire
        plans=planner.propose(contexts,targets,q,submitted_ns=now,delay_s=.03,
            deadline_ns=now+500_000_000,prediction=pickle.loads(original))
        assert plans is not None and plans[0].certificate.accepted
        return plans[0],tuple(clock.calls)
    first,early=search(0);later,late=search(2)
    assert first.activation_key==later.activation_key
    assert pickle.dumps(prediction,protocol=5)==original
    assert early[0][0]==late[0][0]  # Same fully proved first candidate.
    assert encode(first.complete_body)!=encode(later.complete_body)
    assert first.attempts[-1]['divisor']==1 and later.attempts[-1]['divisor']==2
    assert later.attempts[0]['reason']==later.attempts[1]['reason']=='validation_deadline'
    assert later.attempts[0]['finished_ns']==later.attempts[0]['deadline_ns']


@pytest.mark.parametrize('offset',[-1,0,1])
def test_complete_accepted_proof_is_usable_only_strictly_before_trial_boundary(rig,offset,monkeypatch):
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    contexts=dict(refs.snapshot(now,.03).contexts);planner=BodyBatchPlanner(single.geometry,p)
    targets={'head':GroupTarget('position',tuple(float(x)for x in(initial.position[14:16]+[.1,-.1])),.17)}
    clock=_ControlledProofClock(planner,monkeypatch,1,offset)
    plans=planner.propose(contexts,targets,q,submitted_ns=now,delay_s=.03,deadline_ns=now+500_000_000)
    assert plans is not None and all(proof.accepted for _,_,proof in clock.calls)
    assert planner.last_attempts[0]['finished_ns']==planner.last_attempts[0]['deadline_ns']+offset
    assert len(planner.last_attempts)==(1 if offset<0 else 2)
    if offset>=0:assert planner.last_attempts[0]['reason']=='validation_deadline'


def test_original_global_deadline_rejects_even_a_complete_accepted_final_proof(rig,monkeypatch):
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    contexts=dict(refs.snapshot(now,.03).contexts);planner=BodyBatchPlanner(single.geometry,p)
    targets={'head':GroupTarget('position',tuple(float(x)for x in(initial.position[14:16]+[.1,-.1])),.17)}
    clock=_ControlledProofClock(planner,monkeypatch,8)
    assert planner.propose(contexts,targets,q,submitted_ns=now,delay_s=.03,deadline_ns=now+500_000_000)is None
    assert len(clock.calls)==8 and all(proof.accepted for _,_,proof in clock.calls)
    assert planner.last_attempts[-1]['deadline_ns']==now+500_000_000
    assert planner.last_attempts[-1]['finished_ns']==now+500_000_000
    assert all(a['reason']=='validation_deadline'for a in planner.last_attempts)


def test_real_complete_proof_honors_an_already_expired_original_deadline(rig):
    # Independent actual-clock control: no controlled-clock helper is installed.
    from teleop_v2.motion import PolynomialTrajectory,PolynomialPhase
    single,_,p,q,initial,_=rig
    path=PolynomialTrajectory(.03,tuple((PolynomialPhase(.03,float(x),0.,0.,0.),)for x in initial.position))
    proof=single.validator.validate_scheduled(path,q,deadline_ns=time.monotonic_ns()-1)
    assert not proof.accepted and proof.reason=='validation_deadline'


@pytest.mark.parametrize('change',['predicted_state','original_state','deadline'])
def test_prediction_reuse_never_bypasses_mutation_or_expiry_checks(rig,change):
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity)
    now=1_000_000_000;snap=refs.snapshot(now,.03);contexts=dict(snap.contexts)
    planner=BodyBatchPlanner(single.geometry,p);prediction=planner.predict(contexts,now,.03)
    targets={'head':GroupTarget('position',tuple(float(x)for x in initial.position[14:16]),.17)}
    if change=='predicted_state':dict(prediction.contexts)['left'].state.position[0]+=.01
    if change=='original_state':contexts['left'].state.position[0]+=.01
    def propose():return planner.propose(contexts,targets,q,submitted_ns=now,delay_s=.03,
        deadline_ns=time.monotonic_ns()+(-1 if change=='deadline'else 500_000_000),prediction=prediction)
    if change=='deadline':assert propose()is None
    else:
        with pytest.raises(ValueError,match='matching_exact_activation_forecast_required'):propose()


@pytest.mark.parametrize('move',[False,True])
def test_stationary_target_check_includes_future_phases_and_never_renews_the_source(rig,move):
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity)
    now=1_000_000_000;target=initial.position[14:16].copy();snap=refs.snapshot(now,0.)
    assert refs.stationary_at('head',target)
    goal=target+([.1,-.1]if move else[0.,0.])
    plans=BodyBatchPlanner(single.geometry,p).propose(dict(snap.contexts),
        {'head':GroupTarget('position',tuple(float(x)for x in goal),.17)},q,
        submitted_ns=now,delay_s=0.,deadline_ns=time.monotonic_ns()+500_000_000)
    assert plans is not None
    assert refs.commit_many(plans,snap,now,{'head':now+40_000_000})
    assert refs.mode('head')=='pursuit'
    # Both curves start at rest; only one has no movement in later phases.
    assert refs.stationary_at('head',target)is(not move)
    revision=refs._revisions['head']
    refs.stationary_at('head',target)
    assert refs._revisions['head']==revision
    for i in range(21):
        refs.stationary_at('head',target)
        refs.advance(now+(i+1)*2_000_000)
    assert refs.mode('head')!='pursuit'
    assert refs.deadline('head')==now+40_000_000
    assert refs._revisions['head']==revision+1  # The original expiry causes a brake transition.


def test_an_original_head_expiry_already_covered_by_the_forecast_does_not_block_a_new_arm_plan(rig):
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    snap=refs.snapshot(now,0.);head=initial.position[14:16].copy();head[0]+=.3
    original=single.propose('head',dict(snap.contexts),head,q,.03,submitted_ns=now,delay_s=0.,
        deadline_ns=time.monotonic_ns()+200_000_000)
    assert refs.commit(original,snap,now,now+20_000_000)
    for i in range(5):refs.advance(now+(i+1)*2_000_000)
    now+=10_000_000;snap=refs.snapshot(now,.03)
    planner=BodyBatchPlanner(single.geometry,p);target=initial.position[:7].copy();target[0]+=.2
    plans=planner.propose(dict(snap.contexts),{'left':GroupTarget('position',tuple(float(v)for v in target),.17)},q,
        submitted_ns=now,delay_s=.03,deadline_ns=time.monotonic_ns()+200_000_000)
    assert plans is not None
    for i in range(15):refs.advance(now+(i+1)*2_000_000)
    now+=30_000_000
    assert refs.mode('head')=='braking'and refs.deadline('head')==1_020_000_000
    assert refs.commit_many(plans,snap,now,{'left':now+150_000_000}),refs.last_rejection
    assert refs.mode('head')=='braking'and refs.deadline('head')==1_020_000_000


@pytest.mark.parametrize('change',['key','other_future','explicit_brake'])
def test_activation_receipt_still_rejects_unannounced_dependencies_and_false_keys(rig,change):
    single,plant,p,q,initial,_=rig;refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000
    if change=='explicit_brake':
        snap=refs.snapshot(now,0.);target=initial.position[14:16].copy();target[0]+=.3
        plan=single.propose('head',dict(snap.contexts),target,q,.17,submitted_ns=now,delay_s=0.,
            deadline_ns=time.monotonic_ns()+200_000_000)
        assert refs.commit(plan,snap,now,now+200_000_000)
    planner=BodyBatchPlanner(single.geometry,p);snap=refs.snapshot(now,.03)
    goal=initial.position[:7].copy();goal[0]+=.2
    plans=planner.propose(dict(snap.contexts),{'left':GroupTarget('position',tuple(float(v)for v in goal),.17)},q,
        submitted_ns=now,delay_s=.03,deadline_ns=time.monotonic_ns()+200_000_000)
    assert plans is not None
    for i in range(15):
        if i==5 and change=='explicit_brake':refs.brake('head')
        refs.advance(now+(i+1)*2_000_000)
    now+=30_000_000
    if change=='key':plans=(replace(plans[0],activation_key='f'*64),)
    if change=='other_future':
        other=refs.snapshot(now,0.);target=initial.position[7:14].copy();target[0]-=.2
        right=single.propose('right',dict(other.contexts),target,q,.17,submitted_ns=now,delay_s=0.,
            deadline_ns=time.monotonic_ns()+200_000_000)
        assert refs.commit(right,other,now,now+150_000_000)
    before=refs.state
    assert not refs.commit_many(plans,snap,now,{'left':now+150_000_000})
    assert refs.last_rejection=='activation_reference_context'
    assert refs.mode('left')=='hold'
    assert np.array_equal(refs.state.position,before.position)


@pytest.mark.parametrize('mode',['hold','pursuit','expired','zero_budget','braking','terminal'])
@pytest.mark.parametrize('expired_attempts',[0,2])
def test_owner_prediction_lazy_prediction_and_reconstruction_keep_complete_proof_identical(rig,mode,expired_attempts,monkeypatch):
    import pickle
    import teleop_v2.body_batch as batch_module
    from teleop_v2 import body_groups as groups
    from teleop_v2.motion import JointState,MotionGenerator,BrakeTrajectory,PolynomialTrajectory,PolynomialPhase
    from teleop_v2.body_polynomial_codec import encode
    from test_body_prediction_sampling import owner_prediction
    single,plant,p,q,initial,_=rig;now=1_000_000_000
    contexts=dict(BodyReferences(initial,p,plant.model.identity).snapshot(now,.03).contexts)
    # A retargeted head and an independently continuing left arm exercise both
    # the exact target origin and the complete unchanged-peer/brake forecast.
    for name in('head','left'):
        profile=groups.GroupProfile(p,name);position=initial.position[groups.INDICES[name]].copy()
        zero=JointState.create(position)
        if mode=='hold':continue
        if mode=='braking':
            state=JointState.create(position,profile.reference_velocity*.05,profile.reference_acceleration*.05)
            path=BrakeTrajectory(state,profile);elapsed=min(.011,path.duration/3)
            context=groups.BodyReferenceContext('braking',path.sample(elapsed),elapsed,now+23_000_000,None,state)
        else:
            if mode=='terminal':
                path=PolynomialTrajectory(.025,tuple((PolynomialPhase(.025,float(x),0.,0.,0.),)for x in position))
            else:
                goal=position.copy();goal[0]+=.02
                own=groups.finite_interval(MotionGenerator(profile).propose(zero,goal).export(),.15)
                path=own.then(BrakeTrajectory(own.sample(own.duration),profile).export())
            elapsed=.019
            context=groups.BodyReferenceContext('pursuit',path.sample(elapsed),elapsed,
                now+23_000_000 if mode=='expired'else now+200_000_000,encode(path),None,
                0 if mode=='zero_budget'else 80_000_000)
        contexts[name]=context
    original=pickle.dumps(contexts,protocol=5);results=[]
    target={'head':GroupTarget('position',tuple(float(x)for x in(initial.position[14:16]+[.1,-.1])),.17)}
    lazy=batch_module._predict_executor
    for function,reconstruct in((owner_prediction,False),(lazy,False),(lazy,True)):
        monkeypatch.setattr(batch_module,'_predict_executor',function)
        planner=BodyBatchPlanner(single.geometry,p);prediction=planner.predict(contexts,now,.03)
        if reconstruct:prediction=pickle.loads(pickle.dumps(prediction,protocol=5))
        clock=_ControlledProofClock(planner,monkeypatch,expired_attempts)
        plans=planner.propose(contexts,target,q,submitted_ns=now,delay_s=.03,
            deadline_ns=now+500_000_000,prediction=prediction)
        assert plans is not None,planner.last_attempts
        assert pickle.dumps(contexts,protocol=5)==original
        assert len(plans[0].complete_body.axes)==20 and plans[0].certificate.accepted
        results.append((pickle.dumps(prediction,protocol=5),encode(plans[0].complete_body),
            plans[0].attempts,tuple((raw,deadline,pickle.dumps(replace(proof,elapsed_ns=0),protocol=5))
                for raw,deadline,proof in clock.calls)))
    assert results[0]==results[1]==results[2]
