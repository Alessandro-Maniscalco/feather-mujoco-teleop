"""Actual bounded worker boundary for new body contexts and numerical results."""
from types import SimpleNamespace
from dataclasses import replace
import hashlib,pickle,time
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_batch import GroupTarget
from teleop_v2.body_planning import planning_factory
from teleop_v2.workers import Job,Result,LatestWorker,_snapshot
from test_body_runtime import configuration,inputs


def payload(runtime,now,deadline):
    refs=runtime.body.snapshot(now,.03);wheels=runtime.wheels.snapshot(now,.03)
    return dict(targets={'head':GroupTarget('position',(0.,1.),.17),
            'torso':GroupTarget('velocity',(.01,),.17),
            'steering':GroupTarget('position',(.1,-.1,.1),.17)},
        references=dict(refs.contexts),wheel_snapshot=wheels,qpos=runtime.last_observation.qpos,
        submitted_ns=now,delay_s=.03,deadline_ns=deadline,wheel_velocity=(1.,1.,1.),wheel_ordinary_s=.17)


def test_the_exact_complete_body_input_graph_is_admitted_by_the_owned_worker_codec(configuration):
    with BodyRuntime(configuration,workers=False)as runtime:
        now=time.monotonic_ns();job=Job('body-handoff',now+300_000_000,payload(runtime,now,now+300_000_000))
        frozen=pickle.loads(_snapshot(job))
        assert type(frozen)is Job and frozen.identity==job.identity
        assert frozen.payload['targets']==job.payload['targets']
        assert frozen.payload['references']['head'].mode=='hold'


@pytest.mark.parametrize('proportional',[False,True])
def test_real_body_process_returns_a_bounded_shared_proof_and_wheel_plan(configuration,proportional):
    if proportional:
        from teleop_v2.model import PROJECT
        path=PROJECT/'profiles/body-dynamics-proportional-wheels-prospective.json'
        configuration=replace(configuration,files=(*configuration.files[:2],(str(path),hashlib.sha256(path.read_bytes()).hexdigest())))
    with BodyRuntime(configuration,workers=False)as runtime:
        worker=LatestWorker(planning_factory,configuration,'body',name='test-complete-body-handoff')
        try:
            assert worker.ready.wait(12)
            assert worker.health.value==1,worker.initialization_error.value
            now=time.monotonic_ns();deadline=now+300_000_000
            request=payload(runtime,now,deadline);request['wheel_velocity']=(1.,-1.,.5)
            assert worker.submit(Job('actual-body-handoff',deadline,request))
            limit=time.monotonic()+1;result=None
            while result is None and time.monotonic()<limit:
                result=worker.poll()
                if result is None:time.sleep(.001)
            assert type(result)is Result and result.error is None
            assert result.payload['accepted'],result.payload
            plans=result.payload['plans']
            assert tuple(p.group for p in plans)==('head','torso','steering')
            assert all(p.complete_body is plans[0].complete_body for p in plans)
            assert result.payload['wheels']is not None and len(_snapshot(result))<1_048_576
        finally:
            cleanup=worker.close()
        assert cleanup['exit_code']==0 and not cleanup['forced']
        assert cleanup['dropped']==cleanup['output_drops']==0


def test_an_exact_allowed_dataclass_with_a_shadow_pickle_reducer_is_rejected_without_executing_it():
    target=GroupTarget('position',(0.,1.),.1);calls=[]
    def reducer():calls.append('ran');return(str,('bad',))
    object.__setattr__(target,'__reduce__',reducer)
    with pytest.raises(ValueError):_snapshot(Job('shadow',10,{'target':target}))
    assert calls==[]
