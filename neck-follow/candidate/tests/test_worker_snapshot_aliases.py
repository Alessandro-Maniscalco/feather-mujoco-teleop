"""Repeated numerical graphs preserve every original snapshot bound."""
import pickle
import numpy as np
import pytest
from teleop_v2.workers import Job,_snapshot,_visit_snapshot
from teleop_v2.motion import JointState


def test_shared_dataclass_graph_has_identical_snapshot_bytes_and_expanded_budget():
    shared=Job('inner',1,[1.,2.,3.])
    a=[shared,shared]
    b=[Job('inner',1,[1.,2.,3.]),Job('inner',1,[1.,2.,3.])]
    for graph in (a,b):
        assert _snapshot(graph)==pickle.dumps(graph,protocol=5)
    budgets=[]
    for graph in (a,b):
        budget=[10000,10000]
        _visit_snapshot(graph,{Job},budget)
        budgets.append(budget)
    assert budgets[0]==budgets[1]
    for i in (0,1):
        budget=[10000,10000];budget[i]=10000-budgets[0][i]-1
        with pytest.raises(ValueError,match='worker_.*limit'):
            _visit_snapshot(a,{Job},budget)


def test_shared_graph_still_obeys_depth_on_its_deeper_occurrence():
    shared=Job('inner',1,[0])
    deep=shared
    for _ in range(30):deep=[deep]
    with pytest.raises(ValueError,match='worker_structure_limit'):
        _snapshot([shared,deep])


def test_snapshot_memo_does_not_outlive_call_or_hide_mutation_nonfinite_or_cycle():
    state=JointState.create([0.])
    first=_snapshot([state,state])
    state.position.flags.writeable=True;state.position[0]=float('nan')
    with pytest.raises(ValueError,match='worker_array_limit'):_snapshot([state,state])
    assert pickle.loads(first)[0].position[0]==0.
    job=Job('cycle',1,[])
    job.payload.append(job)
    with pytest.raises(ValueError,match='worker_structure_limit'):_snapshot(job)
