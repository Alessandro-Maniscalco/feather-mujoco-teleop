"""Native fresh proof versus registered reuse and independent binding faults."""
from pathlib import Path
from dataclasses import replace
import json,time
import numpy as np
import pytest
from teleop_v2.model import PROJECT,SimulationProfile,RobotModel
from teleop_v2.planner import CollisionValidator
from teleop_v2 import neck_preflight as artifact


@pytest.fixture(scope='module')
def proved(record_testsuite_property):
    profile=PROJECT/'profiles/normal-teleop-zed-floor-hb50-paced-disk-smt-prospective.json'
    model=RobotModel(profile=SimulationProfile.load(profile));g=CollisionValidator(model).neck_geometry
    initial=np.asarray(json.loads((PROJECT.parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos'])
    context=artifact.context(g,initial,'d'*64);start=time.monotonic_ns()
    # Component proof/reuse parity has no wall-performance claim. The real
    # proof keeps its 262143-cell bound; runtime startup/deadlines are separate.
    envelope=g.prepare_static_envelope(initial,None);elapsed=time.monotonic_ns()-start
    record_testsuite_property('neck_static_fresh_proof',json.dumps(dict(envelope=envelope,elapsed_ns=elapsed),sort_keys=True))
    assert envelope['accepted'],envelope
    assert envelope['partition']==dict(cells=160081,leaves=80041,exhausted=False),envelope
    assert envelope['queries']==170022 and envelope['margin_m']>0,envelope
    assert artifact.context(g,initial,'d'*64)==context
    assert g.max_spatial_cells==4095 and g.deadline_ns is None
    g.static_envelope=None
    value=dict(schema='qualified-static-neck-artifact-v1',context=context,envelope=envelope,fresh_proof_elapsed_ns=elapsed)
    return g,initial,value


@pytest.fixture
def registered(tmp_path,monkeypatch,proved):
    g,initial,value=proved;g.static_envelope=None
    data=artifact.canonical(value)+b'\n';sha=artifact.digest(data);path=tmp_path/(sha+'.json');path.write_bytes(data)
    registry=tmp_path/'registry.json';registry.write_bytes(artifact.canonical(dict(schema='qualified-static-neck-registry-v1',artifacts={artifact.digest(artifact.canonical(g.full_model.profile.raw)):dict(model=g.full_model.identity,name=path.name,sha256=sha)})))
    monkeypatch.setattr(artifact,'REGISTRY',registry);monkeypatch.setattr(artifact,'ARTIFACTS',tmp_path)
    ref=artifact.StaticNeckReference(g.full_model.identity,sha,artifact.file_digest(registry),'d'*64)
    yield g,initial,ref,path
    g.static_envelope=None


def test_registered_reuse_keeps_exact_native_origin_box_margin_and_counts(registered,proved):
    g,initial,ref,path=registered;result=artifact.load(g,initial,ref);fresh=proved[2]['envelope']
    assert all(result[k]==v for k,v in fresh.items())and result['reused_qualified_static_proof']
    assert g.static_envelope[0].tobytes()==initial.tobytes()and not g.static_envelope[0].flags.writeable


@pytest.mark.parametrize('defect',['origin','dependencies','source','model','geometry','registry','artifact','missing'])
def test_every_changed_binding_rejects_before_envelope_adoption(registered,monkeypatch,defect):
    g,initial,ref,path=registered;initial=initial.copy();old=None
    if defect=='origin':initial[0]+=.001
    elif defect=='dependencies':ref=replace(ref,installed_dependency_key='e'*64)
    elif defect=='source':monkeypatch.setattr(artifact,'proof_code_key',lambda:'e'*64)
    elif defect=='model':
        old=g.full_model.mj.body_mass[1];g.full_model.mj.body_mass[1]+=.001
    elif defect=='geometry':
        old=g.clearances[0];g.clearances[0]+=.001
    elif defect=='registry':ref=replace(ref,registry_sha256='e'*64)
    elif defect=='artifact':path.write_bytes(path.read_bytes().replace(b'"accepted":true',b'"accepted":false'))
    elif defect=='missing':path.unlink()
    try:
        with pytest.raises((ValueError,OSError)):artifact.load(g,initial,ref)
        assert g.static_envelope is None
    finally:
        if defect=='model':g.full_model.mj.body_mass[1]=old
        if defect=='geometry':g.clearances[0]=old


@pytest.mark.parametrize('expired',[True,False],ids=['expired','short_real_deadline'])
def test_actual_deadline_refuses_incomplete_static_proof(proved,record_testsuite_property,monkeypatch,expired):
    g,initial,_=proved;g.static_envelope=None
    # A real distance call followed by one bounded stall crosses the real clock
    # deadline. No mocked acceptance or synthetic clock supplies the refusal.
    if not expired:
        import mujoco
        distance=mujoco.mj_geomDistance;calls=[]
        def stalled_distance(*args):
            result=distance(*args)
            if not calls:
                calls.append(True);time.sleep(.03)
            return result
        monkeypatch.setattr(mujoco,'mj_geomDistance',stalled_distance)
    started=time.monotonic_ns();deadline=started-1 if expired else started+20_000_000
    envelope=g.prepare_static_envelope(initial,deadline)
    record_testsuite_property('neck_static_deadline_'+str(expired),json.dumps(envelope,sort_keys=True))
    assert envelope['accepted']is False and envelope['partition']['exhausted'],envelope
    assert envelope['margin_m']is None and g.static_envelope is None,envelope
    assert time.monotonic_ns()>=deadline
    if expired:
        assert envelope['partition']==dict(cells=0,leaves=0,exhausted=True)and envelope['queries']==0,envelope
    else:
        assert calls and 0<envelope['partition']['cells']<160081 and 0<envelope['queries']<170022,envelope
    assert g.max_spatial_cells==4095 and g.deadline_ns is None


def test_cell_exhaustion_refuses_incomplete_static_box(proved,record_testsuite_property):
    g,initial,_=proved;g.static_envelope=None
    old_limit,old_deadline=g.max_spatial_cells,g.deadline_ns
    try:
        g.max_spatial_cells=1;g.deadline_ns=None
        clear,margin,queries=g.clearance(initial,g.policy.centre,g.policy.radius)
        receipt=dict(accepted=clear,margin_m=None if not np.isfinite(margin)else margin,queries=queries,partition=g.last_partition)
        record_testsuite_property('neck_static_cell_exhaustion',json.dumps(receipt,sort_keys=True))
        assert clear is False and receipt['partition']==dict(cells=1,leaves=0,exhausted=True),receipt
        assert queries>0 and g.static_envelope is None,receipt
    finally:g.max_spatial_cells,g.deadline_ns=old_limit,old_deadline


def test_impossible_geometric_clearance_refuses_without_adoption(proved,record_testsuite_property):
    g,initial,_=proved;g.static_envelope=None;clearances=g.clearances.copy()
    try:
        # Change actual distance requirements; keep the genuine geometry query.
        g.clearances+=1.
        envelope=g.prepare_static_envelope(initial,None)
        record_testsuite_property('neck_static_geometry_refusal',json.dumps(envelope,sort_keys=True))
        assert envelope['accepted']is False and envelope['margin_m']<0,envelope
        assert not envelope['partition']['exhausted']and envelope['partition']['point_margin_m']<0,envelope
        assert envelope['queries']>0 and g.static_envelope is None,envelope
        assert g.max_spatial_cells==4095 and g.deadline_ns is None
    finally:g.clearances[:]=clearances


def test_reuse_stays_inside_proved_neck_box_and_original_scene(registered):
    g,initial,ref,_=registered;fresh=artifact.load(g,initial,ref)
    clear,margin,queries=g.clearance(initial,g.policy.centre,g.policy.radius)
    assert clear and margin==fresh['margin_m']and queries==0
    assert g.last_partition['reused_global_static_envelope']
    for q,centre,radius in [(initial,g.policy.centre,g.policy.radius+1e-6),
                            (np.r_[initial[:2],initial[2]+.001,initial[3:]],g.policy.centre,g.policy.radius)]:
        clear,margin,queries=g.clearance(q,centre,radius)
        assert clear is False and not np.isfinite(margin)and queries==0
        assert g.last_partition['global_envelope_scope']is False
