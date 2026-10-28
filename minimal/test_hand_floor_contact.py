"""Intentional-contact pair scope is shared by IK, monitor and strict park."""
from pathlib import Path
from types import SimpleNamespace
import json
import numpy as np
import pytest
from runtime import configuration
from collision import ModeledCollision
from collision_monitor import geometry_factory
from teleop_v2.contact_policy import hand_floor_enabled,retained_collision_pairs,HAND_FLOOR_POLICY,HAND_BODIES
from teleop_v2.ik_targets import ArmTargetCollision

@pytest.fixture(scope='module')
def contact():
    p=Path(__file__).resolve().parent
    cfg=configuration(p.parent/'neck-follow/candidate');plant=cfg.plant()
    q=np.array(json.loads((p/'fixtures/hand-floor-contact-v1.json').read_text())['qpos'])
    return cfg,plant,q


def test_only_named_hand_floor_pairs_are_exempt(contact):
    cfg,p,q=contact;m=p.model.mj;floor=m.geom('floor').id
    hands=[m.body(n).id for n in HAND_BODIES]
    forearms=[m.body(n).id for n in ('left_forearm_link_1','right_forearm_link_1')]
    base=m.body('base_link').id
    geom=lambda b:int(np.flatnonzero((m.geom_bodyid==b)&(m.geom_group==3))[0])
    lh,rh=map(geom,hands);lf,rf=map(geom,forearms);bg=geom(base)
    a=np.array([floor,rh,floor,rf,floor,lh,lf]);b=np.array([lh,floor,lf,floor,bg,rh,lh])
    assert retained_collision_pairs(m,a,b,allow_hand_floor_contact=True).tolist()==[False,False,True,True,True,True,True]
    assert retained_collision_pairs(m,a,b,allow_hand_floor_contact=False).all()
    assert hand_floor_enabled(cfg)


def test_recorded_hand_touch_is_allowed_without_changing_contact_physics(contact):
    cfg,p,q=contact;m=p.model;before=(m.mj.geom_contype.copy(),m.mj.geom_conaffinity.copy())
    strict=ModeledCollision(m,p.body_qids)
    ordinary=ModeledCollision(m,p.body_qids,allow_hand_floor_contact=True)
    assert not strict.check(q).accepted
    assert ordinary.check(q).accepted
    assert not ordinary.check_park_hand_floor(q).accepted
    assert ordinary.park_floor_pairs==strict.park_floor_pairs
    assert not ordinary.park_floor_height(q,p.park_position)['accepted']
    assert np.array_equal(before[0],m.mj.geom_contype)and np.array_equal(before[1],m.mj.geom_conaffinity)
    strict_pairs=set(zip(strict.first,strict.second));ordinary_pairs=set(zip(ordinary.first,ordinary.second));floor=m.mj.geom('floor').id
    removed=strict_pairs-ordinary_pairs
    assert removed
    assert all(floor in pair for pair in removed)
    assert all(m.mj.body(int(m.mj.geom_bodyid[b if a==floor else a])).name in HAND_BODIES for a,b in removed)
    assert ordinary_pairs<=strict_pairs


def test_ik_endpoint_uses_identical_contact_exception(contact):
    cfg,p,q=contact;positions=q[p.model.qpos_ids]
    assert not ArmTargetCollision(p.model)(q,positions)
    assert ArmTargetCollision(p.model,allow_hand_floor_contact=True)(q,positions)


def test_measured_worker_uses_selected_contact_policy(contact):
    cfg,p,q=contact
    check=geometry_factory(cfg,p.model.identity)
    v=check(dict(identity='contact:1',monitor_epoch='contact',snapshot=dict(revision=1,sample_ns=1,simulation_s=.002),
        model_identity=p.model.identity,configuration_identity=cfg.identity,qpos=q))
    assert v['result']['accepted']and v['first_failure']is None


def test_body_floor_contact_is_still_rejected(contact):
    _,p,q=contact;q=q.copy();q[2]-=.1
    assert not ModeledCollision(p.model,p.body_qids,allow_hand_floor_contact=True).check(q).accepted


def test_unknown_contact_policy_is_rejected():
    assert not hand_floor_enabled(SimpleNamespace())
    assert hand_floor_enabled(SimpleNamespace(hand_floor_contact_policy=HAND_FLOOR_POLICY))
    with pytest.raises(ValueError,match='explicit_hand_floor'):hand_floor_enabled(SimpleNamespace(hand_floor_contact_policy='all_contacts'))
