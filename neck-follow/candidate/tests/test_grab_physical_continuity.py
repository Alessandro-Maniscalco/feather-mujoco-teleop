"""Fresh unchanged physical samples must survive their own grab ACK latency."""
from dataclasses import replace
import pytest
from teleop_v2.domain import MS
from test_actions import ActionRig


def acquired():
    r=ActionRig();r.dispatcher.physical_continuity_policy='same_grab_edge_v2'
    action=r.wire_grab();assert r.send(action).accepted
    return r,action.stamp


def old_sample(r,stamp,kind,*,source=None):
    edge=r.states[(kind,'left')]
    action=r.action(kind,'left',pressed=True,edge_generation=edge[1],edge_source_ns=edge[2])
    return replace(action,stamp=stamp,source_time_ns=r.now if source is None else source)


def test_delayed_grab_ack_with_70ms_transit_keeps_physical_continuity_but_grants_no_goal():
    r,old=acquired();start=r.now;generation=r.s.channels['left'].generation
    revision=r.s.coupled_revision
    for elapsed in (90,150,210,270):
        r.refresh(start+elapsed*MS)
        for kind in ('focus','neutral'):assert r.state(kind,True).accepted
        assert r.state('tracking',True,'right').accepted
        for kind in ('tracking','grip'):
            ack=r.send(old_sample(r,old,kind,source=r.now-70*MS))
            assert ack.accepted and ack.reason=='physical_continuity'
            assert r.dispatcher._leases[kind+':left'].source.original==r.now-70*MS
        assert r.s.channels['left'].grabbed and r.s.channels['left'].generation==generation
        assert r.s.channels['left'].latest is None and r.s.coupled_revision==revision


@pytest.mark.parametrize('kind',('tracking','grip'))
@pytest.mark.parametrize('fault',('stop','release','tracking_loss','expired','future','wrong_generation',
    'config','model','scene','calibration','new_edge','wrong_edge_time','replayed','no_fence','default_policy'))
def test_old_grab_state_cannot_create_or_revive_permission(kind,fault):
    r,stamp=acquired();r.refresh();action=old_sample(r,stamp,kind)
    if fault=='stop':r.s.stop('s','operator',r.s.session_epoch,r.now)
    elif fault=='release':r.s.grip('left',False,'operator',r.s.session_epoch,r.now)
    elif fault=='tracking_loss':r.s.set_tracking('left',False,r.now)
    elif fault=='expired':action=replace(action,source_time_ns=r.now-200*MS,edge_source_ns=r.now-200*MS)
    elif fault=='future':action=replace(action,source_time_ns=r.now+1)
    elif fault=='wrong_generation':action=replace(action,stamp=replace(stamp,grab_generation=stamp.grab_generation-1))
    elif fault in ('config','model','scene','calibration'):
        key={'config':'config_hash','model':'model_hash','scene':'scene_revision','calibration':'calibration_revision'}[fault]
        action=replace(action,stamp=replace(stamp,**{key:'wrong' if fault in ('config','model') else 99}))
    elif fault=='new_edge':action=replace(action,edge_generation=action.edge_generation+1,edge_source_ns=r.now)
    elif fault=='wrong_edge_time':action=replace(action,edge_source_ns=action.edge_source_ns+1)
    elif fault=='replayed':action=replace(action,sequence=1,source_time_ns=r.now-1)
    elif fault=='no_fence':r.dispatcher._physical_grab_fences={}
    elif fault=='default_policy':r.dispatcher.physical_continuity_policy='strict_generation_v1'
    before=(r.s.channels['left'].latest,r.s.channels['left'].generation,r.s.coupled_revision)
    ack=r.send(action)
    assert ack is not None and not ack.accepted
    assert (r.s.channels['left'].latest,r.s.channels['left'].generation,r.s.coupled_revision)==before


def test_old_physical_state_cannot_replace_the_current_generation_for_a_goal():
    r,stamp=acquired();r.refresh()
    assert r.send(old_sample(r,stamp,'tracking')).accepted
    from test_domain import Intent,POSE,SourceTime
    source=SourceTime('xr',r.now,r.now,r.now+MS,r.now)
    intent=Intent('left','operator',stamp,99,source,POSE,r.frame,'sim')
    assert not r.s.submit_intent(intent,r.now)
    assert r.s.channels['left'].latest is None


def test_expired_physical_lease_cannot_be_revived_by_fresh_old_grab_samples():
    r,stamp=acquired();r.refresh(r.now+201*MS)
    for kind in ('tracking','grip'):
        assert not r.send(old_sample(r,stamp,kind)).accepted
    assert not r.s.channels['left'].grabbed and r.s.channels['left'].latest is None


def test_dispatcher_and_profile_reject_unknown_physical_continuity_policy(tmp_path):
    import json
    from teleop_v2.actions import ActionDispatcher
    from teleop_v2.model import SimulationProfile
    r=ActionRig()
    with pytest.raises(ValueError):ActionDispatcher(r.s,select=lambda *a:None,physical_continuity_policy='typo')
    raw=dict(SimulationProfile.load().raw,physical_state_continuity_policy='same_grab_edge_v2')
    p=tmp_path/'profile.json';p.write_text(json.dumps(raw));SimulationProfile.load(p)
    raw['physical_state_continuity_policy']='typo';p.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(p)
