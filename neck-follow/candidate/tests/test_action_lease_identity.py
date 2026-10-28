"""Broad lease identity comparison never caches permission or source freshness."""
from dataclasses import dataclass,replace

import pytest

from teleop_v2.domain import GenerationStamp,MS,SourceTime
from test_actions import ActionRig


@pytest.mark.parametrize("stream",("tracking:left","tracking:right","focus:global","neutral:global"))
@pytest.mark.parametrize("field",("session_epoch","stop_generation","config_hash","model_hash","scene_revision","calibration_revision","grab_generation"))
def test_accepted_physical_lease_ignores_only_grab_generation(stream,field):
    r=ActionRig();cursor=r.dispatcher._leases[stream]
    assert r.dispatcher._fresh_state(stream,True,r.now)
    prior=getattr(cursor.stamp,field)
    changed=prior+1 if isinstance(prior,int) else prior+"-retired"
    r.dispatcher._leases[stream]=replace(cursor,stamp=replace(cursor.stamp,**{field:changed}))
    assert r.dispatcher._fresh_state(stream,True,r.now) is (field=="grab_generation")
    assert not r.dispatcher._fresh_state(stream,False,r.now)


@pytest.mark.parametrize("fault,expected",(("199ms",True),("200ms",False),("future",False),
    ("proof_at_now",True),("proof_expired",False),("clock_epoch",False)))
def test_matching_lease_identity_still_checks_original_clock_interval_and_proof(fault,expected):
    r=ActionRig();cursor=r.dispatcher._leases["focus:global"]
    original=r.now-(200 if fault=="200ms" else 199)*MS
    latest=r.now+1 if fault=="future" else original
    expiry=r.now-1 if fault=="proof_expired" else r.now if fault=="proof_at_now" else r.now+1000*MS
    source=SourceTime("retired-clock" if fault=="clock_epoch" else "xr",original,latest,expiry,original)
    r.dispatcher._leases["focus:global"]=replace(cursor,source=source)
    assert r.dispatcher._fresh_state("focus:global",True,r.now) is expected


def test_lease_from_previous_revision_needs_new_authenticated_sample():
    r=ActionRig()
    assert r.dispatcher._fresh_state("focus:global",True,r.now)
    r.s.revise(r.now,config_hash="replacement-config")
    assert not r.dispatcher._fresh_state("focus:global",True,r.now)
    r.refresh()
    assert r.state("focus",True).accepted
    assert r.dispatcher._fresh_state("focus:global",True,r.now)


def test_private_lease_cannot_substitute_a_generation_stamp_subclass():
    @dataclass(frozen=True)
    class DerivedStamp(GenerationStamp):
        pass
    r=ActionRig();cursor=r.dispatcher._leases["focus:global"]
    derived=DerivedStamp(**cursor.stamp.__dict__)
    assert derived!=cursor.stamp  # Existing dataclass equality class fence.
    r.dispatcher._leases["focus:global"]=replace(cursor,stamp=derived)
    assert not r.dispatcher._fresh_state("focus:global",True,r.now)
