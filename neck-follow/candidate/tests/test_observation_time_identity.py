"""Shared local acquisitions retain field coherence, expiry and replay fences."""
from dataclasses import replace

import pytest

from teleop_v2.domain import FEEDBACK_MAX_AGE_NS, Observation, SourceTime, Supervisor


NOW = 1_000_000_000


def supervisor():
    return Supervisor(robot_id="component", config_hash="config", model_hash="model",
        source_clock_epoch="plant", plant_clock_epoch="plant", resolve_capture=lambda _:None)


def acquisition(sequence, times):
    return Observation("left",sequence,times,(0.,)*7,(0.,)*7,(0.,)*7)


@pytest.mark.parametrize("shared", (False, True))
def test_original_field_time_cannot_be_renewed_by_new_sequence_or_clock_interval(shared):
    s = supervisor()
    source = SourceTime("plant",NOW,NOW,NOW+1_000_000_000, NOW)
    assert s.observe(acquisition(1,(source,)*3),NOW)
    newer = replace(source,earliest_ns=NOW+1,latest_ns=NOW+1)
    times = (newer,)*3 if shared else (newer,replace(newer),replace(newer))
    assert not s.observe(acquisition(2,times),NOW+1)
    assert s.channels["left"].reason == "invalid_observation"


@pytest.mark.parametrize("field", (0,1,2))
def test_one_incoherent_field_prevents_other_shared_fields_from_masking_it(field):
    s = supervisor()
    source = SourceTime("plant",NOW,NOW,NOW+1_000_000_000)
    times = [source]*3
    times[field] = replace(source,clock_epoch="other")
    assert not s.observe(acquisition(1,tuple(times)),NOW)
    assert s.channels["left"].observation is None


def test_shared_acquisition_age_and_mapping_proof_still_expire_without_new_samples():
    s = supervisor()
    source = SourceTime("plant",NOW,NOW,NOW+FEEDBACK_MAX_AGE_NS+2)
    assert s.observe(acquisition(1,(source,)*3),NOW)
    assert s._feedback_reason("left",NOW+FEEDBACK_MAX_AGE_NS) is None
    assert s._feedback_reason("left",NOW+FEEDBACK_MAX_AGE_NS+1) == "feedback_stale"
    assert s._feedback_reason("left",NOW+FEEDBACK_MAX_AGE_NS+3) == "feedback_clock"


def test_source_time_subclass_retains_generic_per_field_validation():
    calls = []
    class CountedSource(SourceTime):
        def valid(self, now_ns, epoch):
            calls.append((now_ns,epoch))
            return len(calls) < 3 and super().valid(now_ns,epoch)
    source = CountedSource("plant",NOW,NOW,NOW+1_000_000_000)
    s = supervisor()
    assert not s.observe(acquisition(1,(source,)*3),NOW)
    assert len(calls) == 3


@pytest.mark.parametrize("value", (float("nan"),float("inf"),float("-inf")))
def test_observation_conversion_keeps_nonfinite_rejection(value):
    source = SourceTime("plant",NOW,NOW,NOW+1_000_000_000)
    with pytest.raises(ValueError,match="observed fields must be finite"):
        Observation("left",1,(source,)*3,(value,),(0.,),(0.,))
