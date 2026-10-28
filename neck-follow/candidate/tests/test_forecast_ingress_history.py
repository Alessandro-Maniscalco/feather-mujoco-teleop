"""A forecast reference stop is not a physical-input history boundary."""
from test_ingress_history import setup
from teleop_v2.ingress_history import qualified_history
from teleop_v2.history_codec import encode_history,estimate_packed

def test_ingress_keeps_genuine_pre_forecast_samples_without_granting_an_intent():
    r,proof,newest,event,_=setup()
    state=r.s.channels['left']
    state.reason='forecast_reference_boundary'
    state.brake_started_ns=newest.source.earliest_ns-1
    before=(state.latest,state.last_sequence,len(r.s.events))
    result=qualified_history(event,newest,proof,r.now,r.s)
    assert len(result.snapshot())==len(event['original_pose_history'])==4
    assert estimate_packed(encode_history(result.snapshot()),newest,r.now).reason=='regression'
    assert (state.latest,state.last_sequence,len(r.s.events))==before
