from types import SimpleNamespace
import pytest
from feather_teleop_ajux.freshness import FreshnessContract


def fixture():
    now=[100.]
    guard=FreshnessContract(lambda:now[0])
    reply=guard.exchange(dict(epoch='test-epoch',t1=10.))
    # Reply reaches operator at c=10.050, then a pose is sampled c=10.060.
    msg=SimpleNamespace(client_epoch='test-epoch',clock_sync_id=reply['id'],
                        clock_receive_s=10.050,sample_time_s=10.060)
    now[0]=100.100
    return guard,msg,now


def test_asymmetric_network_uses_upper_bound_not_half_rtt():
    guard,msg,_=fixture()
    assert .090<=guard.validate(msg)<.091


def test_old_command_cannot_be_renewed_by_recent_arrival():
    guard,msg,now=fixture();now[0]+=.3
    with pytest.raises(ValueError,match='expired'):guard.validate(msg)


@pytest.mark.parametrize('field,value',[
    ('client_epoch','another-epoch'),('clock_sync_id','unknown'),
    ('clock_receive_s',9.),('sample_time_s',float('nan')),('sample_time_s',1000.)])
def test_epoch_proof_and_future_source_rejected(field,value):
    guard,msg,_=fixture();setattr(msg,field,value)
    with pytest.raises(ValueError):guard.validate(msg)


def test_reusable_exchange_does_not_require_a_350ms_round_trip_lease():
    guard,msg,now=fixture();now[0]+=3;msg.sample_time_s+=3
    assert guard.validate(msg)<.1
    now[0]+=10;msg.sample_time_s+=10
    with pytest.raises(ValueError,match='exchange expired'):guard.validate(msg)


def test_retained_valid_clock_proof_avoids_congestion_induced_false_expiry():
    now=[100.];guard=FreshnessContract(lambda:now[0])
    normal=guard.exchange(dict(epoch='operator',t1=10.))
    now[0]=103.1;congested=guard.exchange(dict(epoch='operator',t1=13.))
    now[0]=103.4
    def message(identity,received):return SimpleNamespace(client_epoch='operator',clock_sync_id=identity,
        clock_receive_s=received,sample_time_s=13.35)
    with pytest.raises(ValueError,match='expired'):
        guard.validate(message(congested['id'],13.337))
    assert .16<=guard.validate(message(normal['id'],10.11))<.162
