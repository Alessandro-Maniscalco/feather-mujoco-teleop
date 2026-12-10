import asyncio
import time
from types import SimpleNamespace
from feather_teleop_ajux.control_receiver import ControlReceiver
from feather_teleop_ajux.calibration import HandCalibration
from feather_teleop_ajux.generated.control_pb2 import ControlMessage

class Gateway:
    def __init__(self): self.applied=[]; self.stops=0
    def apply_control(self,m): self.applied.append(m)
    def safe_stop(self): self.stops+=1

def receiver(g):return ControlReceiver(g,HandCalibration(),50,'test-room')
def packet(seq=1,identity='operator',**kwargs):
    msg=ControlMessage(session_id='test-room',seq=seq,timestamp_ns=time.time_ns(),control_enabled=True)
    for name,value in kwargs.items():setattr(msg,name,value)
    return SimpleNamespace(topic='robot.control',participant=SimpleNamespace(identity=identity),data=msg.SerializeToString())

def test_sender_session_sequence_and_timestamp():
    g=Gateway();r=receiver(g)
    r.on_data_received(packet(identity='intruder'))
    r.on_data_received(packet(session_id='other'))
    r.on_data_received(packet(timestamp_ns=time.time_ns()+10_000_000_000))
    r.on_data_received(packet(timestamp_ns=time.time_ns()-10_000_000_000))
    assert not g.applied
    r.on_data_received(packet());r.on_data_received(packet());assert len(g.applied)==1

def test_ingress_distinguishes_arrival_from_generation_and_freshness_rejection():
    g=Gateway();g.simulation_only=True;g.get_state=lambda:SimpleNamespace(control_active=False)
    g.action_ack=lambda:0;g.set_source_deadline=lambda *_:None
    r=receiver(g);r.freshness.validate=lambda _: .01
    r.on_data_received(packet(protocol_version=2,control_generation=3))
    assert r.ingress['pose_arrived']==1 and r.ingress['generation_mismatch']==1 and not g.applied
    def expired(_):raise ValueError('expired')
    r.freshness.validate=expired
    r.on_data_received(packet(seq=2,protocol_version=2))
    assert r.ingress['freshness_rejected']==1 and not g.applied

def test_nonfinite_or_out_of_range_torso_axis_cannot_renew_control():
    g=Gateway();g.simulation_only=True;g.get_state=lambda:SimpleNamespace(control_active=False)
    g.action_ack=lambda:0;g.set_source_deadline=lambda *_:None
    r=receiver(g);r.freshness.validate=lambda _: .01
    for i,axis in enumerate((float('nan'),float('inf'),1.1,-1.1)):
        r.on_data_received(packet(seq=i+1,protocol_version=2,torso_lift_axis=axis))
    assert not g.applied and r.context.last_valid_seq==-1
    assert r.ingress['invalid_axis_or_scale']==4

def test_watchdog_survives_timeouts_and_stops_active_control():
    async def check():
        g=Gateway();r=receiver(g);stop=asyncio.Event()
        r.on_data_received(packet())
        task=asyncio.create_task(r.watchdog(stop))
        await asyncio.sleep(.12)
        assert not task.done() and g.stops==1 and not r.context.control_active
        r.on_data_received(packet(seq=2));await asyncio.sleep(.12)
        assert g.stops==2 and not task.done()
        stop.set();await task
    asyncio.run(check())

def test_simulation_receives_calibration_while_disabled():
    g=Gateway();g.simulation_only=True;g.get_state=lambda:SimpleNamespace(control_active=False)
    r=receiver(g);r.on_data_received(packet(control_enabled=False,action='calibrate'))
    assert len(g.applied)==1 and g.applied[0].action=='calibrate'

def test_operator_reconnect_resets_sequence_and_rejects_previous_sid():
    g=Gateway();r=receiver(g)
    r.bind_operator(SimpleNamespace(sid='first'))
    first=packet(seq=40);first.participant.sid='first';r.on_data_received(first)
    r.bind_operator(SimpleNamespace(sid='second'))
    r.on_data_received(first)
    second=packet(seq=1);second.participant.sid='second';r.on_data_received(second)
    assert len(g.applied)==2 and r.context.last_valid_seq==1
    before=g.stops;r.bind_operator(SimpleNamespace(sid='second'));r.disconnect_operator(SimpleNamespace(sid='first'))
    assert g.stops==before

def test_simulation_clock_skew_defers_to_robot_lease_guard():
    g=Gateway();g.simulation_only=True;g.get_state=lambda:SimpleNamespace(control_active=False)
    r=receiver(g);r.on_data_received(packet(timestamp_ns=time.time_ns()+5_000_000_000,control_enabled=False))
    assert len(g.applied)==1


def test_modern_stop_action_survives_newer_pose_and_old_generation_cannot_resume():
    g=Gateway();g.simulation_only=True;g.get_state=lambda:SimpleNamespace(control_active=False)
    g.ack=0;g.action_ack=lambda:g.ack;g.deadlines={}
    g.set_source_deadline=lambda seq,deadline:g.deadlines.update({seq:deadline})
    r=receiver(g);sent=time.monotonic()
    proof=r.freshness.exchange(dict(epoch='epoch-test',t1=sent));received=time.monotonic()
    def modern(seq,action='',action_id=0,generation=0):
        value=packet(seq,protocol_version=2,client_epoch='epoch-test',clock_sync_id=proof['id'],
            clock_receive_s=received,sample_time_s=time.monotonic(),feedback_speed_scale=1.,
            action=action,action_id=action_id,control_generation=generation)
        value.topic='robot.action' if action else 'robot.control';return value
    r.on_data_received(modern(10))
    r.on_data_received(modern(9,'stop',1,1))
    assert [m.seq for m in g.applied]==[10,9]
    assert g.applied[-1].action=='stop'
    r.on_data_received(modern(11,generation=0));assert len(g.applied)==2
    g.ack=1;r.on_data_received(modern(12,'stop',1,1));assert len(g.applied)==2
    r.on_data_received(modern(13,generation=1));assert len(g.applied)==3


def test_modern_expired_pose_cannot_renew_watchdog_or_expiry():
    g=Gateway();g.simulation_only=True;g.get_state=lambda:SimpleNamespace(control_active=False)
    g.action_ack=lambda:0;g.set_source_deadline=lambda *_:None
    r=receiver(g);sent=time.monotonic()-1
    proof=r.freshness.exchange(dict(epoch='epoch-test',t1=sent))
    value=packet(1,protocol_version=2,client_epoch='epoch-test',clock_sync_id=proof['id'],
        clock_receive_s=sent+.1,sample_time_s=sent+.2,feedback_speed_scale=1.)
    # An impossible receipt/sample combination cannot make an old sample fresh.
    r.on_data_received(value)
    assert not g.applied and r.context.last_valid_time==0
