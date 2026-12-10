import asyncio
import json
from types import SimpleNamespace

from feather_teleop_ajux.state_publisher import StatePublisher
from feather_teleop_ajux.state_publisher import compact_camera_status
from feather_teleop_ajux.state_publisher import encode_status


def test_compressed_camera_state_retains_action_epoch_identity():
    raw=json.dumps(dict(camera_teleop=True,client_epoch='current-operator',action_ack_id=1,control_generation=1))
    compact=json.loads(compact_camera_status(raw))
    assert compact['client_epoch']=='current-operator'
    assert compact['action_ack_id']==compact['control_generation']==1
from feather_teleop_ajux.generated.state_pb2 import StateMessage
import gzip
import pytest

def test_negotiated_compression_preserves_state_and_reduces_wire_size():
    raw=json.dumps(dict(camera_teleop=True,reason='Waiting for feedback '*8,torso=dict(supported=True,actual_m=-.29999,target_m=-.29,axis=1.),
                        hands={s:dict(position=[.123456,.654321,.987654],rotation_xyzw=[0,0,0,1],position_error_m=.01,clutch=True) for s in ('left','right')}))
    plain=encode_status(StateMessage(session_id='fixture',simulation_only=True),raw)
    zipped=encode_status(StateMessage(session_id='fixture',simulation_only=True),raw,True)
    assert gzip.decompress(zipped.simulation_status_gzip).decode()==plain.simulation_status_json
    assert zipped.ByteSize()<plain.ByteSize() and zipped.ByteSize()<=1300 and not zipped.simulation_status_json
    encode_status(zipped,raw,False);assert not zipped.simulation_status_gzip

def test_compression_cannot_expand_unbounded_or_change_hardware_format():
    with pytest.raises(ValueError):encode_status(StateMessage(simulation_only=True),json.dumps(dict(reason='a'*9000)),True)
    state=encode_status(StateMessage(simulation_only=False),'hardware-status',True)
    assert state.simulation_status_json=='hardware-status' and not state.simulation_status_gzip


def test_lease_is_small_lossy_and_preserves_robot_issued_token():
    calls = []

    class Participant:
        async def publish_data(self, payload, **kwargs):
            calls.append((payload, kwargs))

    state = SimpleNamespace(simulation_only=True, robot_connected=True,
                            simulation_status_json=json.dumps(dict(sequence=42, server_time_s=123.5, lease="issued-token")))
    gateway = SimpleNamespace(get_state=lambda: state)
    publisher = StatePublisher(Participant(), gateway, None, "test-room")
    asyncio.run(publisher.publish_lease())
    payload, options = calls[0]
    assert len(payload) < 1300
    assert options == dict(reliable=False, topic="robot.lease")
    assert json.loads(payload) == dict(session_id="test-room", sequence=42, server_time_s=123.5, lease="issued-token")


def test_no_freshness_broadcast_for_hardware_disconnection_or_missing_lease():
    class Participant:
        async def publish_data(self, *args, **kwargs):
            raise AssertionError("must not publish")

    for simulation, connected, status in [(False, True, {}), (True, False, {}),
                                          (True, True, dict(sequence=1, lease=""))]:
        state = SimpleNamespace(simulation_only=simulation, robot_connected=connected,
                                simulation_status_json=json.dumps(status))
        publisher = StatePublisher(Participant(), SimpleNamespace(get_state=lambda: state), None, "test-room")
        asyncio.run(publisher.publish_lease())


def test_stopped_lease_loop_does_not_publish():
    async def trial():
        stop = asyncio.Event()
        stop.set()
        publisher = StatePublisher(None, None, None, "test-room")
        await publisher.run_leases(stop)
    asyncio.run(trial())


def test_lease_loop_continues_while_scene_publish_is_blocked():
    async def trial():
        scene_started = asyncio.Event()
        lease_received = asyncio.Event()
        blocked = asyncio.Event()
        stop = asyncio.Event()

        class Participant:
            async def publish_data(self, payload, **kwargs):
                if kwargs["topic"] == "robot.state":
                    scene_started.set()
                    await blocked.wait()
                else:
                    lease_received.set()

        from feather_teleop_ajux.generated.state_pb2 import StateMessage
        state = StateMessage(simulation_only=True, robot_connected=True,
                             simulation_status_json=json.dumps(dict(sequence=42, server_time_s=123.5, lease="issued-token")))
        publisher = StatePublisher(Participant(), SimpleNamespace(get_state=lambda: state), None,
                                   "test-room", interval_s=.001)
        scene_task = asyncio.create_task(publisher.run(stop))
        lease_task = None
        try:
            await asyncio.wait_for(scene_started.wait(), .5)
            lease_task = asyncio.create_task(publisher.run_leases(stop))
            await asyncio.wait_for(lease_received.wait(), .5)
        finally:
            stop.set()
            blocked.set()
            await scene_task
            if lease_task is not None:
                await lease_task
    asyncio.run(trial())


def test_simulation_state_is_lossy_and_hardware_state_remains_reliable():
    async def trial(simulation):
        from feather_teleop_ajux.generated.state_pb2 import StateMessage
        stop = asyncio.Event()
        calls = []

        class Participant:
            async def publish_data(self, payload, **kwargs):
                calls.append(kwargs)
                stop.set()

        state = StateMessage(simulation_only=simulation, robot_connected=True)
        publisher = StatePublisher(Participant(), SimpleNamespace(get_state=lambda: state), None,
                                   "test-room", interval_s=.001)
        await publisher.run(stop)
        assert calls == [dict(reliable=not simulation, topic="robot.state")]
    asyncio.run(trial(True))
    asyncio.run(trial(False))


def test_camera_status_preserves_control_feedback_without_mesh_payload():
    raw=dict(camera_teleop=True,enabled=True,calibrated=True,grip_mode=True,stop_latched=False,lease="issued",sequence=42,server_time_s=123.5,
             reason="Enabled",camera_control="joystick",motion_scale=1,view="robot",
             scene=dict(poses=[0.]*252,base_position=[0.,0.,.002],base_rotation_xyzw=[0.,0.,0.,1.]),
             alignment=dict(head_origin=[0.,0.,0.],head_rotation_xyzw=[0.,0.,0.,1.],motion_scale=1,calibration_sequence=41,robot_eye=[1,2,3]),
             hands={s:dict(position=[.123456789,.2,1.1],rotation_xyzw=[0.,0.,0.,1.],target=[1,2,3],position_error_m=.00123456,orientation_error_deg=.1) for s in ['left','right']},
             ik=dict(converged=True,collision_blocked=False,head_blocked=True,backend="pinocchio"))
    result=json.loads(compact_camera_status(json.dumps(raw)))
    assert result['grip_mode'] and not result['stop_latched']
    assert result['enabled'] and result['sequence']==42 and result['camera_control']=='joystick'
    assert result['scene']==dict(base_position=[0.,0.,.002],base_rotation_xyzw=[0.,0.,0.,1.])
    assert result['hands']['left']['position'][0]==.123457
    assert result['ik']['head_blocked'] and 'poses' not in result['scene']
    assert len(compact_camera_status(json.dumps(raw)).encode())<1250


def test_non_camera_status_is_unchanged():
    raw='{"camera_teleop": false, "scene": {"poses": [1, 2, 3]}}'
    assert compact_camera_status(raw)==raw


def test_planner_hold_diagnostics_survive_compaction_without_internal_data():
    finite=dict(accepted=False,compute_limited=True,reason='hold',compute_ms=14.12345678,
                bounds_backend='native',internal_trace=[0]*5000)
    raw=json.dumps(dict(camera_teleop=True,ik=dict(converged=True,finite_motion=finite)))
    result=json.loads(compact_camera_status(raw))['ik']['finite_motion']
    assert result==dict(accepted=False,compute_limited=True,reason='hold',compute_ms=14.123457,bounds_backend='native')
