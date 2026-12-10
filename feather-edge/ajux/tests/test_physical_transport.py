import asyncio
import json
from types import SimpleNamespace

import pytest

from feather_teleop_ajux.generated.control_pb2 import ControlMessage, Pose
from feather_teleop_ajux.generated.state_pb2 import StateMessage
from feather_teleop_ajux.physical_transport import (CAPABILITIES, CONVENTION, ROOM,
    PhysicalIngress, publish_physical_state)


class Runtime:
    def __init__(self):
        self.accepted = []
        self.stops = []
        self.sessions = []
        self.status = dict(source_kind='physical_robot', runtime_epoch='qualified-fake-owner',
            physical_control_eligible=True, measured_robot_feedback_qualified=True,
            physical_extrinsics_qualified=True, enabled=True, actuator_enabled=True,
            robot_connected=True, observation_time_s=99.98,
            capabilities=dict(version=1, wrist_goal_control=True, **{key: True for key in CAPABILITIES}),
            hands={'left': {'position':[.4,.2,.1], 'rotation_xyzw':[0,0,0,1],
                            'observed_s':99.98}})
        self.result = True
        self.error = None
    def begin_session(self, epoch): self.sessions.append(epoch)
    def accept_control(self, msg, source_deadline_s, participant_epoch):
        if self.error: raise self.error
        self.accepted.append((msg, source_deadline_s, participant_epoch))
        return self.result
    def stop(self, reason): self.stops.append(reason)
    def snapshot(self): return self.status


def fixture():
    now = [100.]
    runtime = Runtime()
    ingress = PhysicalIngress(runtime, clock=lambda:now[0])
    ingress.bind('operator','PA_test')
    reply = ingress.receive('operator','PA_test','robot.clock',
                            json.dumps(dict(epoch='client-epoch',t1=10.)).encode())
    pose = Pose(x_m=.4,y_m=.2,z_m=.1,qw=1)
    msg = ControlMessage(session_id=ROOM, lease_id=ingress.lease, seq=1, protocol_version=2,
        source='quest-controller-livekit', coordinate_frame=CONVENTION,
        client_epoch='client-epoch', clock_sync_id=reply['id'], clock_receive_s=10.05,
        sample_time_s=10.06, motion_scale=2, feedback_speed_scale=1,
        wrist_targets_base_frame=True,wrist_targets_robot_frame=True,
        left_clutch=True,left_tracked=True,left_grab_id=1,left_wrist_target=pose)
    now[0] = 100.1
    return runtime,ingress,msg,now


def send(ingress,msg,topic='robot.control',sid='PA_test'):
    return ingress.receive('operator',sid,topic,msg.SerializeToString())


def test_replay_integrated_packet_clock_runtime_state_and_disconnect():
    runtime, ingress, msg, now = fixture()
    assert send(ingress,msg)
    accepted,deadline,epoch = runtime.accepted[-1]
    assert accepted.left_wrist_target.qw == 1
    assert epoch == 'PA_test'
    assert 100.25 < deadline < 100.27
    msg.left_wrist_target.x_m=99
    assert accepted.left_wrist_target.x_m == pytest.approx(.4)
    state = StateMessage.FromString(ingress.state().SerializeToString())
    decoded = json.loads(state.simulation_status_json)
    assert state.simulation_only is False
    assert decoded['hands']['left']['observed_s'] == 99.98
    assert decoded['observation_time_s'] == 99.98
    assert decoded['server_time_s'] == now[0]
    assert decoded['control_eligible'] is True
    ingress.disconnect('operator','PA_test')
    assert runtime.stops[-1] == 'operator_disconnected'
    assert not send(ingress,msg)


def test_acknowledgement_epoch_is_reset_and_cannot_cross_operator_sessions():
    _,ingress,msg,_=fixture()
    msg.action='stop';msg.action_id=1;msg.control_generation=1
    assert send(ingress,msg,'robot.action')
    first=json.loads(ingress.state().simulation_status_json)
    assert first['client_epoch']=='client-epoch' and first['action_ack_id']==1
    ingress.bind('operator','PA_new')
    reset=json.loads(ingress.state().simulation_status_json)
    assert reset['client_epoch']=='' and reset['action_ack_id']==0
    msg.client_epoch='new-client';msg.seq=1
    assert send(ingress,msg,'robot.action',sid='PA_new')
    current=json.loads(ingress.state().simulation_status_json)
    assert current['client_epoch']=='new-client' and current['action_ack_id']==1


@pytest.mark.parametrize('change', [
    {'session_id':'other'}, {'lease_id':'foreign'}, {'protocol_version':1}, {'source':'simulation-validation'},
    {'coordinate_frame':'invented'}, {'seq':0}, {'control_generation':1},
    {'clock_sync_id':'unissued'}, {'client_epoch':'other'},
    {'motion_scale':float('nan')}, {'feedback_speed_scale':2}, {'left_grab_id':0},
    {'left_tracked':False}, {'wrist_targets_base_frame':False},
    {'sample_time_s':float('nan')}, {'camera_pitch_axis':float('inf')},
])
def test_bad_commands_have_no_runtime_targets(change):
    runtime,ingress,msg,_ = fixture()
    if change.get('seq') == 0: ingress.sequence = 0
    for key,value in change.items(): setattr(msg,key,value)
    assert not send(ingress,msg)
    assert not runtime.accepted


def test_sequence_source_age_and_grab_retirement():
    runtime,ingress,msg,now=fixture()
    assert send(ingress,msg)
    assert not send(ingress,msg)
    msg.seq=2;msg.left_clutch=False
    assert send(ingress,msg)
    msg.seq=3;msg.left_clutch=True
    assert not send(ingress,msg)
    msg.left_grab_id=2
    assert send(ingress,msg)
    now[0]+=.5;msg.seq=4
    assert not send(ingress,msg)
    assert len(runtime.accepted)==3


def test_authenticated_stop_without_freshness_or_tracking_and_old_actions_rejected():
    runtime,ingress,msg,now=fixture()
    msg.action='stop';msg.action_id=1;msg.control_generation=1
    msg.clock_sync_id='unknown';msg.left_tracked=False
    assert send(ingress,msg,'robot.action')
    assert runtime.stops[-1]=='operator_stop'
    assert not send(ingress,msg,'robot.action')
    assert ingress.action_ack==1
    assert not send(ingress,msg,'robot.action',sid='other')


def test_declined_action_is_not_acknowledged_or_executed_on_retry():
    runtime,ingress,msg,_=fixture()
    runtime.result=False
    msg.action='calibrate_grip';msg.action_id=1;msg.control_generation=1
    assert not send(ingress,msg,'robot.action')
    assert ingress.action_ack==0 and ingress.generation==0
    assert not send(ingress,msg,'robot.action')
    assert len(runtime.accepted)==1


@pytest.mark.parametrize('field', ['physical_control_eligible', 'measured_robot_feedback_qualified',
                                  'physical_extrinsics_qualified'])
def test_camera_or_unqualified_runtime_never_authorizes_commands(field):
    runtime,ingress,msg,_=fixture()
    runtime.status[field]=False
    assert not send(ingress,msg)
    assert not ingress.state().control_active
    assert not runtime.accepted


def test_preview_or_missing_capabilities_cannot_become_physical_state():
    runtime,ingress,msg,_=fixture()
    runtime.status['capabilities']={}
    assert not send(ingress,msg)
    runtime.status['source_kind']='physical_preview'
    with pytest.raises(ValueError): ingress.state()
    assert not send(ingress,msg)


@pytest.mark.parametrize('error', [RuntimeError('failed'), ValueError('owner rejected')])
def test_owner_exception_stops_even_validation_error(error):
    runtime,ingress,msg,_=fixture()
    runtime.error=error
    assert not send(ingress,msg)
    assert 'physical_owner_accept_fault' in runtime.stops


def test_invalid_quaternion_finite_pose_and_packet_bounds():
    runtime,ingress,msg,_=fixture()
    msg.left_wrist_target.qw=0
    assert not send(ingress,msg)
    assert not ingress.receive('operator','PA_test','robot.control',b'a'*4097)
    assert not ingress.receive('operator','PA_test','robot.clock',b'[]')
    assert not runtime.accepted


def test_publication_failure_stops_owner_and_is_latest_lossy_state():
    runtime,ingress,_,_=fixture()
    sent=[]
    class Participant:
        async def publish_data(self,data,**kwargs):
            sent.append((data,kwargs))
            raise RuntimeError('network lost')
    async def run():
        with pytest.raises(RuntimeError):
            await publish_physical_state(ingress,Participant(),asyncio.Event())
    asyncio.run(run())
    assert runtime.stops[-1]=='physical_state_lane_failed'
    assert sent[0][1]==dict(reliable=False,topic='robot.state')


def test_complete_in_memory_room_binding_clock_control_state_and_network_loss():
    from feather_teleop_ajux.physical_transport import PhysicalRoomBinding
    async def run():
        runtime=Runtime()
        now=[100.]
        operator=SimpleNamespace(identity='operator',sid='PA_test')
        class Room:
            name=ROOM
            remote_participants={'PA_test':operator}
            def __init__(self):
                self.callbacks={}; self.sent=[]; self.local_participant=self
            def on(self,event,callback): self.callbacks[event]=callback
            def off(self,event,callback):
                assert self.callbacks.pop(event)==callback
            async def publish_data(self,data,**kwargs): self.sent.append((data,kwargs))
        room=Room()
        binding=PhysicalRoomBinding(room,runtime,clock=lambda:now[0])
        room.callbacks['data_received'](SimpleNamespace(participant=operator,topic='robot.clock',
            data=json.dumps(dict(epoch='client-epoch',t1=10.)).encode()))
        await asyncio.sleep(.001)
        clock=json.loads(next(data for data,kwargs in room.sent if kwargs['topic']=='robot.clock'))
        msg=ControlMessage(session_id=ROOM,lease_id=binding.ingress.lease,seq=1,
            protocol_version=2,source='quest-controller-livekit',coordinate_frame=CONVENTION,
            client_epoch='client-epoch',clock_sync_id=clock['id'],clock_receive_s=10.05,
            sample_time_s=10.06,motion_scale=2,feedback_speed_scale=1,
            wrist_targets_base_frame=True,wrist_targets_robot_frame=True,
            left_clutch=True,left_tracked=True,left_grab_id=1,
            left_wrist_target=Pose(x_m=.4,qw=1))
        now[0]=100.1
        room.callbacks['data_received'](SimpleNamespace(participant=operator,
            topic='robot.control',data=msg.SerializeToString()))
        assert len(runtime.accepted)==1
        room.callbacks['participant_connected'](SimpleNamespace(identity='operator',sid='competing'))
        assert binding.ingress.sid=='PA_test'
        room.callbacks['disconnected']('network')
        assert runtime.stops[-1]=='physical_room_disconnected'
        assert binding.stop_event.is_set()
        await binding.close()
        assert not room.callbacks
    asyncio.run(run())


def test_preview_room_cannot_bind_physical_runtime():
    from feather_teleop_ajux.physical_transport import PhysicalRoomBinding
    with pytest.raises(ValueError,match='dedicated'):
        PhysicalRoomBinding(SimpleNamespace(name='feather-carm-physical-preview'),Runtime())


def test_missing_owner_acceptance_cannot_leave_command_running():
    runtime,ingress,msg,_=fixture()
    runtime.result=None
    assert not send(ingress,msg)
    assert runtime.stops[-1]=='physical_owner_missing_acceptance'


def test_stop_failure_is_latched_and_blocks_motion_after_recovery():
    runtime,ingress,msg,_=fixture()
    def failed(reason): raise RuntimeError('bounded stop failed')
    original=runtime.stop
    runtime.stop=failed
    with pytest.raises(RuntimeError): ingress.disconnect('operator','PA_test')
    runtime.stop=original
    assert not send(ingress,msg)
    assert ingress.fault=='physical_stop_failed'
    assert not ingress.state().control_active


def test_generation_action_must_precede_pose_and_old_grab_not_reused():
    runtime,ingress,msg,_=fixture()
    msg.action='calibrate_grip';msg.action_id=1;msg.control_generation=1
    assert send(ingress,msg,'robot.action')
    msg.action='';msg.seq=2
    assert send(ingress,msg)
    msg.control_generation=0;msg.seq=3
    assert not send(ingress,msg)
    assert ingress.action_ack==1


def test_foreign_disconnect_and_topic_do_not_stop_active_owner():
    runtime,ingress,msg,_=fixture()
    baseline=len(runtime.stops)
    ingress.disconnect('other','PA_test')
    ingress.disconnect('operator','other')
    assert not ingress.receive('operator','PA_test','arbitrary',msg.SerializeToString())
    assert len(runtime.stops)==baseline


def test_changed_session_invalidates_clock_lease_and_grab_sequence():
    runtime,ingress,msg,_=fixture()
    assert send(ingress,msg)
    oldlease=ingress.lease
    ingress.disconnect('operator','PA_test')
    ingress.bind('operator','PA_new')
    assert ingress.lease!=oldlease
    assert not send(ingress,msg,sid='PA_new')
    assert ingress.sequence==-1


def load_fixture(name, path):
    import importlib.util
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_native_bilateral_transport_cartesian_sdk_handshake(tmp_path):
    """Synthetic URDF + native Pinocchio + fake owner, never physical acceptance."""
    pytest.importorskip('pinocchio')
    from pathlib import Path
    import math
    import numpy as np
    import pinocchio as pin
    from feather_teleop_ajux.sdk020_runtime import SDK020CartesianRuntime,QUALIFICATIONS
    from feather_teleop_ajux.sdk020_bridge import SDK020FeedbackReader,ClockMapping
    from feather_teleop_ajux.arm_kinematics import transform
    tests=Path(__file__).parent
    native=load_fixture('transport_native_kin_fixture',tests/'test_arm_kinematics.py')
    fixture=load_fixture('transport_native_owner_fixture',tests.parents[1]/'handoff/sdk020_rehearsal.py')
    kin,measured,_,_=native.kin.__wrapped__(tmp_path)
    owner=fixture.FakeOwner()
    owner.profile=kin.profile
    owner.motors={j.motor:SimpleNamespace(telemetry=fixture.FakeTelemetry(j.to_motor(measured[j.name])))
                  for j in kin.profile.joints}
    owner.reader=SDK020FeedbackReader(owner.profile,owner.motors,
        {key:dict(position='p',velocity='v',effort='t') for key in owner.motors},
        ClockMapping(.001,0.,.001),owner.lock,lambda:owner.observed)
    runtime=SDK020CartesianRuntime(owner.bridge(),kin,lambda frame:{},execution_requested=True,
        owner_capabilities=lambda:dict(version=1,**dict.fromkeys(QUALIFICATIONS,True)),clock=lambda:owner.now,
        registration_factory=lambda epoch:load_fixture("native_camera_registration_fixture",tests/"test_sdk020_runtime.py").FakeRegistration(epoch,owner.profile.model_sha256))
    ingress=PhysicalIngress(runtime,clock=lambda:owner.now)
    try:
        ingress.bind('operator','native-fake-participant')
        reply=ingress.receive('operator','native-fake-participant','robot.clock',
            json.dumps(dict(epoch='native-client-epoch',t1=10.)).encode())
        msg=ControlMessage(session_id=ROOM,lease_id=ingress.lease,seq=1,protocol_version=2,
            coordinate_frame=CONVENTION,source='quest-controller-livekit',motion_scale=2,
            feedback_speed_scale=1,displayed_frame_id=1,displayed_capture_time_s=100.,head_tracked=True,head=Pose(qw=1),client_epoch='native-client-epoch',clock_sync_id=reply['id'],
            clock_receive_s=10.02,sample_time_s=10.03,
            wrist_targets_robot_frame=True,wrist_targets_base_frame=True)
        owner.now=100.05
        def deliver(topic):
            return ingress.receive('operator','native-fake-participant',topic,msg.SerializeToString())
        for sequence,action in ((1,'calibrate_grip'),(2,'grip_prepare')):
            msg.seq=sequence;msg.action=action;msg.action_id=sequence;msg.control_generation=sequence
            assert deliver('robot.action'),runtime.snapshot()
            status=json.loads(ingress.state().simulation_status_json)
            assert status['action_ack_id']==sequence
        targets={name:value+.01 for name,value in measured.items()}
        goals=kin.pose_values(targets)
        msg.seq=3;msg.action='';msg.control_enabled=True
        msg.left_tracked=msg.right_tracked=True
        msg.left_clutch=msg.right_clutch=True
        msg.left_grab_id=msg.right_grab_id=1
        for side in ('left','right'):
            values=goals[side]
            p=values['position_m'];q=values['quaternion_xyzw']
            getattr(msg,side+'_wrist_target').CopyFrom(Pose(x_m=p[0],y_m=p[1],z_m=p[2],
                qx=q[0],qy=q[1],qz=q[2],qw=q[3]))
        assert deliver('robot.control'),runtime.snapshot()
        assert len(owner.writes)==1 and owner.armed_expiry is not None
        commanded={j.name:j.from_motor(owner.writes[0]['positions'][j.motor]) for j in kin.profile.joints}
        for side,actual in kin.poses(commanded).items():
            error=pin.log6(actual.actInv(transform(goals[side]))).vector
            assert np.linalg.norm(error[:3])<.001
            assert np.linalg.norm(error[3:])<math.radians(.5)
        state=json.loads(ingress.state().simulation_status_json)
        assert state['source_kind']=='physical_robot'
        assert state['capabilities']['wrist_goal_control'] is True
        assert state['hands']['left']['observed_s']==100.
        ingress.disconnect('operator','native-fake-participant')
        assert owner.stops[-1]=='operator_disconnected'
        assert not runtime.bridge.state()['active']
        assert not deliver('robot.control')
    finally:
        runtime.close()


def test_full_transport_cartesian_fake_owner_logical_handshake():
    from pathlib import Path
    from feather_teleop_ajux.sdk020_runtime import SDK020CartesianRuntime
    fixtures=load_fixture('transport_runtime_fixture',Path(__file__).parent/'test_sdk020_runtime.py')
    owner=fixtures.fixture.FakeOwner()
    runtime=SDK020CartesianRuntime(owner.bridge(),fixtures.FakeKinematics(owner.profile),lambda frame:{},
        execution_requested=True,owner_capabilities=fixtures.qualified,clock=lambda:owner.now,
        registration_factory=lambda epoch:fixtures.FakeRegistration(epoch,owner.profile.model_sha256))
    ingress=PhysicalIngress(runtime,clock=lambda:owner.now)
    try:
        ingress.bind('operator','PA_test')
        proof=ingress.receive('operator','PA_test','robot.clock',
            json.dumps(dict(epoch='integration-client',t1=10.)).encode())
        owner.now=100.05
        msg=ControlMessage(session_id=ROOM,lease_id=ingress.lease,protocol_version=2,
            coordinate_frame=CONVENTION,source='quest-controller-livekit',motion_scale=2,
            feedback_speed_scale=1,displayed_frame_id=1,displayed_capture_time_s=100.,head_tracked=True,head=Pose(qw=1),client_epoch='integration-client',clock_sync_id=proof['id'],
            clock_receive_s=10.02,sample_time_s=10.03)
        for sequence,action in ((1,'calibrate_grip'),(2,'grip_prepare')):
            msg.seq=sequence;msg.action=action;msg.action_id=sequence;msg.control_generation=sequence
            assert send(ingress,msg,'robot.action'),runtime.snapshot()
            state=json.loads(ingress.state().simulation_status_json)
            assert state['action_ack_id']==sequence
        assert not owner.writes  # Logical permission never enables or commands SDK motors.
        msg.seq=3;msg.action='';msg.control_enabled=True
        msg.wrist_targets_robot_frame=msg.wrist_targets_base_frame=True
        msg.left_clutch=msg.right_clutch=msg.left_tracked=msg.right_tracked=True
        msg.left_grab_id=msg.right_grab_id=1
        msg.left_wrist_target.CopyFrom(Pose(x_m=.01,qw=1))
        msg.right_wrist_target.CopyFrom(Pose(x_m=.02,qw=1))
        assert send(ingress,msg),runtime.snapshot()
        assert len(owner.writes)==1
        assert owner.writes[-1]['positions']['fake_left_1']==pytest.approx(.01)
        assert owner.writes[-1]['positions']['fake_right_1']==pytest.approx(-.02)
        assert not send(ingress,msg)  # Duplicate cannot replay the SDK target.
        # Reliable action sequence may lag the lossy pose sequence. Its own order wins.
        msg.seq=2;msg.action='hold';msg.action_id=3;msg.control_generation=3
        assert send(ingress,msg,'robot.action'),runtime.snapshot()
        assert ingress.action_ack==3 and ingress.sequence==3
        assert owner.stops[-1]=='operator_hold'
        # Holding does not retire a retained selection, and a new pose may catch up.
        msg.seq=4;msg.action='';msg.left_wrist_target.x_m=.03
        assert send(ingress,msg),runtime.snapshot()
        assert len(owner.writes)==2
        assert owner.writes[-1]['positions']['fake_left_1']==pytest.approx(.03)
        state=json.loads(ingress.state().simulation_status_json)
        assert state['sequence']==4  # Command correlation, never publication counter.
        msg.seq=5;msg.action='release_left';msg.action_id=4;msg.control_generation=4
        assert send(ingress,msg,'robot.action'),runtime.snapshot()
        assert ingress.action_ack==4 and owner.stops[-1]=='controller_grip_released'
        state=json.loads(ingress.state().simulation_status_json)
        assert state['hands']['left']['grab_id']==0
        assert state['hands']['right']['grab_id']==1
        msg.seq=6;msg.action='';msg.left_clutch=False
        assert send(ingress,msg),runtime.snapshot()
        assert len(owner.writes)==3
        msg.seq=7;msg.left_clutch=True
        assert not send(ingress,msg)  # Explicit release retires the old left grab.
        ingress.disconnect('operator','PA_test')
        assert owner.stops[-1]=='operator_disconnected'
    finally:
        runtime.close()


@pytest.mark.parametrize('gap,expected',[(1.99,True),(2.,False)])
def test_two_second_grab_expiry_is_robot_side_selection_only(gap,expected):
    runtime,ingress,msg,now=fixture()
    assert send(ingress,msg)
    now[0]+=gap
    msg.sample_time_s+=gap;msg.seq=2
    assert send(ingress,msg) is expected
    if not expected:
        assert ingress.retired['left']==1
        msg.left_grab_id=2;msg.seq=3
        assert send(ingress,msg)


def test_action_cannot_resurrect_expired_grab_and_state_echoes_accepted_ids():
    runtime,ingress,msg,now=fixture()
    assert send(ingress,msg)
    status=json.loads(ingress.state().simulation_status_json)
    assert status['hands']['left']['grab_id']==1
    now[0]+=2.;msg.sample_time_s+=2.;msg.seq=2
    assert json.loads(ingress.state().simulation_status_json)['hands']['left']['grab_id']==0
    msg.action='hold';msg.action_id=1;msg.control_generation=1
    assert send(ingress,msg,'robot.action')
    msg.action='';msg.seq=3
    assert not send(ingress,msg)


def test_declined_new_selection_is_not_echoed_as_accepted():
    runtime,ingress,msg,_=fixture()
    runtime.result=False
    assert not send(ingress,msg)
    status=json.loads(ingress.state().simulation_status_json)
    assert status['hands']['left']['grab_id']==0


def test_state_command_correlation_is_independent_of_publication_counter():
    runtime,ingress,msg,_=fixture()
    assert send(ingress,msg)
    runtime.status['sequence']=42
    first=ingress.state();second=ingress.state()
    assert first.seq==0 and second.seq==1
    assert json.loads(first.simulation_status_json)['sequence']==42
    assert json.loads(second.simulation_status_json)['sequence']==42


def test_binding_close_cleans_callbacks_and_tasks_even_when_stop_fails():
    from feather_teleop_ajux.physical_transport import PhysicalRoomBinding
    async def run():
        runtime=Runtime()
        class Room:
            name=ROOM
            remote_participants={}
            def __init__(self):self.callbacks={};self.local_participant=self
            def on(self,event,callback):self.callbacks[event]=callback
            def off(self,event,callback):self.callbacks.pop(event)
            async def publish_data(self,data,**kwargs):
                if kwargs['topic']=='robot.clock':await asyncio.Event().wait()
        room=Room()
        binding=PhysicalRoomBinding(room,runtime,clock=lambda:100.)
        operator=SimpleNamespace(identity='operator',sid='PA_test')
        room.callbacks['participant_connected'](operator)
        room.callbacks['data_received'](SimpleNamespace(participant=operator,topic='robot.clock',
            data=json.dumps(dict(epoch='test-client',t1=10.)).encode()))
        await asyncio.sleep(0)
        clock_tasks=list(binding.tasks)
        assert clock_tasks
        failure=RuntimeError('original physical stop failure')
        def stop(reason):raise failure
        runtime.stop=stop
        with pytest.raises(RuntimeError) as caught:
            await binding.close()
        assert caught.value is failure
        assert binding.ingress.fault=='physical_stop_failed'
        assert not room.callbacks
        assert binding.state_task.done() and all(task.done() for task in clock_tasks)
        await binding.close()  # Idempotent after failed stop and completed cleanup.
    asyncio.run(run())
