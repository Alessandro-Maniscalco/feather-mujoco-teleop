"""Bounded orchestration with fake transport/owner, no Cloud, SDK or camera I/O."""
import asyncio
import json
from types import SimpleNamespace

import pytest

from feather_teleop_ajux.physical_service import ServiceConnection,serve,owner_health
from feather_teleop_ajux.physical_transport import ROOM


@pytest.fixture(autouse=True)
def isolated_logs(monkeypatch,tmp_path):
    monkeypatch.setenv('TELEOP_TRACE_DIR',str(tmp_path/'timing'))


class Runtime:
    execution_requested=False
    def __init__(self):
        self.stops=[];self.closed=0;self.fault=None
        self.bridge=SimpleNamespace(state=lambda:dict(fault=self.fault))
    def stop(self,reason):self.stops.append(reason)
    def close(self):self.closed+=1
    def begin_session(self,epoch):pass
    def snapshot(self):
        return dict(source_kind='physical_robot',runtime_epoch='fake-shadow',
                    capabilities={},physical_control_eligible=False,
                    robot_connected=False,actuator_enabled=False,hands={})


class Room:
    name=ROOM
    remote_participants={}
    def __init__(self):
        self.callbacks={};self.connects=[];self.disconnects=0;self.packets=[]
        self.local_participant=self
        self.connect_error=None;self.publish_error=None;self.disconnect_error=None
    def on(self,event,callback):self.callbacks[event]=callback
    def off(self,event,callback):self.callbacks.pop(event)
    async def connect(self,url,token):
        self.connects.append((url,token))
        if self.connect_error:raise self.connect_error
    async def disconnect(self):
        self.disconnects+=1
        if self.disconnect_error:raise self.disconnect_error
    async def publish_data(self,data,**kwargs):
        self.packets.append((data,kwargs))
        if self.publish_error:raise self.publish_error


def connection():return ServiceConnection('wss://fixture.invalid','private-fixture-token',
    connect_timeout_s=.1,cleanup_timeout_s=.1,health_interval_s=.01)


def test_load_private_direct_robot_invite(tmp_path):
    invite=tmp_path/'robot.json'
    invite.write_text(json.dumps({'url':'wss://fixture.invalid','token':'private-fixture-token'}))
    invite.chmod(0o644)
    with pytest.raises(ValueError, match='private robot invite'):
        ServiceConnection.from_invite(invite)
    invite.chmod(0o600)
    connection=ServiceConnection.from_invite(invite)
    assert connection.room_name==ROOM
    assert connection.token=='private-fixture-token' and connection.token not in repr(connection)
    invite.write_text(json.dumps({'url':'wss://fixture.invalid','token':'token','room_name':'preview'}))
    with pytest.raises(ValueError, match='locally issued robot invite'):
        ServiceConnection.from_invite(invite)


@pytest.mark.parametrize('kwargs',[
    {'url':'ws://plaintext'}, {'token':''}, {'room_name':'feather-carm-physical-preview'},
    {'connect_timeout_s':16}, {'cleanup_timeout_s':float('nan')}, {'health_interval_s':0},
])
def test_invalid_service_config_is_rejected_before_connect(kwargs):
    values=dict(url='wss://fixture.invalid',token='private-token');values.update(kwargs)
    with pytest.raises(ValueError):ServiceConnection(**values)
    assert 'private-token' not in repr(ServiceConnection('wss://fixture.invalid','private-token'))


def test_connect_state_camera_external_stop_and_cleanup_once():
    async def run():
        runtime=Runtime();room=Room();stop=asyncio.Event();camera_closed=[]
        async def camera(room,producer_stop):
            try:await producer_stop.wait()
            finally:camera_closed.append(True)
        async def trigger():
            while not room.packets:await asyncio.sleep(0)
            stop.set()
        trigger_task=asyncio.create_task(trigger())
        result=await serve(connection(),runtime,stop,camera_producer=camera,room_factory=lambda:room)
        await trigger_task
        assert result['reason']=='operator_stop'
        assert len(room.connects)==1 and room.disconnects==1
        assert runtime.closed==1 and camera_closed==[True]
        assert 'physical_transport_closed' in runtime.stops
        assert not room.callbacks
        assert room.packets[0][1]==dict(reliable=False,topic='robot.state')
    asyncio.run(run())


def test_service_logs_by_default_without_trace_environment(monkeypatch,tmp_path):
    monkeypatch.delenv('TELEOP_TRACE_DIR');monkeypatch.setenv('HOME',str(tmp_path))
    async def run():
        stop=asyncio.Event();stop.set()
        result=await serve(connection(),Runtime(),stop,room_factory=Room)
        assert result['reason']=='already_stopped'
    asyncio.run(run())
    paths=list((tmp_path/'.local/state/feather-teleop/timing').glob('*.jsonl'))
    rows=[json.loads(line) for p in paths for line in p.read_text().splitlines()]
    assert any(row['event']=='service_start' for row in rows)
    assert any(row['event']=='service_end' for row in rows)
    assert 'private-fixture-token' not in ''.join(p.read_text() for p in paths)


@pytest.mark.parametrize('lane',['connect','state','camera','owner','disconnect'])
def test_lane_failure_stops_and_closes_without_reconnect(lane):
    async def run():
        runtime=Runtime();room=Room();stop=asyncio.Event()
        if lane=='connect':room.connect_error=RuntimeError('connection failed')
        if lane=='state':room.publish_error=RuntimeError('publication failed')
        if lane=='owner':runtime.fault='bounded_stop_failed'
        if lane=='disconnect':room.disconnect_error=RuntimeError('disconnect failed');stop.set()
        async def camera(room,producer_stop):
            if lane=='camera':raise RuntimeError('camera failed')
            if lane=='disconnect':stop.set()
            await producer_stop.wait()
        if lane=='disconnect':stop.clear()
        with pytest.raises(RuntimeError):
            await serve(connection(),runtime,stop,camera_producer=camera,room_factory=lambda:room)
        assert runtime.stops and runtime.closed==1
        assert len(room.connects)==1 and room.disconnects==1
        assert not room.callbacks
    asyncio.run(run())


def test_camera_completing_without_stop_is_failure():
    async def run():
        runtime=Runtime();room=Room()
        async def camera(room,stop):return
        with pytest.raises(RuntimeError,match='unexpectedly'):
            await serve(connection(),runtime,asyncio.Event(),camera_producer=camera,room_factory=lambda:room)
        assert runtime.closed==1 and room.disconnects==1
    asyncio.run(run())


def test_room_disconnect_stops_and_exits_service():
    async def run():
        runtime=Runtime();room=Room()
        async def camera(room,stop):
            room.callbacks['disconnected']('network lost')
            await stop.wait()
        result=await serve(connection(),runtime,asyncio.Event(),camera_producer=camera,room_factory=lambda:room)
        assert result['reason']=='room_stopped'
        assert 'physical_room_disconnected' in runtime.stops
        assert runtime.closed==1
    asyncio.run(run())


def test_executing_owner_cannot_start_without_supervised_camera():
    runtime=Runtime();runtime.execution_requested=True
    async def run():
        with pytest.raises(ValueError,match='camera'):
            await serve(connection(),runtime,asyncio.Event(),room_factory=lambda:Room())
    asyncio.run(run())
    assert runtime.closed==0 and runtime.stops==[]


def test_owner_health_requires_actual_bridge_and_fault_field():
    with pytest.raises(ValueError):owner_health(SimpleNamespace())
    with pytest.raises(ValueError):owner_health(SimpleNamespace(bridge=SimpleNamespace(state=lambda:{})))


def test_registered_service_native_history_proofs_delayed_video_and_20hz_state(tmp_path):
    """Native math, synthetic cameras/encoders, fake SDK owner and no networking."""
    import importlib.util
    from pathlib import Path
    import json
    pytest.importorskip('pinocchio')
    from feather_teleop_ajux.sdk020_runtime import SDK020CartesianRuntime,QUALIFICATIONS
    from feather_teleop_ajux.sdk020_bridge import SDK020FeedbackReader,ClockMapping
    from feather_teleop_ajux.physical_registration import MountBinding,FullModelFK,RegistrationProducer
    from feather_teleop_ajux.registration_publisher import RegistrationPublisher
    from feather_teleop_ajux.camera_contract import TimeInterval
    from feather_teleop_ajux.generated.state_pb2 import StateMessage
    def load(name,path):
        spec=importlib.util.spec_from_file_location(name,path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module
    tests=Path(__file__).parent
    fixture=load('service_native_fixture',tests/'test_arm_kinematics.py')
    replay=load('service_owner_fixture',tests.parents[1]/'handoff/sdk020_rehearsal.py')
    kin,measured,_,_=fixture.kin.__wrapped__(tmp_path)
    owner=replay.FakeOwner();owner.profile=kin.profile
    owner.motors={j.motor:SimpleNamespace(telemetry=replay.FakeTelemetry(j.to_motor(measured[j.name]))) for j in kin.profile.joints}
    owner.reader=SDK020FeedbackReader(owner.profile,owner.motors,
        {key:dict(position='p',velocity='v',effort='t') for key in owner.motors},
        ClockMapping(.001,0.,.001),owner.lock,lambda:owner.observed)
    mount=MountBinding(kin.profile.model_sha256,'base','rectified_stereo_midpoint',
        (0.,0.,0.),(0.,0.,0.,1.),.001,.001,'synthetic-service-fixture-only',True)
    def factory(epoch):
        producer=RegistrationProducer(runtime_epoch=epoch,registration_epoch='synthetic-camera-epoch',
            mount=mount,fk=FullModelFK(kin,mount,dict(left=(.001,.001),right=(.001,.001))),
            joint_velocity_limits={j.name:j.velocity for j in owner.profile.joints},
            maximum_position_uncertainty_m=.02,maximum_rotation_uncertainty_rad=.08)
        return RegistrationPublisher(producer,clock=lambda:owner.now)
    runtime=SDK020CartesianRuntime(owner.bridge(),kin,lambda frame:{},execution_requested=True,
        owner_capabilities=lambda:dict(version=1,**dict.fromkeys(QUALIFICATIONS,True)),
        clock=lambda:owner.now,registration_factory=factory)
    lane=runtime.registration_source
    async def run():
        room=Room();stop=asyncio.Event();joined=[];camera_closed=[]
        async def camera(room,producer_stop,offer):
            try:
                while not lane.producer.history:await asyncio.sleep(0)
                frame=dict(frame_id=1,capture_time_s=100.005,width=1280,height=720,
                    stereo_layout='side_by_side',intrinsics=dict(fx=525.,fy=525.,cx=633.,cy=342.),
                    right_intrinsics=dict(fx=525.,fy=525.,cx=633.,cy=342.),stereo_baseline_m=.1199)
                offer(frame,TimeInterval(100.0045,100.0055))
                owner.advance(0.)  # Original source fields now100.01, supplying after bracket.
                owner.now+=.002  # Wait past the conservative source-clock uncertainty.
                for attempt in range(100):
                    if any(kwargs['topic']=='robot.registration' for _,kwargs in room.packets):break
                    await asyncio.sleep(.001)
                assert any(kwargs['topic']=='robot.registration' for _,kwargs in room.packets),dict(counts=lane.counts,last_rejection=lane.last_rejection)
                proofs={json.loads(data)['frame']['frame_id']:json.loads(data) for data,kwargs in room.packets if kwargs['topic']=='robot.registration'}
                owner.now=100.255  # Synthetic250ms delayed arrival of that exact image.
                await asyncio.sleep(.06)  # At least one actual20Hz statepublication tick.
                states=[json.loads(StateMessage.FromString(data).simulation_status_json)
                        for data,kwargs in room.packets if kwargs['topic']=='robot.state']
                state=states[-1];record=proofs[1]
                assert state['registration_binding']==lane.binding
                assert state['registration_binding']['registration_epoch']==record['registration_epoch']
                assert record['frame']['capture_time_s']==frame['capture_time_s']
                assert lane.cached(1,now=owner.now) is not None
                assert state['camera_observation_fresh'] is True
                assert 'camera_registration' not in state  # No latest-state frame pairing shortcut.
                joined.append(record['frame']['frame_id'])
                stop.set();await producer_stop.wait()
            finally:camera_closed.append(True)
        result=await serve(connection(),runtime,stop,room_factory=lambda:room,
            registered_camera_producer=camera,registration_publisher=lane,
            registration_observer=lambda value:value.measured_registration_snapshot(dict.fromkeys(kin.joints,.0001)),
            clock=lambda:owner.now)
        assert result['reason']=='operator_stop' and joined==[1]
        assert camera_closed==[True] and lane.closed
        assert not owner.writes and room.disconnects==1
    asyncio.run(run())


def test_registration_lane_failure_is_supervised_and_closed():
    async def run():
        runtime=Runtime();room=Room();stop=asyncio.Event();closed=[]
        class Lane:
            async def run(self,participant,stop):raise RuntimeError('registration publication failed')
            def offer(self,*args):pass
            def observe(self,*args):pass
            def close(self):closed.append(True)
        lane=Lane();runtime.registration_source=lane
        async def camera(room,stop,offer):await stop.wait()
        with pytest.raises(RuntimeError,match='registration publication'):
            await serve(connection(),runtime,stop,room_factory=lambda:room,
                registered_camera_producer=camera,registration_publisher=lane,
                registration_observer=lambda runtime:object())
        assert closed==[True] and runtime.closed==1 and room.disconnects==1
    asyncio.run(run())


def test_registered_camera_source_must_match_runtime_before_connect():
    async def run():
        runtime=Runtime();room=Room()
        async def camera(room,stop,offer):pass
        with pytest.raises(ValueError,match='identical runtime'):
            await serve(connection(),runtime,asyncio.Event(),room_factory=lambda:room,
                registered_camera_producer=camera,registration_publisher=object(),
                registration_observer=lambda runtime:object())
        assert not room.connects
    asyncio.run(run())
