import math
from types import SimpleNamespace as NS
import pytest
from feather_teleop_ajux.supervised_joint_owner import SupervisedJointOwner


class Telemetry:
    def __init__(self, clock):
        self.clock=clock
        self.values={'p':0.,'v':0.,'t':0.,'e':0.}
        self.age=0.
    def get_latest_value(self,p,default=None):return self.values[p]
    def get_latest_timestamp(self,p):return self.clock[0]-self.age


class Arm:
    def __init__(self,clock):
        self.motor_order=[NS(name=str(i),config=NS(urdf_joint_name='j'+str(i)),
                             PARAMS=NS(FB_POSITION='p',FB_VELOCITY='v',FB_TORQUE='t',FB_ERRORS='e'),
                             telemetry=Telemetry(clock)) for i in range(7)]
        self._enabled=False
        self.events=[]
        self.targets={}
    def clean_parameters(self):self.events.append('clean')
    def set_targets(self,positions):self.targets=dict(positions);self.events.append('targets')
    def _get_current_motor_values(self):return (None,None)
    def _set_current_ruckig_values(self,*a):self.events.append('seed')
    def enable(self):
        assert self.events[-2:]==['targets','seed']
        assert self.targets=={str(i):0. for i in range(7)}
        self._enabled=True;self.events.append('enable')
    def freeze(self,clean_parameters):
        assert clean_parameters is False
        self.events.append('freeze')


@pytest.fixture
def check(tmp_path):
    clock=[10.]
    arm=Arm(clock)
    owner=SupervisedJointOwner(arm,{f'j{i}':(-1.,1.,10.) for i in range(7)},tmp_path,
                               clock=lambda:clock[0])
    import time
    for _ in range(30):
        if owner.diagnostics.status()['writer_alive']:break
        time.sleep(.01)
    yield owner,arm,clock
    owner.diagnostics.close()


def begin(owner,clock):
    for _ in range(8):
        clock[0]+=.025;owner.heartbeat();owner.tick()
    owner.heartbeat();owner.start();owner.tick()
    for _ in range(8):
        if owner.status!='preparing':break
        clock[0]+=.025;owner.heartbeat();owner.tick()


def test_preseed_and_exact_28_endpoints(check):
    owner,arm,clock=check
    begin(owner,clock)
    assert owner.status=='running' and len(owner.steps)==28
    for _ in range(3000):
        for m in arm.motor_order:
            q=m.telemetry.values['p'];target=arm.targets[m.name]
            m.telemetry.values['p']=q+max(-.0015,min(.0015,target-q))
        clock[0]+=.05;owner.heartbeat();owner.tick()
        if owner.status=='complete':break
    assert owner.status=='complete' and len(owner.results)==28
    assert arm.events.count('enable')==1 and arm.events[-1]=='freeze'
    assert all(abs(m.telemetry.values['p'])<1e-8 for m in arm.motor_order)


@pytest.mark.parametrize('fault',['gap','stale','fault','effort','velocity','nan','error'])
def test_execution_guard_faults_hold_without_auto_resume(check,fault):
    owner,arm,clock=check;begin(owner,clock)
    m=arm.motor_order[0]
    if fault=='gap':clock[0]+=.201
    if fault=='stale':m.telemetry.age=.251
    if fault=='fault':m.telemetry.values['e']=1.
    if fault=='effort':m.telemetry.values['t']=11.
    if fault=='velocity':
        for _ in range(7):
            clock[0]+=.025;owner.heartbeat();m.telemetry.values['p']+=.005
            owner.native_guard()
    if fault=='nan':m.telemetry.values['p']=float('nan')
    if fault=='error':m.telemetry.values['p']=.3
    owner.native_guard()
    assert owner.status=='holding'
    owner.heartbeat()
    m.telemetry.age=0.;m.telemetry.values=dict(p=0.,v=0.,t=0.,e=0.)
    owner.tick()
    assert owner.status=='holding' and arm.events.count('enable')==1


def test_all_limits_checked_before_any_enable(check):
    owner,arm,clock=check
    owner.limits['j6']=(-.01,.01,10.)
    begin(owner,clock)
    assert owner.status=='blocked' and 'enable' not in arm.events


def test_stop_consumed_by_native_guard(check):
    owner,arm,clock=check;begin(owner,clock)
    owner.freeze();owner.native_guard()
    assert owner.status=='holding' and arm.events[-1]=='freeze'


def test_stationarity_required(check):
    owner,arm,clock=check
    for _ in range(8):
        clock[0]+=.025;arm.motor_order[0].telemetry.values['p']+=.001
        owner.heartbeat();owner.tick()
    with pytest.raises(ValueError):owner.start()
    assert not owner.can_start() and not arm._enabled


def test_raw_velocity_is_diagnostic_only(check):
    owner,arm,clock=check
    for m in arm.motor_order:m.telemetry.values['v']=float('nan')
    begin(owner,clock)
    assert owner.status=='running'
    assert all(r['raw_velocity_rad_s'] is None and r['velocity_rad_s']==0 for r in owner.measured.values())


def test_repeated_timestamp_cannot_create_stationarity(check):
    owner,arm,clock=check
    for _ in range(10):owner.tick()
    owner.heartbeat()
    with pytest.raises(ValueError):owner.start()
    assert not arm._enabled and not owner.can_start()


def test_pretest_freeze_allows_explicit_start(check):
    owner,arm,clock=check
    for _ in range(8):clock[0]+=.025;owner.heartbeat();owner.tick()
    owner.freeze();owner.tick()
    assert owner.status=='holding' and not arm._enabled and owner.can_start()
    owner.start();owner.tick()
    for _ in range(8):
        if owner.status!='preparing':break
        clock[0]+=.025;owner.heartbeat();owner.tick()
    assert owner.status=='running' and arm._enabled


def test_enabled_freeze_cannot_restart(check):
    owner,arm,clock=check;begin(owner,clock)
    owner.freeze();owner.tick()
    assert not owner.can_start()
    with pytest.raises(ValueError):owner.start()


def test_slow_enable_waits_for_fresh_history_before_motion(check):
    owner,arm,clock=check
    for _ in range(8):clock[0]+=.025;owner.heartbeat();owner.tick()
    original=arm.enable
    def slow_enable():
        original();clock[0]+=.292;owner.heartbeat()
    arm.enable=slow_enable
    owner.start();owner.tick()
    assert owner.status=='preparing' and len([x for x in arm.events if x=='targets'])==1
    for _ in range(8):clock[0]+=.025;owner.heartbeat();owner.tick()
    assert owner.status=='running' and arm.targets['0']==pytest.approx(math.radians(5))


def test_no_heartbeat_during_enable_holds(check):
    owner,arm,clock=check
    for _ in range(8):clock[0]+=.025;owner.heartbeat();owner.tick()
    original=arm.enable
    def slow_enable():original();clock[0]+=.292
    arm.enable=slow_enable
    owner.start();owner.tick()
    assert owner.status=='holding' and len([x for x in arm.events if x=='targets'])==1


def test_stationary_joint_short_of_target_never_advances(check):
    owner,arm,clock=check;begin(owner,clock)
    for _ in range(70):
        arm.motor_order[0].telemetry.values['p']=min(math.radians(3.6),arm.motor_order[0].telemetry.values['p']+.0015)
        clock[0]+=.05;owner.heartbeat();owner.tick()
    assert not owner.results
    for _ in range(25):clock[0]+=.05;owner.heartbeat();owner.tick()
    assert not owner.results and owner.target['j0']==pytest.approx(math.radians(5))


def test_stalled_joint_keeps_target_beyond_accuracy_deadline(check):
    owner,arm,clock=check;begin(owner,clock)
    for _ in range(410):
        arm.motor_order[0].telemetry.values['p']=min(math.radians(2.),arm.motor_order[0].telemetry.values['p']+.0015)
        clock[0]+=.05;owner.heartbeat();owner.tick()
        if owner.status=='holding':break
    assert owner.status=='running' and not owner.results
    assert 'target retained' in owner.reason
    assert owner.target['j0']==pytest.approx(math.radians(5))
