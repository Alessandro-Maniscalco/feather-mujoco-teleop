"""Actual staged MuJoCo owner plus private rejoin gate; synthetic view and input."""
import time
from dataclasses import replace
from types import SimpleNamespace as NS
import pytest
from rejoin_recovery import MinimalRejoinRecovery
from test_browser_rejoin import notice,retire,reach_rest
from fault_probes import enabled_probe
from teleop_v2.actions import WireAction,encode_action
from teleop_v2.transport import ClockProof

@pytest.mark.parametrize('prior_latched,kind',[(False,'b'),(False,'stop'),(True,'stop')])
def test_mujoco_owner_fresh_authenticated_stop_during_starting(prior_latched,kind):
 with enabled_probe() as p:
  r=p.rt;s=r.supervisor
  if prior_latched:assert p.fixture.state('b',True).accepted
  before=s.stop_generation;gate=MinimalRejoinRecovery(r,notice(r));retire(r)
  assert not s.healthy and not s.operator_enabled and r.plant.support_enabled
  reach_rest(p,gate);context=gate.begin_fresh_session(time.monotonic_ns())
  assert context and gate.phase=='starting' and s.stop_latched is prior_latched
  dispatcher=r.dispatcher(lambda *args:None);now=time.monotonic_ns();s.set_health(now,clock_valid=True)
  stamp=replace(s.stamp('left'),grab_generation=0)
  extra={} if kind=='stop' else {'pressed':True,'edge_generation':0,'edge_source_ns':now}
  action=WireAction(kind,'fresh-stop-'+kind,'sim','operator','global',stamp,1,now,s.source_clock_epoch,**extra)
  proof=ClockProof(s.source_clock_epoch,0,0,now,now+10_000_000_000,0)
  ack=dispatcher.dispatch(encode_action(action),now,authenticated_participant='operator',proof=proof)
  assert ack is not None and ack.accepted and ack.reason=='stopped' and s.stop_generation==before+1 and s.stop_latched
  assert not s.healthy and not s.operator_enabled and not s.calibrated
  for _ in range(50):
   p.cycle(health=False)
   if r.at_rest(time.monotonic_ns()):break
  route=NS(runtime=r,health_fault=None,ready=True,counts={'decoded':2})
  view=NS(ready=NS(is_set=lambda:True),process=NS(exitcode=None),encoder=NS(process=NS(exitcode=None)))
  assert gate.admit_ready(route,view,time.monotonic_ns())
  assert s.healthy and s.stop_latched and s.stop_generation==before+1 and not s.operator_enabled and not s.calibrated
  assert all(not c.grabbed and c.latest is None for c in s.channels.values())
