"""Independent arm feedback and owner witness regressions."""
from pathlib import Path
import sys,time
from dataclasses import replace
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parent))
from test_runtime import rig,target

@pytest.mark.parametrize('missing',['left','right'])
def test_one_arm_feedback_loss_does_not_brake_healthy_peer(rig,monkeypatch,missing):
 rt,f=rig;f.acquire();target(rt,f,'left');target(rt,f,'right');rt.step();f.health()
 s=rt.supervisor;peer='right'if missing=='left'else'left';o=s.channels[missing].observation;old=time.monotonic_ns()-251_000_000
 source=replace(o.field_times[0],earliest_ns=old,latest_ns=old,original_ns=old,proof_expires_ns=old+1_000_000_000)
 s.channels[missing].observation=replace(o,field_times=(source,)*3)
 original=s.observe
 monkeypatch.setattr(s,'observe',lambda observation,now:None if observation.channel==missing else original(observation,now))
 samples=[];rt.step(sink=lambda o,g,r,w:samples.append(rt.last_applied_interval))
 mode=lambda row,side:next(axis[1]for axis in row['axes']if axis[0]==side)
 assert all(mode(row,missing)!='pursuit' for row in samples)
 assert all(mode(row,peer)=='pursuit' for row in samples)
 assert not s.channels[missing].grabbed and s.channels[peer].grabbed
 assert rt.plant.support_enabled and not rt.faults
 assert not rt._common(time.monotonic_ns()) # Shared body gate remains strict.




def test_tick_discards_reused_witness_after_a_lease_invalidates_its_grab(rig):
 rt,f=rig;f.acquire();intent=target(rt,f,'left');a=rt.actions;now=time.monotonic_ns()
 focus=a._leases['focus:global'];grip=a._leases['grip:left'];tracking=a._leases['tracking:left'];old=now-201_000_000
 stale=lambda cursor:replace(cursor,source=replace(cursor.source,earliest_ns=old,latest_ns=old,original_ns=old,proof_expires_ns=old+1_000_000_000))
 edges={stream:(cursor.edge_generation,cursor.edge_source_ns)for stream,cursor in a._leases.items()}
 edges['grip:left']=(grip.edge_generation+1,grip.edge_source_ns)
 a._intent_state_witnesses={'left':(intent,edges,now)}
 a._leases={'focus:global':focus,'grip:left':stale(grip),'tracking:left':stale(tracking)}
 assert rt.supervisor.channels['left'].grabbed and rt.supervisor.channels['left'].tracked
 a.tick(now)
 assert not rt.supervisor.channels['left'].grabbed and not rt.supervisor.channels['left'].tracked
 assert rt.supervisor.focused
