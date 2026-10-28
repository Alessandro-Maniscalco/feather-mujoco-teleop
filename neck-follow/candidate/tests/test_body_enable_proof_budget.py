"""Explicit lifecycle budget changes no authority, source or measured origin."""
from dataclasses import replace
import time
import pytest
import teleop_v2.body_runtime as module
from test_body_runtime import OwnerRig,configuration,inputs

@pytest.mark.parametrize('policy,elapsed,expected',[
 ('stationary_8ms_10ms_v1',9_000_000,False),
 ('stationary_16ms_20ms_v1',9_000_000,True),
 ('stationary_16ms_20ms_v1',21_000_000,False)])
def test_complete_proof_and_total_preparation_have_independent_exact_budgets(configuration,monkeypatch,policy,elapsed,expected):
 r=OwnerRig(replace(configuration,enable_proof_policy=policy))
 try:
  r.advance(20);assert r.state('y',False).accepted
  clock=[time.monotonic_ns()];real=r.runtime.validator.validate_scheduled;seen=[]
  class Clock:
   def monotonic_ns(self):return clock[0]
   def __getattr__(self,key):return getattr(time,key)
  def validate(path,origin,deadline_ns):
   seen.append(deadline_ns-clock[0]);cert=real(path,origin,deadline_ns=time.monotonic_ns()+100_000_000)
   clock[0]+=elapsed
   return replace(cert,accepted=cert.accepted and clock[0]<deadline_ns)
  monkeypatch.setattr(module,'time',Clock());monkeypatch.setattr(r.runtime.validator,'validate_scheduled',validate)
  before=r.runtime.plant.data.qpos.copy();ack=r.state('y',True)
  assert ack.accepted==expected
  assert seen==[8_000_000 if policy=='stationary_8ms_10ms_v1'else 16_000_000]
  assert r.runtime.plant.support_enabled==expected and r.s.operator_enabled==expected
  assert (r.runtime.plant.data.qpos==before).all()
  assert r.runtime.stats['jobs']==r.runtime.stats['commits']==0
 finally:r.close()
