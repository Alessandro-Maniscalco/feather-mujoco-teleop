"""Controlled direct BaseException tests against real owner and preview."""
from types import SimpleNamespace as NS
import sys
import pytest
import preview
from test_runtime import rig
from test_preview_partial_startup import staged,read

def setup(owner,m,at):
 attempts=[];interrupt=KeyboardInterrupt('injected_cleanup_interrupt:'+at)
 native=owner.native;actual_close=native.close
 def native_close():
  attempts.append('native')
  if at=='native':raise interrupt
  actual_close()
 def component(name,value):
  def close():
   attempts.append(name)
   if at==name:raise interrupt
   return value
  return NS(close=close)
 m.setattr(native,'close',native_close)
 m.setattr(owner,'arm_recovery',component('recovery',{'complete':True}))
 m.setattr(owner,'workers',{'left':component('left',{'exit_code':0,'forced':False}), 'right':component('right',{'exit_code':0,'forced':False})})
 m.setattr(owner,'collision_monitor',component('collision',{'exit_code':0,'forced':False}))
 return attempts,interrupt,native,actual_close

def release_known(at,native,actual_close):
 # Only this test knows that its native interruption preceded destruction.
 if at=='native' and native.driver.ctx:actual_close()

@pytest.mark.parametrize('at',['native','recovery','left','collision'])
def test_real_owner_continues_after_interruption_and_no_native_retry(rig,monkeypatch,at):
 owner,_=rig
 with monkeypatch.context() as m:
  attempts,interrupt,native,actual_close=setup(owner,m,at)
  try:
   with pytest.raises(KeyboardInterrupt) as caught:owner.close()
   assert caught.value is interrupt
   assert attempts==['native','recovery','left','right','collision']
   assert owner.closed and owner.cleanup['cleanup_status']=='incomplete' and owner.cleanup['unattempted']==[]
   expected={'native':'native_context','recovery':'arm_recovery','left':'left','collision':'collision'}[at]
   assert owner.cleanup[expected]=={'status':'uncertain_not_retried','error':repr(interrupt)}
   assert owner.close() is owner.cleanup and attempts==['native','recovery','left','right','collision']
   print('interrupted_owner',at,owner.cleanup)
  finally:release_known(at,native,actual_close)

def setup_preview(owner,staged,m):
 m.setattr(sys.modules['runtime'],'MinimalRuntime',lambda *a,**kw:owner)
 m.setattr(sys.modules['records'],'MINIMAL_MOTION_POLICIES',{owner.configuration.motion_policy})
 m.setattr(owner.supervisor,'connect',lambda *a,**kw:True)
 m.setattr(owner.supervisor,'stop',lambda *a,**kw:True)
 m.setattr(owner,'at_rest',lambda *a:True)

@pytest.mark.parametrize('primary',[False,True])
def test_real_preview_preserves_primary_and_receipt_after_owner_interruption(rig,staged,monkeypatch,primary):
 owner,_=rig
 with monkeypatch.context() as m:
  attempts,interrupt,native,actual_close=setup(owner,m,'native');setup_preview(owner,staged,m)
  original=ValueError('original_preview_loop_failure')
  def step(**kwargs):
   if primary:raise original
   return dict(fake_metric=1)
  m.setattr(owner,'step',step)
  try:
   with pytest.raises(BaseException) as caught:preview.main()
   assert caught.value is (original if primary else interrupt)
   result=read(staged)
   assert attempts==['native','recovery','left','right','collision']
   assert result['workers']['cleanup_status']=='incomplete'
   assert result['workers']['native_context']['error']==repr(interrupt)
   assert 'workers:'+repr(interrupt) in result['cleanup_errors']
   assert {'records','recorder','journals'}.issubset(staged.closed)
   if primary:assert result['error']==repr(original)
   print('interrupted_preview',primary,result['cleanup_errors'],result.get('error'))
  finally:release_known('native',native,actual_close)

@pytest.mark.parametrize('preview_primary',[None,False,True])
def test_ordinary_close_error_then_interrupt_keeps_both(rig,staged,monkeypatch,preview_primary):
 owner,_=rig
 with monkeypatch.context() as m:
  attempts,interrupt,native,actual_close=setup(owner,m,'recovery')
  ordinary=RuntimeError('native_failed_before_destroy')
  def fail_native():attempts.append('native');raise ordinary
  m.setattr(native,'close',fail_native)
  original=ValueError('original_preview_loop_failure')
  try:
   if preview_primary is None:
    with pytest.raises(RuntimeError) as caught:owner.close()
    assert caught.value is ordinary
   else:
    setup_preview(owner,staged,m)
    def step(**kwargs):
     if preview_primary:raise original
     return dict(fake_metric=1)
    m.setattr(owner,'step',step)
    with pytest.raises(BaseException) as caught:preview.main()
    assert caught.value is (original if preview_primary else interrupt)
    result=read(staged)
    assert result['workers']['cleanup_status']=='incomplete'
    assert 'workers:'+repr(ordinary) in result['cleanup_errors']
    assert {'records','recorder','journals'}.issubset(staged.closed)
   assert attempts==['native','recovery','left','right','collision']
   assert [error for _,error in owner._cleanup_exceptions]==[ordinary,interrupt]
   assert owner._cleanup_exception is ordinary
   assert owner.close() is owner.cleanup and len(attempts)==5
   print('ordinary_then_interrupt',preview_primary,owner.cleanup)
  finally:
   if native.driver.ctx:actual_close()

def test_reentrant_close_sees_explicit_in_progress_receipt(rig,monkeypatch):
 owner,_=rig
 with monkeypatch.context() as m:
  attempts,interrupt,native,actual_close=setup(owner,m,'native')
  def interrupted():
   attempts.append('native');receipt=owner.close()
   assert receipt['cleanup_status']=='in_progress'
   assert receipt['native_context']['status']=='close_in_progress'
   assert receipt['unattempted']==['arm_recovery','left','right','collision']
   raise interrupt
  m.setattr(native,'close',interrupted)
  try:
   with pytest.raises(KeyboardInterrupt) as caught:owner.close()
   assert caught.value is interrupt and owner.cleanup['cleanup_status']=='incomplete'
   assert attempts==['native','recovery','left','right','collision']
  finally:release_known('native',native,actual_close)

@pytest.mark.parametrize('primary',[False,True])
def test_preview_recorder_interrupt_does_not_skip_journals(staged,monkeypatch,primary):
 original=ValueError('original_preview_loop_failure');interrupt=KeyboardInterrupt('recorder_close_interrupt')
 factory=sys.modules['teleop_v2.stream_recording'].StreamingRecorder
 def recorder(*args,**kwargs):
  instance=factory(*args,**kwargs)
  def fail():staged.closed.append('recorder_interrupt');raise interrupt
  instance.close=fail
  return instance
 monkeypatch.setattr(sys.modules['teleop_v2.stream_recording'],'StreamingRecorder',recorder)
 def step(**kwargs):
  if primary:raise original
  return dict(fake_metric=1)
 monkeypatch.setattr(staged.runtime,'step',step)
 with pytest.raises(BaseException) as caught:preview.main()
 assert caught.value is (original if primary else interrupt)
 result=read(staged)
 assert 'recorder:'+repr(interrupt) in result['cleanup_errors']
 assert 'journals' in staged.closed
 if primary:assert result['error']==repr(original)
 print('recorder_interrupted',primary,result['cleanup_errors'])

def test_native_interrupt_after_destroy_never_retries(rig,monkeypatch):
 owner,_=rig
 with monkeypatch.context() as m:
  attempts,interrupt,native,actual_close=setup(owner,m,'native')
  def interrupted():
   attempts.append('native');actual_close();raise interrupt
  m.setattr(native,'close',interrupted)
  with pytest.raises(KeyboardInterrupt) as caught:owner.close()
  assert caught.value is interrupt and native.driver.ctx is None
  assert attempts==['native','recovery','left','right','collision']
  assert owner.cleanup['native_context']['status']=='uncertain_not_retried'
  assert owner.close() is owner.cleanup and len(attempts)==5

def test_original_loop_interrupt_survives_cleanup_interrupt(rig,staged,monkeypatch):
 owner,_=rig
 with monkeypatch.context() as m:
  attempts,interrupt,native,actual_close=setup(owner,m,'native');setup_preview(owner,staged,m)
  original=KeyboardInterrupt('original_preview_loop_interrupt')
  def step(**kwargs):raise original
  m.setattr(owner,'step',step)
  try:
   with pytest.raises(KeyboardInterrupt) as caught:preview.main()
   assert caught.value is original and attempts==['native','recovery','left','right','collision']
   result=read(staged);assert result['error']==repr(original)
   assert result['workers']['native_context']['error']==repr(interrupt)
   assert 'journals' in staged.closed
  finally:release_known('native',native,actual_close)
