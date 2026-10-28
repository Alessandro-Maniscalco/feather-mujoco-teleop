"""Real preview and owner reentrant cleanup receipt probes with inert peers."""
import pytest
import preview
from test_runtime import rig
from test_preview_partial_startup import staged,read
from test_owner_cleanup_interrupt import setup_preview

def test_real_owner_reentrant_inprogress_receipt_is_not_clean(rig,staged,monkeypatch):
 owner,_=rig;native=owner.native;actual_close=native.close;observed=[]
 with monkeypatch.context() as m:
  setup_preview(owner,staged,m);m.setattr(owner,'step',lambda **kw:dict(fake_metric=1))
  def close_with_reentrant_preview():
   try:observed.append((preview.main(),read(staged)))
   finally:actual_close()
  m.setattr(native,'close',close_with_reentrant_preview)
  owner.close()
 assert len(observed)==1
 code,result=observed[0]
 assert result['workers']['cleanup_status']=='in_progress'
 assert result['workers']['native_context']['status']=='close_in_progress'
 assert 'cleanup_failures' not in result['workers']
 assert code==1 and 'workers:cleanup_status:in_progress' in result['cleanup_errors']
 assert {'records','recorder','journals'}.issubset(staged.closed)
 print('actual_reentrant_preview',code,result['workers'],result['cleanup_errors'])

@pytest.mark.parametrize('status',['incomplete','unrecognized',None])
def test_prior_interrupted_receipt_never_presents_clean(rig,staged,monkeypatch,status):
 owner,_=rig;native=owner.native
 with monkeypatch.context() as m:
  setup_preview(owner,staged,m);m.setattr(owner,'step',lambda **kw:dict(fake_metric=1))
  m.setattr(owner,'closed',True);m.setattr(owner,'cleanup',{'cleanup_status':status,'unattempted':['right']},raising=False)
  try:
   code=preview.main();result=read(staged)
   assert result['workers']['cleanup_status']==status
   assert code==1 and 'workers:cleanup_status:'+str(status) in result['cleanup_errors']
   assert {'records','recorder','journals'}.issubset(staged.closed)
  finally:
   native.close();owner.native=None
