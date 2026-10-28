"""Bounded owned-handle exclusion and dynamic snapshots; no freed native calls."""
import ctypes,threading
from types import SimpleNamespace
import numpy as np
import pytest
from teleop_v2.distance_batch import OwnedBodySpatialBox
from teleop_v2.workers import _snapshot
from test_body_geometry import body

def create(g):
 return OwnedBodySpatialBox(g.native,g.model.mj,g.qids,g.first,g.second,g.required,g.levers,
  model_identity=g.model.identity,geometry_identity=g.proof_identity)
def call(o,g,q,c=None,r=None):
 return o.box(g.model.mj,g.scratch,q,q[g.qids]if c is None else c,np.zeros(20)if r is None else r,
  model_identity=g.model.identity,geometry_identity=g.proof_identity)
def result_stub(args):
 ctypes.cast(args[12],ctypes.POINTER(ctypes.c_double)).contents.value=0.
 ctypes.cast(args[13],ctypes.POINTER(ctypes.c_int64)).contents.value=1
 ctypes.cast(args[14],ctypes.POINTER(ctypes.c_int64)).contents.value=1
 return 0

def test_inflight_query_rejects_close_and_second_query_without_wait_or_free(body):
 g,q=body;o=create(g);entered=threading.Event();release=threading.Event();errors=[];destroyed=[]
 actual_destroy=o._destroy
 def block(*args):
  entered.set()
  if not release.wait(2):raise AssertionError('bounded_query_stub_timeout')
  return result_stub(args)
 def destroy(handle):destroyed.append(handle);actual_destroy(handle)
 o._call=block;o._destroy=destroy
 def query():
  try:assert call(o,g,q)[0]
  except BaseException as e:errors.append(e)
 thread=threading.Thread(target=query);thread.start()
 try:
  assert entered.wait(2)
  with pytest.raises(RuntimeError,match='owned_body_box_in_use'):o.close()
  with pytest.raises(RuntimeError,match='owned_body_box_in_use'):call(o,g,q)
  assert not destroyed and o._handle is not None
 finally:
  release.set();thread.join(3)
  assert not thread.is_alive()
  o.close()
 assert not errors and len(destroyed)==1 and o._handle is None
 o.close()

def test_dynamic_source_mutation_after_snapshot_cannot_change_native_arguments(body):
 g,q=body;o=create(g);origin=q.copy();centre=origin[g.qids].copy();radius=np.zeros(20)
 old_origin,old_centre,old_radius=origin.copy(),centre.copy(),radius.copy()
 actual=o._call;seen=[]
 def mutate(*args):
  origin[7]=np.nan;centre[0]=np.nan;radius[0]=np.nan
  assert np.array_equal(args[7],old_origin)and np.array_equal(args[8],old_centre)and np.array_equal(args[9],old_radius)
  assert not any(np.shares_memory(a,b)for a,b in zip(args[7:10],(origin,centre,radius)))
  seen.append(True)
  return actual(*args)
 o._call=mutate
 try:assert call(o,g,origin,centre,radius)[0]and seen
 finally:o.close()

def test_native_call_exception_releases_exclusion_and_preserves_owned_handle(body):
 g,q=body;o=create(g);actual=o._call
 def fail(*args):raise ValueError('declared_call_failure')
 o._call=fail
 try:
  with pytest.raises(ValueError,match='declared_call_failure'):call(o,g,q)
  assert o._handle is not None
  o._call=actual
  assert call(o,g,q)[0]
 finally:o.close()

@pytest.mark.parametrize('field',['_native','_model_signature','_handle'])
def test_wrapper_install_failure_frees_created_handle_once(body,monkeypatch,field):
 g,q=body
 # Establish exact ctypes signatures before wrapping creation/destruction.
 temp=create(g);temp.close()
 library=g.native.library;created=[];destroyed=[]
 real_create=library.v2_owned_body_box_create;real_destroy=library.v2_owned_body_box_destroy
 def allocate(*args):
  h=real_create(*args);created.append(h);return h
 def destroy(h):destroyed.append(h);real_destroy(h)
 facade=SimpleNamespace(v2_owned_body_box_create=allocate,v2_owned_body_box_destroy=destroy,
  v2_owned_body_box=library.v2_owned_body_box)
 class FailInstall(OwnedBodySpatialBox):
  def __setattr__(self,name,value):
   if name==field and value is not None:raise MemoryError('declared_install_failure')
   super().__setattr__(name,value)
 with monkeypatch.context()as m:
  m.setattr(g.native,'library',facade)
  with pytest.raises(MemoryError,match='declared_install_failure'):
   FailInstall(g.native,g.model.mj,g.qids,g.first,g.second,g.required,g.levers,
    model_identity=g.model.identity,geometry_identity=g.proof_identity)
 assert len(created)==len(destroyed)==1 and created==destroyed

def test_native_resource_cannot_become_worker_message_authority(body):
 g,q=body;o=create(g)
 try:
  with pytest.raises(ValueError,match='unsupported_worker_payload'):_snapshot(o)
 finally:o.close()
