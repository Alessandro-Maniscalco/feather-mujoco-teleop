"""Archive-only bounded diagnostics never rescue an expired result."""
import copy,pickle
from types import SimpleNamespace
import pytest
from teleop_v2 import workers
def attempt():
 return dict(divisor=1,head_velocity_scale=1.,started_ns=100,generation_finished_ns=150,finished_ns=300,deadline_ns=200,proof_queries=37,reason='validation_deadline')
def test_late_attempt_preserves_exact_fixed_fields_without_changing_payload():
 p=dict(accepted=False,attempts=[attempt()]);old=copy.deepcopy(p);r=workers._attempt_diagnostics(p,200)
 assert r['status']=='retained'and r['rows']==p['attempts']and p==old
 r['rows'][0]['proof_queries']=0;assert p==old
@pytest.mark.parametrize('mutation',['type','count','missing','extra','boolean','nonfinite','scale','negative','order','deadline','reason','oversize_reason','unicode_reason','control_reason','custom'])
def test_invalid_or_unbounded_metadata_is_explicit_and_never_serialized(mutation):
 p=dict(attempts=[attempt()]);row=p['attempts'][0]
 if mutation=='type':p['attempts']={}
 elif mutation=='count':p['attempts']*=9
 elif mutation=='missing':row.pop('finished_ns')
 elif mutation=='extra':row['payload']=object()
 elif mutation=='boolean':row['divisor']=True
 elif mutation=='nonfinite':row['head_velocity_scale']=float('nan')
 elif mutation=='scale':row['head_velocity_scale']=.5
 elif mutation=='negative':row['proof_queries']=-1
 elif mutation=='order':row['generation_finished_ns']=301
 elif mutation=='deadline':row['deadline_ns']=201
 elif mutation=='reason':row['reason']=object()
 elif mutation=='oversize_reason':row['reason']='x'*129
 elif mutation=='unicode_reason':row['reason']='é'
 elif mutation=='control_reason':row['reason']='\x00'
 else:p['attempts']=[SimpleNamespace(**row)]
 r=workers._attempt_diagnostics(p,200)
 assert r['status']=='invalid'and r['rows']==[]
 assert len(pickle.dumps(r))<256
def test_absent_metadata_is_not_invented():
 assert workers._attempt_diagnostics(None,200)['status']=='not_provided'
def test_eight_maximum_bounded_rows_fit_metadata_budget():
 import json
 p=dict(attempts=[dict(attempt(),reason='x'*128,started_ns=(1<<63)-4,generation_finished_ns=(1<<63)-3,finished_ns=(1<<63)-1,deadline_ns=(1<<63)-2,proof_queries=(1<<63)-1)for _ in range(8)])
 r=workers._attempt_diagnostics(p,(1<<63)-1);assert r['status']=='retained'
 assert len(json.dumps(r).encode())<4096
class Flag:
 value=False
 def is_set(self):return self.value
class Incoming:
 def __init__(self,job):self.raw=workers._snapshot(job)
 def get(self,timeout):return self.raw
class Outgoing:
 overwrites=0
 def __init__(self,stop):self.stop=stop;self.values=[];self.closed=False
 def put_nowait(self,value):self.values.append(value);self.stop.value=True
 def cancel_join_thread(self):self.closed=True
class Archive:
 def __init__(self):self.rows=[];self.closed=False
 def offer(self,serial,kind,raw,metadata):self.rows.append((serial,kind,raw,copy.deepcopy(metadata)));return True
 def close_producer(self):self.closed=True
@pytest.mark.parametrize('archived',[False,True])
def test_real_worker_loop_retains_late_summary_but_same_expired_envelope(monkeypatch,archived):
 now=[100];monkeypatch.setattr(workers.time,'monotonic_ns',lambda:now[0]);cpu=iter([7,8])
 def processor():
  assert archived
  return next(cpu)
 monkeypatch.setattr(workers,'_processor',processor)
 def factory():
  def compute(payload):now[0]=300;return dict(accepted=True,attempts=[attempt()])
  return compute
 stop=Flag();out=Outgoing(stop);archive=Archive()if archived else None
 workers._run(factory,(),Incoming(workers.Job('job',200,{})),out,SimpleNamespace(set=lambda:None),stop,SimpleNamespace(value=0),SimpleNamespace(value=b''),SimpleNamespace(value=0),archive)
 result=pickle.loads(out.values[0][-1])
 assert result.error=='expired_during_work'and result.payload is None
 assert (result.started_ns,result.finished_ns,result.deadline_ns)==(100,300,200)and out.closed
 if archived:
  _,kind,raw,metadata=archive.rows[-1];assert kind=='result'and pickle.loads(raw)==result and archive.closed
  assert metadata['compute_start_cpu']==7 and metadata['compute_finish_cpu']==8
  assert metadata['attempts_before_expiry']['rows']==[attempt()]

@pytest.mark.parametrize('number',[0,7,4095,None,-1,4096,True])
def test_owned_cpu_location_is_bounded_and_absence_explicit(monkeypatch,number):
 monkeypatch.setattr(workers,'_processor_reader',lambda:None if number is None else lambda:number)
 assert workers._processor()==(number if type(number)is int and 0<=number<4096 else None)

@pytest.mark.parametrize("error",[OSError,ValueError,RuntimeError])
def test_cpu_observation_failure_is_absent_metadata_not_worker_failure(monkeypatch,error):
 def fail():raise error("unavailable")
 monkeypatch.setattr(workers,"_processor_reader",lambda:fail)
 assert workers._processor()is None
