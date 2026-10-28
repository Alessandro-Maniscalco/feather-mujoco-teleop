"""Exact fixed-layout physics evidence. Array copies freeze before publication."""
import numpy as np
MODES={'hold':0,'pursuit':1,'braking':2}
# All integer times are original nanoseconds; float64 is never rounded to JSON.
AUTHORITY=('mode','deadline_ns','original_ns','earliest_ns','latest_ns','proof_expires_ns','budget_ns','commits','clock_bytes')
def dtype_for(nq,nv):
 if type(nq)is not int or type(nv)is not int or not 1<=nq<=256 or not 1<=nv<=256:raise ValueError('bounded_model_record_dimensions')
 return np.dtype([('times','<i8',(2,)),('authority','<i8',(3,9)),('clock','S256',(3,)),('measured','<f8',(5,14)),('reference','<f8',(3,14)),('neck','<f8',(7,2)),('qpos','<f8',(nq,)),('qvel','<f8',(nv,)),('qacc','<f8',(nv,))],align=False)

def decode(raw,nq,nv):
 dtype=dtype_for(nq,nv)
 if len(raw)!=dtype.itemsize:raise ValueError('exact_physics_record_size_required')
 r=np.frombuffer(raw,dtype=dtype,count=1)[0]
 references=tuple(tuple(r['reference'][i,j:j+7]for i in range(3))for j in (0,7));authority=[];budgets=[];head_source=None
 for i,row in enumerate(r['authority']):
  mode,deadline,original,early,late,expiry,budget,commits,size=map(int,row)
  if mode not in (0,1,2)or not 0<=size<=256:raise ValueError('physics_authority_record')
  source=None if original<0 else dict(clock_epoch=bytes(r['clock'][i]).ljust(size,b'\0').decode('utf8'),original_ns=original,earliest_ns=early,latest_ns=late,proof_expires_ns=expiry)
  if i<2:authority.append((('hold','pursuit','braking')[mode],deadline,source,commits));budgets.append(None if budget<0 else budget)
  else:head_source=source
 mode,deadline,_,_,_,_,budget,_,_=map(int,r['authority'][2]);n=r['neck']
 return dict(original_ns=int(r['times'][0]),simulation_time_ns=int(r['times'][1]),authority=authority,budget_ns=budgets,measured=tuple(r['measured']),reference=references,qpos=r['qpos'],qvel=r['qvel'],qacc=r['qacc'],
  neck=dict(position=n[0],velocity=n[1],acceleration=n[2],effort=n[3],reference=tuple(n[4:7]),mode=('hold','pursuit','braking')[mode],deadline_ns=deadline,budget_ns=None if budget<0 else budget,source=head_source))
