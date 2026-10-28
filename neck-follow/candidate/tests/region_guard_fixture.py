from pathlib import Path
from dataclasses import replace
import numpy as np
from teleop_v2.model import PROJECT
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_dynamics import DynamicsLimits
from teleop_v2.qualified_region import RegionCertificate,GuardContext
from teleop_v2.region_stopping_guard import RegionGuard
from teleop_v2.motion import JointState

def objects(reaction=.065,levers=None,margins=None):
 p=BodyMotionProfile.load(PROJECT/'profiles/body-motion-owner40-v070-prospective.json');w=DynamicsLimits.load(PROJECT/'profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json').wheels;q=(p.lower+p.upper)/2;ctx=GuardContext(*[str(i)*64 for i in range(1,8)]);ctx=replace(ctx,limits=p.identity);origin=np.zeros(30);origin[3]=1;ids=tuple(range(10,30));origin[list(ids)]=q
 L=np.zeros((1,20))if levers is None else np.asarray(levers,dtype=float);M=np.full((1,len(L)),10.)if margins is None else np.asarray(margins,dtype=float)
 cert=RegionCertificate(ctx,q[None,:],np.full((1,20),10.),M,L,origin,ids,.0002,.0006,p.tracking_error,'a'*64,dict(wheel_limits_identity=w.identity,reaction_s=reaction,assurance='SYNTHETIC UNIT GEOMETRY ONLY; not a model qualification.'))
 guard=RegionGuard(cert,p,w,expected_context=ctx);state=JointState.create(q);wheel=JointState.create(np.zeros(3));return p,w,q,ctx,origin,cert,guard,state,wheel

def call(guard,state,wheel,origin,ctx,**kw):
 args=dict(wheel_reference=wheel,measured_wheels=wheel,next_wheels=wheel,origin_qpos=origin,now_ns=1000000000,measurement_ns=1000000000,context=ctx)
 args.update(kw);measured=args.pop('measured',state);next_state=args.pop('next_reference',state)
 return guard.assess(state,measured,next_state,**args)
