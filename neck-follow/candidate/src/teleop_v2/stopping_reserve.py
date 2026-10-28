"""Conservative finite-jerk reference stopping sets, without motion authority.

Reaction position/velocity intervals include arbitrary bounded acceleration/jerk
and the declared reference speed cap. The subsequent original analytic brake
cancels acceleration, then stops; no instantaneous-deceleration assumption.
Measured tracking/effort and continued tracking qualification remain separate.
"""
from dataclasses import dataclass
import math
import numpy as np


def brake_box(vl,vh,al,ah,A,J):
    """Same signed brake algebra as original brake_box; bounded scalar loop.

    Small20-axis vectors otherwise pay many NumPy dispatches. The original
    implementation remains the independent offline regression oracle.
    """
    arrays=tuple(np.asarray(x,dtype=float)for x in(vl,vh,al,ah,A,J))
    n=arrays[0].size
    if not 1<=n<=20 or any(x.shape!=(n,)for x in arrays):raise ValueError('bounded_matching_brake_vectors')
    vl,vh,al,ah,A,J=arrays
    rows=[]
    for v0,v1,a0,a1,cap,jerk in zip(vl,vh,al,ah,A,J):
        v0,v1,a0,a1,cap,jerk=map(float,(v0,v1,a0,a1,cap,jerk))
        if not all(map(math.isfinite,(v0,v1,a0,a1,cap,jerk)))or v0>v1 or a0>a1 or cap<=0 or jerk<=0 or a0 < -cap-1e-9 or a1>cap+1e-9:raise ValueError('finite_ordered_brake_intervals')
        def stop_time(x):
            x=abs(x)
            return 2*math.sqrt(x/jerk)if x<=cap*cap/jerk else x/cap+cap/jerk
        signs=[]
        for sign in(1.,-1.):
            if (a1<0 if sign>0 else a0>0):continue
            low=max(0.,a0 if sign>0 else -a1);high=max(0.,a1 if sign>0 else -a0)
            tl,th=low/jerk,high/jerk;products=(v0*tl,v0*th,v1*tl,v1*th);cl,ch=min(products),max(products)
            if sign>0:
                bl=v0+low*low/(2*jerk);bh=v1+high*high/(2*jerk);cl+=low**3/(3*jerk**2);ch+=high**3/(3*jerk**2)
            else:
                bl=v0-high*high/(2*jerk);bh=v1-low*low/(2*jerk);cl-=high**3/(3*jerk**2);ch-=low**3/(3*jerk**2)
            inc=v0>=0 and bl>=0;dec=v1<=0 and bh<=0
            il=0. if inc else min(0.,cl)if dec else min(v0,bl,0.)*th
            ih=0. if dec else max(0.,ch)if inc else max(v1,bh,0.)*th
            t0,t1=stop_time(bl),stop_time(bh);dl=.5*bl*t0;dh=.5*bh*t1
            signs.append((min(il,cl+min(0.,dl),0.),max(ih,ch+max(0.,dh),0.),th+max(t0,t1),max(abs(v0),abs(v1),abs(bl),abs(bh))))
        if not signs:raise ValueError('no_finite_brake_sign')
        rows.append((min(x[0]for x in signs),max(x[1]for x in signs),max(x[2]for x in signs),max(x[3]for x in signs)))
    return tuple(np.asarray(x)for x in zip(*rows))

@dataclass(frozen=True)
class StoppingSet:
    lower: np.ndarray
    upper: np.ndarray
    brake_time: np.ndarray
    brake_travel: np.ndarray
    total_travel: np.ndarray
    peak_velocity: np.ndarray
    immediate_bounds: tuple=()

def vector(value,n,name):
    x=np.asarray(value,dtype=float)
    if x.shape!=(n,)or not np.isfinite(x).all():raise ValueError('finite_'+name)
    return x

def stopping_set(position,velocity,acceleration,profile,*,reaction_s=0.,ordinary_mask=None):
    n=len(profile.names);q=vector(position,n,'position');v=vector(velocity,n,'velocity');a=vector(acceleration,n,'acceleration')
    A=profile.reference_acceleration;J=profile.reference_jerk;V=profile.reference_velocity
    if type(reaction_s)not in(int,float)or not math.isfinite(reaction_s)or not 0<=reaction_s<=.065:raise ValueError('declared_reaction_at_most65ms')
    if np.any(abs(a)>A+1e-10)or np.any(abs(v)>profile.motion_velocity+1e-10):raise ValueError('state_has_no_bounded_brake')
    mask=np.ones(n,dtype=bool) if ordinary_mask is None else np.asarray(ordinary_mask)
    if mask.shape!=(n,) or mask.dtype!=np.dtype(bool):raise ValueError('explicit_axis_phase_mask')
    t=float(reaction_s)*mask
    if np.any((t>0)&(abs(v)>V+1e-10)):raise ValueError('reaction_requires_speed_bounded_ordinary_reference')
    # Intersection of acceleration-cap and jerk-integral endpoint bounds.
    vl=np.maximum(v-A*t,v+a*t-.5*J*t*t);vh=np.minimum(v+A*t,v+a*t+.5*J*t*t)
    vl=np.where(t>0,np.maximum(vl,-V),vl);vh=np.where(t>0,np.minimum(vh,V),vh)
    al=np.where(t>0,np.maximum(-A,a-J*t),a);ah=np.where(t>0,np.minimum(A,a+J*t),a)
    # Every reaction position lies in this signed integral rectangle. Speed
    # cap intersects it without assuming a particular future target/jerk.
    ql=np.minimum(0.,v*t)-.5*A*t*t;qh=np.maximum(0.,v*t)+.5*A*t*t
    ql=np.where(t>0,np.maximum(ql,-V*t),ql);qh=np.where(t>0,np.minimum(qh,V*t),qh)
    dl,dh,dt,peak=brake_box(vl,vh,al,ah,A,J)
    low=q+np.minimum(ql,ql+dl);high=q+np.maximum(qh,qh+dh)
    # Immediate interruption is also an allowed outcome of a delayed-pursuit
    # reservation. Preserve it explicitly, including acceleration cancellation.
    il,ih,it,ip=brake_box(v,v,a,a,A,J) if np.any(t) else (dl,dh,dt,peak)
    low=np.minimum(low,q+il);high=np.maximum(high,q+ih)
    dt=np.maximum(dt,it);peak=np.maximum(peak,ip)
    dl=np.minimum(dl,il);dh=np.maximum(dh,ih)
    eps=32*np.finfo(float).eps*(1+abs(q)+np.maximum(abs(low),abs(high)))
    return StoppingSet(low-eps,high+eps,dt,np.maximum(abs(dl),abs(dh)),np.maximum(q-low,high-q)+eps,peak,(q+il-eps,q+ih+eps,it,np.maximum(abs(il),abs(ih)),np.maximum(abs(il),abs(ih))+eps,ip))

def transition_valid(current,next_state,profile,dt=.002):
    if type(dt)not in(int,float)or dt!=.002:return False
    try:
        q,v,a=(vector(getattr(current,k),20,k)for k in('position','velocity','acceleration'))
        p,w,b=(vector(getattr(next_state,k),20,'next_'+k)for k in('position','velocity','acceleration'))
    except(ValueError,TypeError,AttributeError):return False
    J=profile.reference_jerk;tol=2e-10
    return bool(np.all(abs(b-a)<=J*dt+tol)and np.all(abs(w-v-a*dt)<=.5*J*dt*dt+tol)and np.all(abs(p-q-v*dt-.5*a*dt*dt)<=J*dt**3/6+tol))
