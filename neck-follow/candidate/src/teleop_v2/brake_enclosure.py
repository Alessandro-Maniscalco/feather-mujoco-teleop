"""Signed interval brake bounds for a complete Cartesian reference enclosure.

Each initial acceleration sign is bounded separately. Cancellation velocity is
monotone, and the remaining zero-acceleration brake has monotone displacement.
Time-local state boxes are UNIONED per axis, then their full Cartesian product
is returned. No time-local geometric checks can grant acceptance.
"""
import math
import time
import numpy as np

def stopping_time(v,acceleration,jerk):
    v=np.abs(v)
    return np.where(v<=acceleration**2/jerk,2*np.sqrt(v/jerk),v/acceleration+acceleration/jerk)

def brake_box(vlow,vhigh,alow,ahigh,acceleration,jerk):
    arrays=tuple(np.asarray(x,dtype=float) for x in (vlow,vhigh,alow,ahigh,acceleration,jerk))
    vl,vh,al,ah,A,J=arrays
    # The algebra is independent per coordinate, including the prismatic
    # torso. Keep a finite bound covering the explicit whole-body20 ABI.
    if (len({x.shape for x in arrays})!=1 or vl.ndim!=1 or not 1<=vl.size<=20 or
            not all(np.isfinite(x).all() for x in arrays) or
            np.any(vl>vh) or np.any(al>ah) or np.any(A<=0) or np.any(J<=0) or
            np.any(al < -A-1e-9) or np.any(ah > A+1e-9)):
        raise ValueError('finite ordered bounded state intervals required')
    return _brake_arrays(arrays)

def _brake_arrays(arrays):
    """Same coordinate-independent algebra on validated one/two-dimensional arrays."""
    vl,vh,al,ah,A,J=arrays
    result=[]
    for sign in (1.,-1.):
        valid=ah>=0 if sign>0 else al<=0
        low=np.maximum(0.,al if sign>0 else -ah)
        high=np.maximum(0.,ah if sign>0 else -al)
        tlo,thi=low/J,high/J
        products=np.stack((vl*tlo,vl*thi,vh*tlo,vh*thi))
        cancel_low,cancel_high=np.min(products,axis=0),np.max(products,axis=0)
        if sign>0:
            after_low=vl+low**2/(2*J);after_high=vh+high**2/(2*J)
            cancel_low+=low**3/(3*J**2);cancel_high+=high**3/(3*J**2)
        else:
            after_low=vl-high**2/(2*J);after_high=vh-low**2/(2*J)
            cancel_low-=high**3/(3*J**2);cancel_high-=low**3/(3*J**2)
        increasing=(vl>=0)&(after_low>=0)
        decreasing=(vh<=0)&(after_high<=0)
        # If every possible velocity keeps one sign, cancellation positions
        # lie between the initial and endpoint positions. Otherwise integrate
        # its signed velocity rectangle through the largest cancellation time.
        interior_low=np.minimum(np.minimum(vl,after_low),0.)*thi
        interior_high=np.maximum(np.maximum(vh,after_high),0.)*thi
        interior_low=np.where(increasing,0.,np.where(decreasing,np.minimum(0.,cancel_low),interior_low))
        interior_high=np.where(decreasing,0.,np.where(increasing,np.maximum(0.,cancel_high),interior_high))
        distance_low=.5*after_low*stopping_time(after_low,A,J)
        distance_high=.5*after_high*stopping_time(after_high,A,J)
        lower=np.minimum(np.minimum(interior_low,cancel_low+np.minimum(0.,distance_low)),0.)
        upper=np.maximum(np.maximum(interior_high,cancel_high+np.maximum(0.,distance_high)),0.)
        duration=thi+np.maximum(stopping_time(after_low,A,J),stopping_time(after_high,A,J))
        peak=np.maximum.reduce((abs(vl),abs(vh),abs(after_low),abs(after_high)))
        result.append((np.where(valid,lower,np.inf),np.where(valid,upper,-np.inf),
            np.where(valid,duration,0.),np.where(valid,peak,0.)))
    bounds=(np.minimum(result[0][0],result[1][0]),np.maximum(result[0][1],result[1][1]),
        np.maximum(result[0][2],result[1][2]),np.maximum(result[0][3],result[1][3]))
    if not all(np.isfinite(value).all() for value in bounds):
        raise ValueError('nonfinite_brake_enclosure')
    return bounds

def cartesian_enclosure(path,horizon,profile,*,interval_s=.02,deadline_ns=None):
    if (not math.isfinite(horizon) or not 0<=horizon<=path.duration or
            not math.isfinite(interval_s) or not 0<interval_s<=.05):
        raise ValueError('finite polynomial interval required')
    count=max(1,math.ceil(horizon/interval_s))
    if count>256:
        raise ValueError('finite_brake_enclosure_interval_budget')
    if not 1<=len(path.axes)<=20:
        raise ValueError('finite ordered bounded state intervals required')
    rectangles=[]
    for n in range(count):
        if deadline_ns is not None and time.monotonic_ns()>=deadline_ns:
            raise TimeoutError('validation_deadline')
        start,end=horizon*n/count,horizon*(n+1)/count
        # Exact signed extrema of the constant-jerk phases include every
        # phase endpoint and interior velocity critical point. Unlike a
        # midpoint +/-integral rectangle, this never invents the opposite
        # acceleration sign during a wholly decelerating interval.
        rectangles.append(path.extrema(start,end,signed=True))
    # Keep the exact original extrema for every interval and axis. The
    # independent brake algebra broadcasts across these bounded rectangles;
    # the final union still covers the ENTIRE horizon's Cartesian product.
    boxes=np.array(rectangles)
    qlow,qhigh,vlow,vhigh,alow,ahigh,_=np.moveaxis(boxes,1,0)
    A=np.broadcast_to(profile.reference_acceleration,vlow.shape)
    J=np.broadcast_to(profile.reference_jerk,vlow.shape)
    if (not np.isfinite(boxes).all()or not np.isfinite(A).all()or not np.isfinite(J).all()or
            np.any(vlow>vhigh)or np.any(alow>ahigh)or np.any(A<=0)or np.any(J<=0)or
            np.any(alow < -A-1e-9)or np.any(ahigh>A+1e-9)):
        raise ValueError('finite ordered bounded state intervals required')
    dl,dh,dt,peak=_brake_arrays((vlow,vhigh,alow,ahigh,A,J))
    lower=np.min(qlow+dl,axis=0);upper=np.max(qhigh+dh,axis=0)
    max_time=np.max(dt,axis=0);max_travel=np.max(np.maximum(abs(dl),abs(dh)),axis=0)
    max_velocity=np.max(peak,axis=0)
    if deadline_ns is not None and time.monotonic_ns()>=deadline_ns:
        raise TimeoutError('validation_deadline')
    # Additional outward numerical headroom, never a smaller safety margin.
    return lower-1e-12,upper+1e-12,max_time,max_travel,max_velocity
