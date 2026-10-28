"""Explicit synthetic head camera calibration, derived from measured qpos.

This is a simulation viewing choice, not calibration of physical cameras.
Local viewer/head tracking never changes this mount or its capture anchor.
"""
import hashlib
import json
import math
from types import MappingProxyType

WORLD_MOUNT = 'synthetic-world-mount-v1'
HEAD_CALIBRATION = MappingProxyType({
    'schema': 'synthetic-head-optical-v1',
    'body': 'head_link_1',
    'translation_m': (.04, -.03, .03),
    'downward_pitch_degrees': 65.,
    'optical_axes': 'right, down, forward',
    'scope': 'Explicit synthetic head mount; no physical camera calibration',
})
HEAD_MOUNT = 'synthetic-head-' + hashlib.sha256(
    json.dumps(dict(HEAD_CALIBRATION),sort_keys=True,separators=(',',':')).encode()).hexdigest()

ZED_X_NOMINAL_CALIBRATION=MappingProxyType({
    'schema':'nominal-zed-x-wide-cad-centre-v1','body':'head_link_1',
    'translation_m':(0.,-.031315,.0556),'downward_pitch_degrees':0.,
    'optical_axes':'right, down, forward',
    'scope':'Nominal forward-facing ZED X wide, CAD assembly centre; device eye extrinsics and calibration unverified',
})
ZED_X_NOMINAL_MOUNT='nominal-zed-x-'+hashlib.sha256(json.dumps(dict(ZED_X_NOMINAL_CALIBRATION),sort_keys=True,separators=(',',':')).encode()).hexdigest()
HEAD_MOUNTS=MappingProxyType({HEAD_MOUNT:HEAD_CALIBRATION,ZED_X_NOMINAL_MOUNT:ZED_X_NOMINAL_CALIBRATION})

def mount_for_profile(profile):
    name=profile.raw.get('operator_camera_profile','synthetic-diagnostic-v1')
    if name=='synthetic-diagnostic-v1':return HEAD_MOUNT
    if name=='zed-x-wide-nominal-cad-v1':return ZED_X_NOMINAL_MOUNT
    raise ValueError('unknown_explicit_camera_profile')


def optical_in_head(mount=HEAD_MOUNT):
    import numpy as np
    calibration=HEAD_MOUNTS[mount]
    pitch=math.radians(calibration['downward_pitch_degrees'])
    s,c=math.sin(pitch),math.cos(pitch)
    x,y,z=calibration['translation_m']
    return np.array([[0.,-s,c,x],[-1.,0.,0.,y],[0.,-c,-s,z],[0.,0.,0.,1.]])


def measured_head_camera(position,rotation,mount=HEAD_MOUNT):
    """Compose only the captured measured body transform with fixed extrinsics."""
    import numpy as np
    p,r=np.asarray(position,dtype=float),np.asarray(rotation,dtype=float)
    if (p.shape!=(3,) or r.shape!=(3,3) or not np.isfinite(p).all() or not np.isfinite(r).all()
            or not np.allclose(r.T@r,np.eye(3),atol=1e-10,rtol=0)
            or abs(np.linalg.det(r)-1)>1e-10):
        raise ValueError('qualified measured head transform required')
    body=np.eye(4);body[:3,:3]=r;body[:3,3]=p
    return body@optical_in_head(mount)
