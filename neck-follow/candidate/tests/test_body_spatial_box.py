"""An obstacle inside a body-axis box must not be missed between samples."""
from pathlib import Path
import json
import time
import mujoco
import numpy as np
import pytest
from teleop_v2.distance_batch import load_if_built, NativeDistanceBatch
from teleop_v2.model import PROJECT


@pytest.fixture(scope='module')
def fixture():
    bodies = ''.join(f'<body><inertial pos="0 0 0" mass=".1" diaginertia=".001 .001 .001"/>'
        f'<joint name="axis{i}" type="slide" axis="1 0 0" range="-1 1"/>' for i in range(20))
    xml = ('<mujoco><worldbody><geom name="obstacle" type="sphere" size=".05" pos="1.2 0 0"/>'
           + bodies + '<geom name="moving" type="sphere" size=".05" pos="1 0 0"/>'
           + '</body>' * 20 + '</worldbody></mujoco>')
    m = mujoco.MjModel.from_xml_string(xml)
    native = load_if_built()
    assert native is not None and native.body_spatial_function is not None, 'Build the declared native source before qualification'
    return m, native


def args(m, radius=None):
    return dict(origin=np.zeros(20), qids=np.arange(20), first=np.array([0]), second=np.array([1]),
        base=np.array([.01]), levers=np.ones((1,20)), centre=np.zeros(20),
        radius=np.zeros(20) if radius is None else radius)


@pytest.mark.parametrize('axis', [0, 13, 16, 17, 18, 19])
def test_collision_inside_each_added_axis_is_detected_with_safe_endpoints(fixture, axis):
    m, native = fixture
    data = mujoco.MjData(m)
    for offset in (-.4, 0., .4):
        data.qpos[:] = 0
        data.qpos[axis] = offset
        mujoco.mj_kinematics(m, data)
        assert mujoco.mj_geomDistance(m, data, 0, 1, .5, None) >= .01
    radius = np.zeros(20)
    radius[axis] = .4
    accepted, _, _, receipt = native.body_spatial_box(m, data, **args(m,radius))
    assert not accepted and receipt['point_failure_pair'] == [0,1]


def test_empty_motion_box_and_small_full_box_are_certified(fixture):
    m, native = fixture
    for radius in (np.zeros(20), np.full(20,.001)):
        assert native.body_spatial_box(m,mujoco.MjData(m),**args(m,radius))[0]


def test_old_and_new_specializations_agree_for_padded_sixteen_axis_obligations(fixture):
    m, native = fixture
    for extent in (0., .001, .003, .02, .4):
        full = args(m)
        full['radius'][:16] = extent
        short = {k:v for k,v in full.items()}
        for name in ('qids','centre','radius'):
            short[name] = full[name][:16]
        short['levers'] = full['levers'][:,:16]
        old = native.spatial_box(m,mujoco.MjData(m),**short,policy='factorized_pair_cartesian_v1')
        new = native.body_spatial_box(m,mujoco.MjData(m),**full)
        assert old[:3] == new[:3]
        assert old[3]['cells'] == new[3]['cells']
        assert old[3]['exhausted'] == new[3]['exhausted']


@pytest.mark.parametrize('bad', ['duplicate','bad_index','negative','nan_origin','nan_lever','short'])
def test_invalid_geometry_cannot_be_certified(fixture, bad):
    m, native = fixture
    a = args(m)
    if bad=='duplicate': a['qids'][-1]=a['qids'][0]
    elif bad=='bad_index': a['qids'][-1]=m.nq
    elif bad=='negative': a['radius'][-1]=-.001
    elif bad=='nan_origin': a['origin'][0]=np.nan
    elif bad=='nan_lever': a['levers'][0,-1]=np.nan
    elif bad=='short': a['radius']=np.zeros(16)
    with pytest.raises(ValueError):
        native.body_spatial_box(m,mujoco.MjData(m),**a)


def test_original_deadline_is_binding(fixture):
    m, native = fixture
    accepted, _, _, receipt = native.body_spatial_box(m,mujoco.MjData(m),**args(m),
        deadline_ns=time.monotonic_ns()-1)
    assert not accepted and receipt['exhausted'] and receipt['cells']==0
