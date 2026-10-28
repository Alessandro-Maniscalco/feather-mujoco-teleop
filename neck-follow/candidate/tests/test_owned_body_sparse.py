"""Sparse owned lever arithmetic preserves dense proof order and every rejection."""
import ctypes,hashlib,pickle,time
import mujoco
import numpy as np
import pytest
from teleop_v2.model import PROJECT
from teleop_v2.distance_batch import NativeDistanceBatch,OwnedBodySpatialBox
from test_owned_body_constants import collision_fixture

@pytest.fixture(scope="module")
def backends(collision_fixture):
    model,current,q,_,mid,gid=collision_fixture
    path=PROJECT/"qualification/build/distance-9f6ff4624484c47d6769-3.14.0.so"
    assert hashlib.sha256(path.read_bytes()).hexdigest()=="81f5a1fa1588821d65b8ae6c27555e8cbae2649ca02ddc94bce5cdbba8fb383c"
    assert path!=current.path,"This regression requires the current sparse build and immutable dense oracle"
    return model,(NativeDistanceBatch(path),current),q,mid,gid

def make(backends,base,levers):
    model,natives,q,mid,gid=backends
    return [OwnedBodySpatialBox(n,model,np.arange(7,27),np.array([0]),np.array([1]),
        np.array([base]),np.asarray(levers).reshape(1,20),model_identity=mid,geometry_identity=gid)for n in natives]

def call(backends,owner,radius,**kw):
    model,_,q,mid,gid=backends
    return owner.box(kw.pop("model",model),kw.pop("data",mujoco.MjData(model)),kw.pop("origin",q),
        kw.pop("centre",np.zeros(20)),radius,model_identity=kw.pop("model_identity",mid),
        geometry_identity=kw.pop("geometry_identity",gid),**kw)

@pytest.mark.parametrize("base",[0.,-0.,1e-300,.01])
@pytest.mark.parametrize("axis",range(20))
def test_each_sparse_axis_retains_hidden_collision_and_signed_zero_base(backends,base,axis):
    levers=np.zeros(20);levers[::2]=-0.;levers[axis]=1.
    radius=np.zeros(20);radius[axis]=.4
    owners=make(backends,base,levers)
    try:
        values=[call(backends,o,radius)for o in owners]
        assert pickle.dumps(values[0],protocol=5)==pickle.dumps(values[1],protocol=5)
        if base==.01:
            assert not values[0][0] and values[0][3]["point_failure_pair"]==[0,1]
    finally:
        for o in owners:o.close()

@pytest.mark.parametrize("kind",["empty","dense","tiny","large"])
def test_zero_dense_and_extreme_finite_coefficients_match_dense_kernel(backends,kind):
    levers={"empty":np.full(20,-0.),"dense":np.ones(20),
        "tiny":np.full(20,1e-300),"large":np.full(20,1e300)}[kind]
    owners=make(backends,.01,levers)
    try:
        radius=np.zeros(20)if kind=="large"else np.full(20,.002)
        values=[call(backends,o,radius)for o in owners]
        assert pickle.dumps(values[0],protocol=5)==pickle.dumps(values[1],protocol=5)
    finally:
        for o in owners:o.close()

@pytest.mark.parametrize("base",[0.,.01])
def test_overflow_in_nonzero_product_still_rejects(backends,base):
    levers=np.zeros(20);levers[19]=1e308;radius=np.zeros(20);radius[19]=4.
    owners=make(backends,base,levers)
    try:
        for o in owners:
            with pytest.raises(ValueError,match="invalid_owned_body_spatial_box"):call(backends,o,radius)
    finally:
        for o in owners:o.close()

def test_sparse_constants_never_alias_callers_and_each_handle_is_independent(backends):
    levers=np.zeros(20);levers[7]=1.;owners=make(backends,.01,levers)
    radius=np.zeros(20);radius[7]=.4
    try:
        before=[call(backends,o,radius)for o in owners]
        levers[:]=np.nan
        assert [call(backends,o,radius)for o in owners]==before
        assert not before[0][0] and before[0]==before[1]
        owners[0].close()
        assert call(backends,owners[1],radius)==before[1]
    finally:
        for o in owners:o.close()

@pytest.mark.parametrize("bad",["origin_nan","centre_nan","radius_nan","radius_negative","identity","data","closed"])
def test_sparse_object_retains_fail_closed_dynamic_identity_and_lifetime_guards(backends,bad):
    model,_,q,mid,gid=backends;owners=make(backends,.01,np.ones(20))
    try:
        for o in owners:
            origin=q.copy();centre=np.zeros(20);radius=np.zeros(20);kw={}
            if bad=="origin_nan":origin[7]=np.nan
            elif bad=="centre_nan":centre[0]=np.nan
            elif bad=="radius_nan":radius[0]=np.nan
            elif bad=="radius_negative":radius[19]=-.01
            elif bad=="identity":kw["geometry_identity"]="0"*64
            elif bad=="data":kw["data"]=mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
            else:o.close()
            with pytest.raises(ValueError):call(backends,o,radius,origin=origin,centre=centre,**kw)
    finally:
        for o in owners:o.close()

def raw_call(backends,owner,limit,deadline):
    model,_,q,mid,gid=backends;data=mujoco.MjData(model);r=np.zeros(20);r[19]=.4
    margin=ctypes.c_double();queries=ctypes.c_int64();cells=ctypes.c_int64();point=np.full(2,-1,dtype=np.int64)
    status=owner._call(owner._handle,model._address,data._address,mid.encode(),gid.encode(),
        model.nq,model.ngeom,q,np.zeros(20),r,deadline,limit,
        ctypes.byref(margin),ctypes.byref(queries),ctypes.byref(cells),point)
    return status,margin.value,queries.value,cells.value,tuple(int(x)for x in point)

@pytest.mark.parametrize("limit",[0,1,2,3,8191,8192])
def test_sparse_search_keeps_exact_cell_budget_status_and_traversal(backends,limit):
    levers=np.zeros(20);levers[19]=1.;owners=make(backends,.01,levers)
    try:
        values=[raw_call(backends,o,limit,0)for o in owners]
        assert pickle.dumps(values[0],protocol=5)==pickle.dumps(values[1],protocol=5)
        if limit in(0,8192):assert values[0][0]==-2
        elif limit==1:assert values[0][0]==2 and values[0][3]==1
        else:assert values[0][0]==1 and values[0][4]==(0,1)
    finally:
        for o in owners:o.close()

def test_expired_original_deadline_never_reaches_any_sparse_cell(backends):
    owners=make(backends,.01,np.ones(20));deadline=time.monotonic_ns()-1
    try:
        values=[raw_call(backends,o,8191,deadline)for o in owners]
        assert values[0]==values[1]
        assert values[0][0]==2 and values[0][2:4]==(0,0)
    finally:
        for o in owners:o.close()
