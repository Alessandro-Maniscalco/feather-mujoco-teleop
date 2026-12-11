"""Explicitly built optional exact-distance batch. No runtime compilation."""
from __future__ import annotations
import ctypes
import hashlib
import os
from pathlib import Path
import subprocess
import threading
import sys

import mujoco
import numpy as np

from .model import PROJECT

SOURCE = Path(__file__).with_name("_distance_batch.cpp")


def library_path():
    digest = hashlib.sha256(SOURCE.read_bytes()).hexdigest()[:20]
    platform_tag = "-macos-arm64" if sys.platform == "darwin" else ""
    return PROJECT / "qualification/build" / f"distance-{digest}-{mujoco.__version__}{platform_tag}.so"


def mujoco_library():
    package = Path(mujoco.__file__).parent
    name = f"libmujoco.{mujoco.__version__}.dylib" if sys.platform == "darwin" else f"libmujoco.so.{mujoco.__version__}"
    library = package / name
    if not library.is_file():
        raise FileNotFoundError(library)
    return library


def build():
    target = library_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(target.name + f".{os.getpid()}.tmp")
    package = Path(mujoco.__file__).parent
    library = mujoco_library()
    try:
        subprocess.run(["c++", "-std=c++17", "-O3", "-shared", "-fPIC", str(SOURCE), "-I" + str(package / "include"), str(library), "-Wl,-rpath," + str(package), "-o", str(temporary)], check=True)
        os.replace(temporary, target)
    finally:
        temporary.unlink(missing_ok=True)
    return {"path": str(target), "source_sha256": hashlib.sha256(SOURCE.read_bytes()).hexdigest(), "binary_sha256": hashlib.sha256(target.read_bytes()).hexdigest(), "mujoco_version": mujoco.__version__}


class NativeDistanceBatch:
    def __init__(self, path=None):
        self.path = Path(path or library_path())
        self.library = ctypes.CDLL(str(self.path))
        self.library.v2_mujoco_version.restype = ctypes.c_int
        if self.library.v2_mujoco_version() != mujoco.mj_version():
            raise ValueError("Native MuJoCo version mismatch")
        integer = np.ctypeslib.ndpointer(dtype=np.int64, flags="C_CONTIGUOUS")
        double = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
        self.function = self.library.v2_clearances
        self.function.argtypes = [ctypes.c_void_p, ctypes.c_void_p, integer, integer, double, ctypes.c_int64, ctypes.POINTER(ctypes.c_double)]
        self.function.restype = ctypes.c_int64
        self.enclosure_function = self.library.v2_enclosure
        self.enclosure_function.argtypes = [ctypes.c_void_p, ctypes.c_void_p, integer, integer, double, double, double, double, ctypes.c_int64, ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int64)]
        self.enclosure_function.restype = ctypes.c_int64
        self.partition_function=self.library.v2_partition
        self.partition_function.argtypes=[ctypes.c_void_p,ctypes.c_void_p,integer,integer,double,double,ctypes.c_int64,integer,ctypes.POINTER(ctypes.c_double),ctypes.POINTER(ctypes.c_int64)]
        self.partition_function.restype=ctypes.c_int64
        self.spatial_function=self.library.v2_spatial_box
        self.spatial_function.argtypes=[ctypes.c_void_p,ctypes.c_void_p,double,integer,integer,integer,double,double,double,double,ctypes.c_int64,ctypes.c_int64,ctypes.c_int64,ctypes.POINTER(ctypes.c_double),ctypes.POINTER(ctypes.c_int64),ctypes.POINTER(ctypes.c_int64),integer]
        self.spatial_function.restype=ctypes.c_int64
        self.factorized_spatial_function=self.library.v2_spatial_box_factorized
        self.factorized_spatial_function.argtypes=self.spatial_function.argtypes
        self.factorized_spatial_function.restype=ctypes.c_int64
        # Old explicit DSOs remain readable for exact parity/replay. A body
        # proof requires the new ABI and must never fall back to sixteen axes.
        self.body_spatial_function=getattr(self.library,'v2_body_spatial_box_factorized',None)
        if self.body_spatial_function is not None:
            self.body_spatial_function.argtypes=self.spatial_function.argtypes
            self.body_spatial_function.restype=ctypes.c_int64
        # This bounded arithmetic routine never calls back or enters MuJoCo.
        # Keep the interpreter lock, avoiding a needless owner-thread yield.
        self.scene_library=ctypes.PyDLL(str(self.path))
        self.scene_function=self.scene_library.v2_floor_scene_guard
        self.scene_function.argtypes=[double,double,ctypes.c_int64,integer,double,ctypes.c_int64,integer,double,ctypes.c_int64,ctypes.c_double,ctypes.c_double,ctypes.c_double]
        self.scene_function.restype=ctypes.c_int64
        # A separate function object keeps the generic ndarray wrapper intact
        # for comparisons. Both call the exact same bounded native routine.
        self.raw_scene_library=ctypes.PyDLL(str(self.path))
        self.raw_scene_function=self.raw_scene_library.v2_floor_scene_guard
        self.raw_scene_function.argtypes=[ctypes.c_void_p,ctypes.c_void_p,ctypes.c_int64,ctypes.c_void_p,ctypes.c_void_p,ctypes.c_int64,ctypes.c_void_p,ctypes.c_void_p,ctypes.c_int64,ctypes.c_double,ctypes.c_double,ctypes.c_double]
        self.raw_scene_function.restype=ctypes.c_int64

    def prepare_floor_scene_guard(self,nq,held,bounds,tracked,translation,rotation,tracking):
        """Compile owned immutable constants, validate dynamic buffers per call.

        Strong array references span every synchronous PyDLL call. Addresses
        are never accepted from the network, cached for dynamic state or used
        after return. The generic wrapper remains an independent call oracle.
        """
        import math
        held,tracked=[np.array(x,dtype=np.int64,order='C',copy=True)for x in(held,tracked)]
        bounds=np.array(bounds,dtype=np.float64,order='C',copy=True)
        if(type(nq)is not int or not 7<=nq<=256 or held.ndim!=1 or bounds.shape!=held.shape or tracked.ndim!=1
           or len(held)>256 or len(tracked)>16 or np.any(held<7)or np.any(held>=nq)or np.any(tracked<7)or np.any(tracked>=nq)
           or not np.all(np.isfinite(bounds))or np.any(bounds<=0)
           or any(not math.isfinite(x)or x<=0 for x in(translation,rotation,tracking))):raise ValueError('exact_prepared_scene_constants_required')
        for array in(held,bounds,tracked):array.flags.writeable=False
        hp,bp,tp=held.ctypes.data,bounds.ctypes.data,tracked.ctypes.data
        nh,nt=len(held),len(tracked);function=self.raw_scene_function
        def check(origin,qpos,reference):
            # These local references also own any conversion copies until the
            # native call completes. Empty tracked/reference arrays are legal.
            origin,qpos,reference=[np.ascontiguousarray(x,dtype=np.float64)for x in(origin,qpos,reference)]
            if origin.shape!=(nq,)or qpos.shape!=(nq,)or reference.shape!=(nt,):raise ValueError('exact_scene_guard_dimensions_required')
            # Capture the arrays themselves, not only their numeric addresses.
            if held.shape!=(nh,)or bounds.shape!=(nh,)or tracked.shape!=(nt,):raise ValueError('prepared_scene_constants_changed')
            status=function(origin.ctypes.data,qpos.ctypes.data,nq,hp,bp,nh,tp,reference.ctypes.data,nt,translation,rotation,tracking)
            if status==-2:raise ValueError('invalid_native_scene_guard')
            return status==1
        return check
    def floor_scene_guard(self,origin,qpos,held,bounds,tracked,reference,translation,rotation,tracking):
        origin,qpos,bounds,reference=[np.ascontiguousarray(x,dtype=np.float64)for x in(origin,qpos,bounds,reference)]
        held,tracked=[np.ascontiguousarray(x,dtype=np.int64)for x in(held,tracked)]
        if origin.ndim!=1 or qpos.shape!=origin.shape or held.ndim!=1 or bounds.shape!=held.shape or tracked.ndim!=1 or reference.shape!=tracked.shape:raise ValueError('exact_scene_guard_dimensions_required')
        status=self.scene_function(origin,qpos,len(origin),held,bounds,len(held),tracked,reference,len(tracked),translation,rotation,tracking)
        if status==-2:raise ValueError('invalid_native_scene_guard')
        return status==1

    def spatial_box(self,model,data,origin,qids,first,second,base,levers,centre,radius,deadline_ns=None,*,policy=None):
        if policy not in(None,'factorized_pair_cartesian_v1'):raise ValueError('qualified_spatial_partition_policy_required')
        origin,base,levers,centre,radius=[np.ascontiguousarray(x,dtype=np.float64)for x in(origin,base,levers,centre,radius)]
        qids,first,second=[np.ascontiguousarray(x,dtype=np.int64)for x in(qids,first,second)]
        if origin.shape!=(model.nq,)or qids.shape!=(16,)or first.ndim!=1 or second.shape!=first.shape or base.shape!=first.shape or levers.shape!=(len(first),16)or centre.shape!=(16,)or radius.shape!=(16,):raise ValueError('exact_spatial_box_dimensions_required')
        if deadline_ns is not None and(type(deadline_ns)is not int or not 0<deadline_ns<2**63):raise ValueError('original_monotonic_deadline_required')
        margin,queries,cells=ctypes.c_double(),ctypes.c_int64(),ctypes.c_int64();point=np.full(2,-1,dtype=np.int64)
        function=self.spatial_function if policy is None else self.factorized_spatial_function
        status=function(model._address,data._address,origin,qids,first,second,base,levers,centre,radius,len(first),deadline_ns or 0,8191,ctypes.byref(margin),ctypes.byref(queries),ctypes.byref(cells),point)
        if status==-2:raise ValueError('invalid_native_spatial_box')
        if status not in(0,1,2,3):raise ValueError('invalid_native_spatial_status')
        receipt=dict(cells=cells.value,exhausted=status==2,backend='native-full-cartesian-spatial-v1' if policy is None else 'native-full-cartesian-spatial-factorized-pairs-v1')
        if status==1:receipt['point_failure_pair']=point.tolist()
        if status==3:receipt['minimum_cell']=True
        return status==0,margin.value if status in(0,1)else-float('inf'),queries.value,receipt

    def body_spatial_box(self,model,data,origin,qids,first,second,base,levers,centre,radius,deadline_ns=None):
        """Entire Cartesian20-axis box, on worker-private kinematic data.

        Fourteen arms, two neck hinges, one slide and three steering hinges.
        Caller supplies dimensioned conservative displacement levers. The
        geometric proof cannot create source, actuator or commit authority.
        """
        if self.body_spatial_function is None:
            raise ValueError('twenty_axis_native_proof_unavailable')
        origin,base,levers,centre,radius=[np.ascontiguousarray(x,dtype=np.float64)for x in(origin,base,levers,centre,radius)]
        qids,first,second=[np.ascontiguousarray(x,dtype=np.int64)for x in(qids,first,second)]
        if (origin.shape!=(model.nq,)or qids.shape!=(20,)or first.ndim!=1 or
                second.shape!=first.shape or base.shape!=first.shape or
                levers.shape!=(len(first),20)or centre.shape!=(20,)or radius.shape!=(20,)):
            raise ValueError('exact_twenty_axis_box_dimensions_required')
        if deadline_ns is not None and(type(deadline_ns)is not int or not 0<deadline_ns<2**63):
            raise ValueError('original_monotonic_deadline_required')
        margin,queries,cells=ctypes.c_double(),ctypes.c_int64(),ctypes.c_int64()
        point=np.full(2,-1,dtype=np.int64)
        status=self.body_spatial_function(model._address,data._address,origin,qids,first,second,
            base,levers,centre,radius,len(first),deadline_ns or 0,8191,ctypes.byref(margin),
            ctypes.byref(queries),ctypes.byref(cells),point)
        if status==-2:raise ValueError('invalid_twenty_axis_spatial_box')
        if status not in(0,1,2,3):raise ValueError('invalid_native_spatial_status')
        receipt=dict(cells=cells.value,exhausted=status==2,
                     backend='native-full-cartesian-twenty-axis-factorized-pairs-v1')
        if status==1:receipt['point_failure_pair']=point.tolist()
        if status==3:receipt['minimum_cell']=True
        return status==0,margin.value if status in(0,1)else-float('inf'),queries.value,receipt

    def partition(self,model,data,first,second,base,required):
        first,second=[np.ascontiguousarray(x,dtype=np.int64)for x in(first,second)]
        base,required=[np.ascontiguousarray(x,dtype=np.float64)for x in(base,required)]
        if first.ndim!=1 or any(x.shape!=first.shape for x in(second,base,required)):
            raise ValueError('exact_partition_dimensions_required')
        failed=np.empty(len(first),dtype=np.int64);margin,queries=ctypes.c_double(),ctypes.c_int64()
        status=self.partition_function(model._address,data._address,first,second,base,required,len(first),failed,ctypes.byref(margin),ctypes.byref(queries))
        if status==-2:raise ValueError('invalid_native_partition')
        if status==-3:return failed[:1],margin.value,queries.value,True
        if not 0<=status<=len(first):raise ValueError('invalid_native_partition_count')
        return failed[:status],margin.value,queries.value,False

    def check(self, model, data, first, second, required):
        first = np.ascontiguousarray(first, dtype=np.int64)
        second = np.ascontiguousarray(second, dtype=np.int64)
        required = np.ascontiguousarray(required, dtype=np.float64)
        if first.ndim != 1 or first.shape != second.shape or first.shape != required.shape:
            raise ValueError("Invalid native batch dimensions")
        margin = ctypes.c_double()
        status = self.function(model._address, data._address, first, second, required, len(first), ctypes.byref(margin))
        if status == -2:
            raise ValueError("Invalid native distance batch")
        return status == -1, margin.value

    def enclosure(self, model, data, first, second, clearances, scene_error, levers, radius):
        arrays = [np.ascontiguousarray(x, dtype=np.float64) for x in (clearances, scene_error, levers, radius)]
        first, second = [np.ascontiguousarray(x, dtype=np.int64) for x in (first, second)]
        if first.ndim != 1 or first.shape != second.shape or arrays[0].shape != first.shape or arrays[1].shape != first.shape or arrays[2].shape != (len(first),14) or arrays[3].shape != (14,):
            raise ValueError("Invalid native enclosure dimensions")
        margin, queries = ctypes.c_double(), ctypes.c_int64()
        status = self.enclosure_function(model._address, data._address, first, second, *arrays, len(first), ctypes.byref(margin), ctypes.byref(queries))
        if status == -2:
            raise ValueError("Invalid native enclosure")
        return status == -1, margin.value, queries.value



class OwnedBodySpatialBox:
    """Worker-private immutable native constants, never serialized authority."""
    def __init__(self,native,model,qids,first,second,base,levers,*,model_identity,geometry_identity):
        self._handle=None
        self._lock=threading.Lock()
        if type(native)is not NativeDistanceBatch or type(model)is not mujoco.MjModel:
            raise ValueError('exact_owned_body_backend_and_model_required')
        def identity(value):
            return type(value)is str and len(value)==64 and all(c in '0123456789abcdef'for c in value)
        if not identity(model_identity)or not identity(geometry_identity):
            raise ValueError('exact_owned_body_identities_required')
        if any(np.asarray(x).dtype.kind not in 'iu'for x in(qids,first,second)):
            raise ValueError('integer_owned_body_indices_required')
        if any(np.asarray(x).dtype.kind not in 'fiu'for x in(base,levers)):
            raise ValueError('real_owned_body_constants_required')
        qids,first,second=[np.ascontiguousarray(x,dtype=np.int64)for x in(qids,first,second)]
        base,levers=[np.ascontiguousarray(x,dtype=np.float64)for x in(base,levers)]
        if (qids.shape!=(20,)or first.ndim!=1 or not 0<len(first)<=1000000 or
                second.shape!=first.shape or base.shape!=first.shape or levers.shape!=(len(first),20)):
            raise ValueError('exact_owned_body_constant_dimensions_required')
        create=getattr(native.library,'v2_owned_body_box_create',None)
        destroy=getattr(native.library,'v2_owned_body_box_destroy',None)
        call=getattr(native.library,'v2_owned_body_box',None)
        if create is None or destroy is None or call is None:
            raise ValueError('owned_body_constants_abi_unavailable')
        integer=np.ctypeslib.ndpointer(dtype=np.int64,flags='C_CONTIGUOUS')
        double=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        create.argtypes=[ctypes.c_void_p,ctypes.c_char_p,ctypes.c_char_p,integer,ctypes.c_int64,
            integer,integer,double,double,ctypes.c_int64,ctypes.c_int64]
        create.restype=ctypes.c_void_p
        destroy.argtypes=[ctypes.c_void_p];destroy.restype=None
        call.argtypes=[ctypes.c_void_p,ctypes.c_void_p,ctypes.c_void_p,ctypes.c_char_p,ctypes.c_char_p,
            ctypes.c_int64,ctypes.c_int64,double,double,double,ctypes.c_int64,ctypes.c_int64,
            ctypes.POINTER(ctypes.c_double),ctypes.POINTER(ctypes.c_int64),ctypes.POINTER(ctypes.c_int64),integer]
        call.restype=ctypes.c_int64
        handle=create(model._address,model_identity.encode(),geometry_identity.encode(),qids,len(qids),
            first,second,base,levers,len(first),levers.shape[1])
        if not handle:raise ValueError('invalid_owned_body_constants')
        try:
            self._native,self._model=native,model  # Strong references span every call.
            self._model_identity,self._geometry_identity=model_identity,geometry_identity
            self._nq,self._ngeom=model.nq,model.ngeom
            self._model_signature=model.signature
            self._destroy,self._call=destroy,call
            self._handle=handle
        except BaseException:
            destroy(handle)
            raise

    def close(self):
        lock=getattr(self,'_lock',None)
        if lock is None:return
        if not lock.acquire(blocking=False):raise RuntimeError('owned_body_box_in_use')
        try:
            handle=getattr(self,'_handle',None)
            if handle is not None:
                self._handle=None
                self._destroy(handle)
        finally:
            lock.release()

    def __del__(self):
        self.close()

    def box(self,model,data,origin,centre,radius,*,model_identity,geometry_identity,deadline_ns=None):
        if not self._lock.acquire(blocking=False):raise RuntimeError('owned_body_box_in_use')
        try:
            return self._box(model,data,origin,centre,radius,model_identity=model_identity,
                geometry_identity=geometry_identity,deadline_ns=deadline_ns)
        finally:
            self._lock.release()

    def _box(self,model,data,origin,centre,radius,*,model_identity,geometry_identity,deadline_ns=None):
        if (self._handle is None or model is not self._model or type(data)is not mujoco.MjData or
                data.model is not self._model or model.signature!=self._model_signature or
                data.signature!=self._model_signature or model.nq!=self._nq or model.ngeom!=self._ngeom or
                type(model_identity)is not str or type(geometry_identity)is not str or
                model_identity!=self._model_identity or geometry_identity!=self._geometry_identity):
            raise ValueError('matching_live_owned_body_identity_required')
        if any(np.asarray(x).dtype.kind not in 'fiu'for x in(origin,centre,radius)):
            raise ValueError('real_owned_body_dynamic_values_required')
        origin,centre,radius=[np.array(x,dtype=np.float64,order='C',copy=True)for x in(origin,centre,radius)]
        if origin.shape!=(self._nq,)or centre.shape!=(20,)or radius.shape!=(20,):
            raise ValueError('exact_owned_body_dynamic_dimensions_required')
        if abs(float(origin[3:7]@origin[3:7])-1)>1e-8:
            raise ValueError('unit_measured_root_quaternion_required')
        if deadline_ns is not None and(type(deadline_ns)is not int or not 0<deadline_ns<2**63):
            raise ValueError('original_monotonic_deadline_required')
        margin,queries,cells=ctypes.c_double(),ctypes.c_int64(),ctypes.c_int64()
        point=np.full(2,-1,dtype=np.int64)
        status=self._call(self._handle,model._address,data._address,model_identity.encode(),geometry_identity.encode(),
            self._nq,self._ngeom,origin,centre,radius,deadline_ns or 0,8191,
            ctypes.byref(margin),ctypes.byref(queries),ctypes.byref(cells),point)
        if status==-2:raise ValueError('invalid_owned_body_spatial_box')
        if status not in(0,1,2,3):raise ValueError('invalid_native_spatial_status')
        receipt=dict(cells=cells.value,exhausted=status==2,
            backend='native-full-cartesian-twenty-axis-factorized-pairs-v1')
        if status==1:receipt['point_failure_pair']=point.tolist()
        if status==3:receipt['minimum_cell']=True
        return status==0,margin.value if status in(0,1)else-float('inf'),queries.value,receipt

def load_if_built():
    if sys.platform not in ("linux", "darwin") or not library_path().is_file():
        return None
    return NativeDistanceBatch()


if __name__ == "__main__":
    import argparse
    import json
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", action="store_true", required=True)
    parser.parse_args()
    print(json.dumps(build(), indent=2))
