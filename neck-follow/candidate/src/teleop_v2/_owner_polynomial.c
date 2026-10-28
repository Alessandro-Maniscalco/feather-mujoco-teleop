/* Immutable TPP1 owner decoder and sampler; qualified CPython 3.12.3 host.
 * No authority/proof decision is made here. Worker decoding is unchanged.
 * Build without fast-math, reassociation, FMA contraction or builtin pow.
 */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#if PY_VERSION_HEX != 0x030c03f0
#error "Owner polynomial requires the qualified CPython 3.12.3 headers"
#endif

typedef struct { double d,p,v,a,j; } Phase;
typedef struct {
    PyObject_HEAD
    double duration;
    PyObject *source_bytes;
    unsigned char counts[7];
    unsigned short offsets[7];
    Phase phases[224];
} PackedPath;

static PyTypeObject PackedType = {PyVarObject_HEAD_INIT(NULL,0)};
static PyObject *exact_sum=NULL, *numpy_array=NULL, *joint_state=NULL, *python_decode=NULL;

static PyObject *invalid(const char *reason) {
    PyErr_SetString(PyExc_ValueError,reason); return NULL;
}
static double read_double(const unsigned char *at) {
    uint64_t bits=0; double value;
    for(int k=0;k<8;k++)bits=(bits<<8)|at[k];
    memcpy(&value,&bits,sizeof(value));return value;
}
static double clamped(double duration,double elapsed) {
    /* Python min(duration,max(0.,elapsed)): ties retain the first operand. */
    double low=0.;if(elapsed>low)low=elapsed;
    return low<duration?low:duration;
}
static int phase_sample(const Phase *phase,double elapsed,double out[3]) {
    double t=clamped(phase->d,elapsed);
    errno=0;
    double cube=pow(t,3.);
    /* Match the installed CPython3.12 libm errno adjustment. */
    if(errno==0 && (cube==HUGE_VAL || cube==-HUGE_VAL))errno=ERANGE;
    else if(errno==ERANGE && cube==0.)errno=0;
    if(errno){PyErr_SetFromErrno(errno==ERANGE?PyExc_OverflowError:PyExc_ValueError);return -1;}
    double x=phase->p+phase->v*t;
    x=x+((phase->a*t)*t)/2.;
    x=x+(phase->j*cube)/6.;
    double v=phase->v+phase->a*t;
    v=v+((phase->j*t)*t)/2.;
    out[0]=x;out[1]=v;out[2]=phase->a+phase->j*t;
    return 0;
}
static void packed_dealloc(PackedPath *self){Py_XDECREF(self->source_bytes);PyObject_Del(self);}
static PyObject *packed_export(PackedPath *self,PyObject *unused){
    /* Diagnostic/full-path compatibility only; never used by owner scheduling. */
    return PyObject_CallOneArg(python_decode,self->source_bytes);
}
static PyObject *blocked_new(PyTypeObject *type,PyObject *args,PyObject *kw){
    PyErr_SetString(PyExc_TypeError,"PackedPath is created only by checked decode");return NULL;
}
static PyObject *blocked_pickle(PyObject *self,PyObject *arg){
    PyErr_SetString(PyExc_TypeError,"PackedPath is owner-local; retain original TPP1 bytes");return NULL;
}
static PyObject *duration_get(PackedPath *self,void *unused){return PyFloat_FromDouble(self->duration);}
static PyObject *packed_sample(PackedPath *self,PyObject *elapsed_object){
    /* The actual owner passes exact float elapsed values and literal int0.
     * Foreign numeric conversion/overridden comparison is outside this API. */
    if(!PyFloat_CheckExact(elapsed_object) && !PyLong_CheckExact(elapsed_object)){
        PyErr_SetString(PyExc_TypeError,"owner sample time requires exact float or int");return NULL;
    }
    double elapsed=PyFloat_AsDouble(elapsed_object);
    if(PyErr_Occurred())return NULL;
    if(!isfinite(elapsed))return invalid("Invalid polynomial time");
    double values[7][3], limit=clamped(self->duration,elapsed);
    for(int axis=0;axis<7;axis++){
        double remaining=limit;
        const Phase *selected=NULL;
        int found=0;
        for(int i=0;i<self->counts[axis];i++){
            selected=&self->phases[self->offsets[axis]+i];
            if(remaining<selected->d){found=1;break;}
            remaining-=selected->d;
        }
        if(!found)remaining=selected->d;
        if(phase_sample(selected,remaining,values[axis]))return NULL;
    }
    /* Original Python evaluates all axes before the finite matrix check. */
    for(int axis=0;axis<7;axis++)for(int field=0;field<3;field++)
        if(!isfinite(values[axis][field]))return invalid("Invalid finite polynomial sample");
    PyObject *arrays[3]={NULL,NULL,NULL};
    for(int field=0;field<3;field++){
        PyObject *tuple=PyTuple_New(7);if(!tuple)goto fail;
        for(int axis=0;axis<7;axis++){
            PyObject *value=PyFloat_FromDouble(values[axis][field]);
            if(!value){Py_DECREF(tuple);goto fail;}
            PyTuple_SET_ITEM(tuple,axis,value);
        }
        arrays[field]=PyObject_CallOneArg(numpy_array,tuple);Py_DECREF(tuple);
        if(!arrays[field])goto fail;
    }
    PyObject *result=PyObject_CallFunctionObjArgs(joint_state,arrays[0],arrays[1],arrays[2],NULL);
    for(int field=0;field<3;field++)Py_DECREF(arrays[field]);
    return result;
fail:
    for(int field=0;field<3;field++)Py_XDECREF(arrays[field]);
    return NULL;
}
static PyMethodDef packed_methods[]={
    {"export",(PyCFunction)packed_export,METH_NOARGS,"Reconstruct a fresh checked Python trajectory from original bytes."},
    {"sample",(PyCFunction)packed_sample,METH_O,"Sample exact owner float/int elapsed time."},
    {"__reduce__",(PyCFunction)blocked_pickle,METH_NOARGS,"Owner-local representation."},
    {"__reduce_ex__",(PyCFunction)blocked_pickle,METH_O,"Owner-local representation."},
    {NULL,NULL,0,NULL}
};
static PyGetSetDef packed_getset[]={
    {"duration",(getter)duration_get,NULL,"Read-only duration",NULL},
    {NULL,NULL,NULL,NULL,NULL}
};
static PyObject *decode(PyObject *module,PyObject *encoded){
    if(!PyBytes_CheckExact(encoded))return invalid("invalid_polynomial_bytes");
    Py_ssize_t size=PyBytes_GET_SIZE(encoded);
    if(size<19 || size>8979)return invalid("invalid_polynomial_bytes");
    const unsigned char *bytes=(const unsigned char *)PyBytes_AS_STRING(encoded);
    unsigned int total=0;
    if(memcmp(bytes,"TPP1",4))return invalid("invalid_polynomial_encoding");
    for(int axis=0;axis<7;axis++){
        unsigned int count=bytes[12+axis];
        if(count<1 || count>32)return invalid("invalid_polynomial_encoding");
        total+=count;
    }
    if(size!=(Py_ssize_t)(19+40*total))return invalid("invalid_polynomial_encoding");
    PackedPath *self=PyObject_New(PackedPath,&PackedType);if(!self)return NULL;
    self->source_bytes=NULL;
    self->duration=read_double(bytes+4);
    unsigned int offset=0;
    for(int axis=0;axis<7;axis++){
        self->counts[axis]=bytes[12+axis];self->offsets[axis]=offset;
        for(int index=0;index<self->counts[axis];index++,offset++){
            const unsigned char *at=bytes+19+40*offset;
            self->phases[offset]=(Phase){read_double(at),read_double(at+8),read_double(at+16),
                read_double(at+24),read_double(at+32)};
        }
    }
    if(!isfinite(self->duration) || self->duration<0){
        invalid("Invalid polynomial duration");goto fail;
    }
    for(int axis=0;axis<7;axis++){
        PyObject *durations=PyTuple_New(self->counts[axis]);if(!durations)goto fail;
        for(int index=0;index<self->counts[axis];index++){
            PyObject *value=PyFloat_FromDouble(self->phases[self->offsets[axis]+index].d);
            if(!value){Py_DECREF(durations);goto fail;}
            PyTuple_SET_ITEM(durations,index,value);
        }
        /* Use actual pinned Python3.12 summation, not a guessed C reduction. */
        PyObject *sum=PyObject_CallOneArg(exact_sum,durations);Py_DECREF(durations);
        if(!sum)goto fail;
        double duration_sum=PyFloat_AsDouble(sum);Py_DECREF(sum);
        if(PyErr_Occurred())goto fail;
        if(fabs(duration_sum-self->duration)>1e-9){invalid("Invalid polynomial phases");goto fail;}
        for(int index=0;index<self->counts[axis];index++){
            const Phase *p=&self->phases[self->offsets[axis]+index];
            if(!isfinite(p->d)||!isfinite(p->p)||!isfinite(p->v)||!isfinite(p->a)||!isfinite(p->j)||p->d<0){
                invalid("Nonfinite polynomial phase");goto fail;
            }
            if(index){
                const Phase *previous=p-1;double end[3];
                if(phase_sample(previous,previous->d,end))goto fail;
                if(!(fabs(end[0]-p->p)<=1e-8) || !(fabs(end[1]-p->v)<=1e-8) || !(fabs(end[2]-p->a)<=1e-8)){
                    invalid("Discontinuous polynomial phase");goto fail;
                }
            }
        }
    }
    self->source_bytes=Py_NewRef(encoded);
    return (PyObject *)self;
fail:
    Py_DECREF(self);return NULL;
}
static PyMethodDef module_methods[]={
    {"decode",decode,METH_O,"Independently validate exact TPP1 bytes into owner-local immutable storage."},
    {NULL,NULL,0,NULL}
};
static int module_exec(PyObject *module){
    if(PyInterpreterState_Get()!=PyInterpreterState_Main()){
        PyErr_SetString(PyExc_ImportError,"owner polynomial requires the main interpreter");return -1;
    }
    PackedType.tp_name="_owner_polynomial.PackedPath";
    PackedType.tp_basicsize=sizeof(PackedPath);
    PackedType.tp_dealloc=(destructor)packed_dealloc;
    PackedType.tp_flags=Py_TPFLAGS_DEFAULT|Py_TPFLAGS_IMMUTABLETYPE;
    PackedType.tp_methods=packed_methods;PackedType.tp_getset=packed_getset;
    PackedType.tp_new=blocked_new;
    if(PyType_Ready(&PackedType)<0)return -1;
    if(!exact_sum){
        PyObject *builtins=NULL,*numpy=NULL,*motion=NULL,*codec=NULL;
        PyObject *sum=NULL,*array=NULL,*state=NULL,*decoder=NULL;
        builtins=PyImport_ImportModule("builtins");if(!builtins)goto import_fail;
        sum=PyObject_GetAttrString(builtins,"sum");if(!sum)goto import_fail;
        numpy=PyImport_ImportModule("numpy");if(!numpy)goto import_fail;
        array=PyObject_GetAttrString(numpy,"array");if(!array)goto import_fail;
        motion=PyImport_ImportModule("teleop_v2.motion");if(!motion)goto import_fail;
        state=PyObject_GetAttrString(motion,"JointState");if(!state)goto import_fail;
        codec=PyImport_ImportModule("teleop_v2.polynomial_codec");if(!codec)goto import_fail;
        decoder=PyObject_GetAttrString(codec,"decode_polynomial");if(!decoder)goto import_fail;
        exact_sum=sum;numpy_array=array;joint_state=state;python_decode=decoder;
        Py_DECREF(builtins);Py_DECREF(numpy);Py_DECREF(motion);Py_DECREF(codec);
        goto imports_ready;
import_fail:
        Py_XDECREF(builtins);Py_XDECREF(numpy);Py_XDECREF(motion);Py_XDECREF(codec);
        Py_XDECREF(sum);Py_XDECREF(array);Py_XDECREF(state);Py_XDECREF(decoder);
        return -1;
    }
imports_ready:
    if(PyModule_AddObjectRef(module,"PackedPath",(PyObject *)&PackedType)<0)return -1;
    return 0;
}
static PyModuleDef_Slot module_slots[]={
    {Py_mod_exec,module_exec},
    {Py_mod_multiple_interpreters,Py_MOD_MULTIPLE_INTERPRETERS_NOT_SUPPORTED},
    {0,NULL}
};
static struct PyModuleDef definition={
    PyModuleDef_HEAD_INIT,"_owner_polynomial",NULL,0,module_methods,module_slots,NULL,NULL,NULL
};
PyMODINIT_FUNC PyInit__owner_polynomial(void){return PyModuleDef_Init(&definition);}

