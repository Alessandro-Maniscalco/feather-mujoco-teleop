#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

/* Internal numerical checks only. Python retains observation coherence,
 * source/model/revision/time admission and the identical root norm operation.
 * No MuJoCo state, actuator, source authority or model pointer enters here. */
typedef struct {
    int body[20], wheel[3], body_act[20], wheel_act[3];
    double body_caps[140], wheel_caps[5];
} Guard;
static const char *CAPSULE="teleop_v2.body_numeric_guard.v1";

static int doubles(PyObject *object, Py_buffer *view, Py_ssize_t count) {
    memset(view,0,sizeof(*view));
    if (PyObject_GetBuffer(object,view,PyBUF_FORMAT|PyBUF_ND|PyBUF_STRIDES)<0) return 0;
    if (view->ndim!=1 || view->itemsize!=sizeof(double) || !view->format ||
        strcmp(view->format,"d") || view->shape[0]!=count ||
        !PyBuffer_IsContiguous(view,'C') || view->len!=count*(Py_ssize_t)sizeof(double)) {
        PyErr_SetString(PyExc_ValueError,"exact_contiguous_float64_guard_buffer_required");
        return 0;
    }
    const double *data=(const double *)view->buf;
    for (Py_ssize_t i=0;i<count;i++) if (!isfinite(data[i])) {
        PyErr_SetString(PyExc_ValueError,"finite_guard_buffer_required"); return 0;
    }
    return 1;
}
static int indices(PyObject *object,int *out,int count,int lower,int upper) {
    if (!PyTuple_CheckExact(object) || PyTuple_GET_SIZE(object)!=count) {
        PyErr_SetString(PyExc_ValueError,"exact_guard_index_tuple_required"); return 0;
    }
    for(int i=0;i<count;i++) {
        PyObject *value=PyTuple_GET_ITEM(object,i);
        if(!PyLong_CheckExact(value)) {
            PyErr_SetString(PyExc_ValueError,"integer_guard_index_required"); return 0;
        }
        long index=PyLong_AsLong(value);
        if(PyErr_Occurred())return 0;
        if(index<lower || index>=upper) {
            PyErr_SetString(PyExc_ValueError,"guard_index_range");return 0;
        }
        out[i]=(int)index;
    }
    return 1;
}
static void destroy(PyObject *capsule) {
    Guard *guard=PyCapsule_GetPointer(capsule,CAPSULE);
    if(guard)PyMem_Free(guard);
}
static PyObject *prepare(PyObject *self,PyObject *args) {
    PyObject *mapping,*body_caps,*wheel_caps;
    if(!PyArg_ParseTuple(args,"OOO",&mapping,&body_caps,&wheel_caps))return NULL;
    if(!PyTuple_CheckExact(mapping)||PyTuple_GET_SIZE(mapping)!=4) {
        PyErr_SetString(PyExc_ValueError,"complete_guard_mapping_required");return NULL;
    }
    Guard *guard=PyMem_Calloc(1,sizeof(Guard));
    if(!guard)return PyErr_NoMemory();
    Py_buffer b={0},w={0};PyObject *result=NULL;
    if(!indices(PyTuple_GET_ITEM(mapping,0),guard->body,20,6,29)||
       !indices(PyTuple_GET_ITEM(mapping,1),guard->wheel,3,6,29)||
       !indices(PyTuple_GET_ITEM(mapping,2),guard->body_act,20,0,23)||
       !indices(PyTuple_GET_ITEM(mapping,3),guard->wheel_act,3,0,23))goto end;
    int dofs[29]={0},actuators[23]={0};
    for(int i=0;i<20;i++){dofs[guard->body[i]]++;actuators[guard->body_act[i]]++;}
    for(int i=0;i<3;i++){dofs[guard->wheel[i]]++;actuators[guard->wheel_act[i]]++;}
    for(int i=0;i<23;i++)if(dofs[i+6]!=1||actuators[i]!=1) {
        PyErr_SetString(PyExc_ValueError,"every_nonroot_dof_and_actuator_required");goto end;
    }
    if(!doubles(body_caps,&b,140)||!doubles(wheel_caps,&w,5))goto end;
    memcpy(guard->body_caps,b.buf,sizeof(guard->body_caps));
    memcpy(guard->wheel_caps,w.buf,sizeof(guard->wheel_caps));
    for(int i=0;i<100;i++)if(guard->body_caps[i]<=0) {
        PyErr_SetString(PyExc_ValueError,"positive_guard_caps_required");goto end;
    }
    for(int i=0;i<5;i++)if(guard->wheel_caps[i]<=0) {
        PyErr_SetString(PyExc_ValueError,"positive_guard_caps_required");goto end;
    }
    for(int i=0;i<20;i++)if(guard->body_caps[100+i]>=guard->body_caps[120+i]) {
        PyErr_SetString(PyExc_ValueError,"ordered_guard_joint_reserve_required");goto end;
    }
    result=PyCapsule_New(guard,CAPSULE,destroy);
end:
    if(b.obj)PyBuffer_Release(&b);if(w.obj)PyBuffer_Release(&w);
    if(!result)PyMem_Free(guard);
    return result;
}

static void bound(double value,double cap,int bit,double *out,int *offset,uint64_t *mask) {
    value=fabs(value);out[(*offset)++]=value;
    if(value>cap+1e-8)*mask|=UINT64_C(1)<<bit;
}
static PyObject *evaluate(PyObject *self,PyObject *args) {
    if(!PyTuple_CheckExact(args)||PyTuple_GET_SIZE(args)!=11) {
        PyErr_SetString(PyExc_ValueError,"exact_guard_evaluation_arguments_required");return NULL;
    }
    Guard *g=PyCapsule_GetPointer(PyTuple_GET_ITEM(args,0),CAPSULE);
    if(!g)return NULL;
    PyObject *enabled=PyTuple_GET_ITEM(args,10);
    if(!PyBool_Check(enabled)) {
        PyErr_SetString(PyExc_ValueError,"actual_support_boolean_required");return NULL;
    }
    const int sizes[9]={20,29,29,23,20,3,29,29,29};
    Py_buffer views[9]={{0}};const double *p[9]={0};PyObject *result=NULL;
    const int second=PyTuple_GET_ITEM(args,9)!=Py_None;
    for(int i=0;i<(second?9:8);i++) {
        if(!doubles(PyTuple_GET_ITEM(args,i+1),&views[i],sizes[i]))goto end;
        p[i]=(const double *)views[i].buf;
    }
    const double *position=p[0],*v=p[1],*a=p[2],*force=p[3],*reference=p[4],*wheel_ref=p[5];
    const double *old_v=p[6],*old_a=p[7],*before_v=p[8];
    /* These constants are the exact declared physics quantum and its square.
     * Compilation disables contraction and fast-math. No roots/norms differ
     * from the Python implementation: raw root vectors are returned below. */
    const double dt=.002,dt2=.002*.002;
    double output[191];int offset=0;uint64_t mask=0;
    for(int metric=0;metric<5;metric++)for(int i=0;i<20;i++) {
        int d=g->body[i];double value=0.;
        if(metric==0)value=v[d];
        else if(metric==1)value=a[d];
        else if(metric==2)value=(a[d]-old_a[d])/dt;
        else if(metric==3)value=force[g->body_act[i]];
        else value=position[i]-reference[i];
        bound(value,g->body_caps[metric*20+i],metric,output,&offset,&mask);
    }
    for(int i=0;i<20;i++)if(position[i]<g->body_caps[100+i]||position[i]>g->body_caps[120+i])mask|=UINT64_C(1)<<5;
    for(int metric=0;metric<5;metric++)for(int i=0;i<3;i++) {
        int d=g->wheel[i];double value=0.;
        if(metric==0)value=v[d];
        else if(metric==1)value=a[d];
        else if(metric==2)value=(a[d]-old_a[d])/dt;
        else if(metric==3)value=force[g->wheel_act[i]];
        else value=v[d]-wheel_ref[i];
        bound(value,g->wheel_caps[metric],6+metric,output,&offset,&mask);
    }
    for(int group=0;group<2;group++)for(int metric=0;metric<3;metric++)for(int i=0;i<3;i++) {
        int d=3*group+i;
        output[offset++]=metric==0?v[d]:metric==1?a[d]:(a[d]-old_a[d])/dt;
    }
    for(int i=0;i<20;i++){int d=g->body[i];bound((v[d]-old_v[d])/dt,g->body_caps[20+i],17,output,&offset,&mask);}
    for(int i=0;i<3;i++){int d=g->wheel[i];bound((v[d]-old_v[d])/dt,g->wheel_caps[1],18,output,&offset,&mask);}
    for(int i=0;i<6;i++)output[offset++]=(v[i]-old_v[i])/dt;
    if(second) {
        for(int i=0;i<20;i++){int d=g->body[i];bound((v[d]-2*old_v[d]+before_v[d])/dt2,g->body_caps[40+i],21,output,&offset,&mask);}
        for(int i=0;i<3;i++){int d=g->wheel[i];bound((v[d]-2*old_v[d]+before_v[d])/dt2,g->wheel_caps[2],22,output,&offset,&mask);}
        for(int i=0;i<6;i++)output[offset++]=(v[i]-2*old_v[i]+before_v[i])/dt2;
    }
    if(enabled==Py_False)for(int i=0;i<23;i++)if(force[i]!=0.)mask|=UINT64_C(1)<<25;
    if(offset!=(second?191:162)) {
        PyErr_SetString(PyExc_RuntimeError,"guard_output_layout_error");goto end;
    }
    result=Py_BuildValue("Ky#",(unsigned long long)mask,(const char *)output,(Py_ssize_t)offset*sizeof(double));
end:
    for(int i=0;i<9;i++)if(views[i].obj)PyBuffer_Release(&views[i]);
    return result;
}

/* Region comparison batching only: no identity, root, geometry or authority. */
typedef struct {double body[100],wheel[4];} RegionCaps;
static const char *REGION_CAPSULE="teleop_v2.region_numeric.v1";
static void destroy_region(PyObject *capsule){
 RegionCaps *g=PyCapsule_GetPointer(capsule,REGION_CAPSULE);if(g)PyMem_Free(g);
}
static PyObject *region_prepare(PyObject *self,PyObject *args){
 PyObject *body,*wheel;if(!PyArg_ParseTuple(args,"OO",&body,&wheel))return NULL;
 Py_buffer b={0},w={0};PyObject *result=NULL;RegionCaps *g=PyMem_Calloc(1,sizeof(RegionCaps));
 if(!g)return PyErr_NoMemory();
 if(!doubles(body,&b,100)||!doubles(wheel,&w,4))goto end;
 memcpy(g->body,b.buf,sizeof(g->body));memcpy(g->wheel,w.buf,sizeof(g->wheel));
 for(int i=0;i<100;i++)if(g->body[i]<=0){PyErr_SetString(PyExc_ValueError,"positive_region_caps_required");goto end;}
 for(int i=0;i<4;i++)if(g->wheel[i]<=0){PyErr_SetString(PyExc_ValueError,"positive_region_caps_required");goto end;}
 result=PyCapsule_New(g,REGION_CAPSULE,destroy_region);
end:
 if(b.obj)PyBuffer_Release(&b);if(w.obj)PyBuffer_Release(&w);if(!result)PyMem_Free(g);return result;
}
static PyObject *region_evaluate(PyObject *self,PyObject *args){
 PyObject *capsule,*vectors;if(!PyArg_ParseTuple(args,"OO",&capsule,&vectors))return NULL;
 RegionCaps *g=PyCapsule_GetPointer(capsule,REGION_CAPSULE);if(!g)return NULL;
 if(!PyTuple_CheckExact(vectors)||PyTuple_GET_SIZE(vectors)!=18){
  PyErr_SetString(PyExc_ValueError,"exact_region_vectors_required");return NULL;
 }
 Py_buffer views[18]={{0}};const double *p[18]={0};PyObject *result=NULL;
 for(int i=0;i<18;i++){
  int n=(i<6||(i>=12&&i<15))?20:3;
  if(!doubles(PyTuple_GET_ITEM(vectors,i),&views[i],n))goto end;
  p[i]=views[i].buf;
 }
 unsigned int measured=0,speed=0;int wheel=0,body_transition=1,wheel_transition=1,stationary_same=1;
 const double dt=.002,dt3=0x1.12e0be826d695p-27,tol=2e-10;
 for(int i=0;i<20;i++){
  double q=p[0][i],v=p[1][i],a=p[2][i],nq=p[12][i],nv=p[13][i],na=p[14][i],J=g->body[60+i];
  if(fabs(p[3][i]-q)>g->body[i]||fabs(p[4][i])>g->body[20+i]||fabs(p[5][i])>g->body[40+i])measured|=1u<<i;
  if(fabs(na-a)>J*dt+tol||fabs(nv-v-a*dt)>.5*J*dt*dt+tol||
     fabs(nq-q-v*dt-.5*a*dt*dt)>J*dt3/6+tol)body_transition=0;
  if(fabs(nv)>g->body[80+i]+1e-10)speed|=1u<<i;
  if(v!=0||a!=0||nq!=q||nv!=v||na!=a)stationary_same=0;
 }
 for(int i=0;i<3;i++){
  double q=p[6][i],v=p[7][i],a=p[8][i],J=g->wheel[3];
  if(v!=0||a!=0||p[15][i]!=q||p[16][i]!=v||p[17][i]!=a)stationary_same=0;
  if(fabs(p[10][i])>g->wheel[0]||fabs(p[11][i])>g->wheel[1]||fabs(p[10][i]-v)>g->wheel[2])wheel=1;
  /* Preserve the original wheel expression's .002**2 multiplication. */
  if(fabs(p[17][i]-a)>J*.002+tol||fabs(p[16][i]-v-a*.002)>.5*J*(.002*.002)+tol||
     fabs(p[15][i]-q-v*.002-.5*a*(.002*.002))>J*dt3/6+tol)wheel_transition=0;
 }
 result=Py_BuildValue("IiiiIi",measured,wheel,body_transition,wheel_transition,speed,stationary_same);
end:
 for(int i=0;i<18;i++)if(views[i].obj)PyBuffer_Release(&views[i]);return result;
}

/* Finite stopping envelope comparisons; no plan, time or geometry authority. */
typedef struct {double body[120],wheel[9];} ReserveCaps;
static const char *RESERVE_CAPSULE="teleop_v2.reserve_numeric.v1";
static void destroy_reserve(PyObject *capsule){
 ReserveCaps *g=PyCapsule_GetPointer(capsule,RESERVE_CAPSULE);if(g)PyMem_Free(g);
}
static PyObject *reserve_prepare(PyObject *self,PyObject *args){
 PyObject *body,*wheel;if(!PyArg_ParseTuple(args,"OO",&body,&wheel))return NULL;
 Py_buffer b={0},w={0};PyObject *result=NULL;ReserveCaps *g=PyMem_Calloc(1,sizeof(ReserveCaps));
 if(!g)return PyErr_NoMemory();
 if(!doubles(body,&b,120)||!doubles(wheel,&w,9))goto end;
 memcpy(g->body,b.buf,sizeof(g->body));memcpy(g->wheel,w.buf,sizeof(g->wheel));
 for(int i=0;i<20;i++)if(g->body[i]>=g->body[20+i]||g->body[40+i]<=0||g->body[60+i]<=0||g->body[80+i]<=0||g->body[100+i]<=0){
  PyErr_SetString(PyExc_ValueError,"ordered_positive_reserve_caps_required");goto end;
 }
 for(int i=0;i<9;i++)if(g->wheel[i]<=0){PyErr_SetString(PyExc_ValueError,"positive_wheel_reserve_caps_required");goto end;}
 result=PyCapsule_New(g,RESERVE_CAPSULE,destroy_reserve);
end:
 if(b.obj)PyBuffer_Release(&b);if(w.obj)PyBuffer_Release(&w);if(!result)PyMem_Free(g);return result;
}
static PyObject *reserve_evaluate(PyObject *self,PyObject *args){
 PyObject *capsule,*vectors;int wheel;
 if(!PyArg_ParseTuple(args,"OOp",&capsule,&vectors,&wheel))return NULL;
 ReserveCaps *g=PyCapsule_GetPointer(capsule,RESERVE_CAPSULE);if(!g)return NULL;
 if(!PyTuple_CheckExact(vectors)||PyTuple_GET_SIZE(vectors)!=5){PyErr_SetString(PyExc_ValueError,"exact_reserve_vectors_required");return NULL;}
 Py_buffer views[5]={{0}};const double *v[5];PyObject *result=NULL;unsigned int bad=0;int n=wheel?3:20;
 for(int i=0;i<5;i++){if(!doubles(PyTuple_GET_ITEM(vectors,i),&views[i],n))goto end;v[i]=views[i].buf;}
 for(int i=0;i<n;i++){
  if(wheel){if(v[2][i]>g->wheel[i]||v[3][i]>g->wheel[3+i]||v[4][i]>g->wheel[6+i])bad|=1u<<i;}
  else if(v[0][i]-g->body[40+i]<g->body[i]||v[1][i]+g->body[40+i]>g->body[20+i]||v[2][i]>g->body[60+i]||v[3][i]>g->body[80+i]||v[4][i]>g->body[100+i]+1e-10)bad|=1u<<i;
 }
 result=PyLong_FromUnsignedLong(bad);
end:
 for(int i=0;i<5;i++)if(views[i].obj)PyBuffer_Release(&views[i]);return result;
}

/* Identical native-certified cell radius arithmetic and refusal axes. */
static PyObject *cell_evaluate(PyObject *self,PyObject *args){
 PyObject *capsule,*centre,*radius,*low,*high;
 if(!PyArg_ParseTuple(args,"OOOOO",&capsule,&centre,&radius,&low,&high))return NULL;
 ReserveCaps *g=PyCapsule_GetPointer(capsule,RESERVE_CAPSULE);if(!g)return NULL;
 PyObject *objects[4]={centre,radius,low,high};Py_buffer views[4]={{0}};const double *p[4];PyObject *result=NULL;
 for(int i=0;i<4;i++){if(!doubles(objects[i],&views[i],20))goto end;p[i]=views[i].buf;}
 double score=INFINITY;unsigned int bad=0;
 for(int i=0;i<20;i++){
  if(p[1][i]<=0){PyErr_SetString(PyExc_ValueError,"positive_cell_radius_required");goto end;}
  double r=fmax(fabs(p[2][i]-p[0][i]),fabs(p[3][i]-p[0][i]))+g->body[40+i];
  double slack=p[1][i]-r;score=fmin(score,slack/p[1][i]);if(slack<0)bad|=1u<<i;
 }
 result=Py_BuildValue("dI",score,bad);
end:
 for(int i=0;i<4;i++)if(views[i].obj)PyBuffer_Release(&views[i]);return result;
}

/* Equality/finite predicates only. Python retains typed sample, scalar clock,
 * model identity, quaternion arithmetic and advancing revision checks. */
static PyObject *coherent(PyObject *self,PyObject *args){
 PyObject *capsule,*vectors,*bq,*aq,*ad;
 if(!PyArg_ParseTuple(args,"OOOOO",&capsule,&vectors,&bq,&aq,&ad))return NULL;
 Guard *g=PyCapsule_GetPointer(capsule,CAPSULE);if(!g)return NULL;
 int body_q[20],arm_q[14],arm_d[14];
 if(!indices(bq,body_q,20,7,30)||!indices(aq,arm_q,14,7,30)||!indices(ad,arm_d,14,6,29))return NULL;
 if(!PyTuple_CheckExact(vectors)||PyTuple_GET_SIZE(vectors)!=15){PyErr_SetString(PyExc_ValueError,"exact_coherent_vectors_required");return NULL;}
 const int n[15]={30,29,29,23,20,20,20,3,3,3,20,3,14,14,14};
 Py_buffer views[15]={{0}};const double *v[15];PyObject *result=NULL;int ok=1;
 for(int i=0;i<15;i++){if(!doubles(PyTuple_GET_ITEM(vectors,i),&views[i],n[i]))goto end;v[i]=views[i].buf;}
 for(int i=0;i<20;i++)if(v[4][i]!=v[0][body_q[i]]||v[5][i]!=v[1][g->body[i]]||v[6][i]!=v[2][g->body[i]]||v[10][i]!=v[3][g->body_act[i]])ok=0;
 for(int i=0;i<3;i++)if(v[7][i]!=v[0][g->wheel[i]+1]||v[8][i]!=v[1][g->wheel[i]]||v[9][i]!=v[2][g->wheel[i]]||v[11][i]!=v[3][g->wheel_act[i]])ok=0;
 for(int i=0;i<14;i++)if(v[12][i]!=v[0][arm_q[i]]||v[13][i]!=v[1][arm_d[i]]||v[14][i]!=v[2][arm_d[i]])ok=0;
 result=PyBool_FromLong(ok);
end:
 for(int i=0;i<15;i++)if(views[i].obj)PyBuffer_Release(&views[i]);return result;
}

static PyObject *finite_references(PyObject *self,PyObject *vectors){
 if(!PyTuple_CheckExact(vectors)||PyTuple_GET_SIZE(vectors)!=6){PyErr_SetString(PyExc_ValueError,"exact_reference_vectors_required");return NULL;}
 Py_buffer views[6]={{0}};PyObject *result=NULL;
 for(int i=0;i<6;i++)if(!doubles(PyTuple_GET_ITEM(vectors,i),&views[i],i<3?20:3))goto end;
 result=PyBool_FromLong(1);
end:
 for(int i=0;i<6;i++)if(views[i].obj)PyBuffer_Release(&views[i]);return result;
}

static PyMethodDef methods[]={
    {"coherent",coherent,METH_VARARGS,"Compare all selected current vectors without copies."},
    {"finite_references",finite_references,METH_O,"Check fresh body/wheel reference buffers."},
    {"cell_evaluate",cell_evaluate,METH_VARARGS,"Check native-certified cell containment arithmetic."},
    {"reserve_prepare",reserve_prepare,METH_VARARGS,"Copy exact stopping limits."},
    {"reserve_evaluate",reserve_evaluate,METH_VARARGS,"Compare finite stopping envelope limits."},
    {"region_prepare",region_prepare,METH_VARARGS,"Copy exact region comparison caps."},
    {"region_evaluate",region_evaluate,METH_VARARGS,"Batch finite and numeric region comparisons."},
    {"prepare",prepare,METH_VARARGS,"Copy exact private numerical caps and mappings."},
    {"evaluate",evaluate,METH_VARARGS,"Check all body/wheel numbers, return root vectors unchanged."},
    {NULL,NULL,0,NULL}
};
static struct PyModuleDef module={PyModuleDef_HEAD_INIT,"_body_numeric_guard",NULL,-1,methods};
PyMODINIT_FUNC PyInit__body_numeric_guard(void){return PyModule_Create(&module);}
