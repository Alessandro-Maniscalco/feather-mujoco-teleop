#define _POSIX_C_SOURCE 200809L
#ifdef __APPLE__
#define _DARWIN_C_SOURCE
#endif
#include <mujoco/mujoco.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#define N 23
#define K 64
static int group(int a){return a<7?0:a<14?1:a<16?2:a<17?3:a<20?4:5;}
static int64_t now_ns(void){
    // Use the same clock domain as Python time.monotonic_ns().
#ifdef __APPLE__
    return (int64_t)clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
#else
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC,&t);
    return (int64_t)t.tv_sec*1000000000+t.tv_nsec;
#endif
}
typedef struct {double q,v,a,age,p[K],brake[4][2],bq,bv,ba,bduration;int bn,mode,park;int64_t deadline,budget,feedback,sequence;uint64_t generation;} Axis;
typedef struct {
 int actuator[2], qpos[2], live;
 double target;
 int64_t deadline;
 uint64_t generation;
} Gripper;
typedef struct {mjModel*m;mjData*d;int ids[69];double caps[23*9],mass[128*128];Axis ax[N],saved_ax[N];_Atomic uint64_t fences[6];_Atomic int stop;int64_t revision,video,last_sample,coverage,saved_revision,saved_video,saved_coverage,input_lifetime;double last_simulation,saved_simulation;int fault,saved_fault,saved_stop,saved_active;uint64_t saved_fences[6];int sites[2],base,gripper_count,rejected_axis,rejected_mode;double rejected_reference[3];Gripper grippers[2];
 mjData*directional_probe;
 uint8_t*directional_pairs;
 uint64_t directional_blocks;
 int practice_stand, practice_robot;
 uint64_t stand_impact_limits;
} Driver;
void* driver_create(void*model,void*data,const int*ids,const double*caps,int64_t input_lifetime){
 mjModel*m=model;mjData*d=data;if((input_lifetime!=200000000 && input_lifetime!=400000000 && input_lifetime!=500000000)||m->nv>128||(m->nu!=23&&m->nu!=27)||m->opt.integrator!=mjINT_IMPLICITFAST||m->opt.timestep!=.002)return NULL;
 Driver*c=calloc(1,sizeof(Driver));if(!c)return NULL;c->m=m;c->d=d;c->coverage=INT64_MAX;c->input_lifetime=input_lifetime;memcpy(c->ids,ids,69*sizeof(int));memcpy(c->caps,caps,sizeof(c->caps));
 for(int a=0;a<N;a++){if(ids[a]<0||ids[a]>=m->nq||ids[23+a]<0||ids[23+a]>=m->nv||ids[46+a]<0||ids[46+a]>=m->nu){free(c);return NULL;}c->ax[a].q=d->qpos[ids[a]];c->ax[a].sequence=-1;}
 c->last_sample=now_ns();c->last_simulation=d->time;return c;
}
int driver_configure_directional_collision(Driver*c,const int*pairs,int count){
 if(!c||!pairs||count<1||c->directional_probe||c->m->ngeom>4096||c->m->nflex)return 0;
 const int n=c->m->ngeom;
 for(int i=0;i<count;i++){
  int a=pairs[2*i],b=pairs[2*i+1];
  if(a<0||b<0||a>=n||b>=n||a==b)return 0;
 }
 uint8_t*mask=calloc((size_t)n*n,1);
 if(!mask)return 0;
 mjData*probe=mj_makeData(c->m);
 if(!probe){free(mask);return 0;}
 for(int i=0;i<count;i++){
  const int a=pairs[2*i],b=pairs[2*i+1];
  mask[a*n+b]=mask[b*n+a]=1;
 }
 c->directional_probe=probe;c->directional_pairs=mask;return 1;
}
uint64_t driver_directional_blocks(const Driver*c){return c->directional_blocks;}
int driver_configure_practice_stand(Driver*c,int stand,int robot){
 if(!c||!c->directional_probe||stand<=0||stand>=c->m->nbody||
    robot<=0||robot>=c->m->nbody||robot==stand)return 0;
 c->practice_stand=stand;c->practice_robot=robot;
 return 1;
}
uint64_t driver_stand_impact_limits(const Driver*c){return c->stand_impact_limits;}

static int on_practice_robot(const Driver*c,int body){
 while(body>0&&body!=c->practice_robot)body=c->m->body_parentid[body];
 return body>0;
}
static int practice_stand_loaded(const Driver*c){
 if(!c->practice_stand)return 0;
 const mjModel*m=c->m;
 const mjData*d=c->d;
 for(int i=0;i<d->ncon;i++){
  const mjContact*contact=&d->contact[i];
  int a=contact->geom[0],b=contact->geom[1];
  if(a<0||b<0||contact->efc_address<0)continue;
  int first=m->geom_bodyid[a],second=m->geom_bodyid[b];
  if((first==c->practice_stand&&on_practice_robot(c,second))||
     (second==c->practice_stand&&on_practice_robot(c,first))){
   mjtNum force[6];
   mj_contactForce(m,d,i,force);
   if(force[0]>0)return 1;
  }
 }
 return 0;
}
static double body_speed_scale(const Driver*c){
 double scale=1.;
 for(int j=0;j<N;j++){
  const double speed=fabs(c->d->qvel[c->ids[23+j]]);
  if(!isfinite(speed))return 0.;
  if(speed>c->caps[j*9+5])scale=fmin(scale,c->caps[j*9+5]/speed);
 }
 return scale;
}
static void limit_practice_stand_impact(Driver*c,int loaded_before){
 const double scale=body_speed_scale(c);
 if(scale<=0.||scale>=1.||(!loaded_before&&!practice_stand_loaded(c)))return;
 // Only a new overspeed during a loaded stand contact reaches this path.
 // Dissipate the rebound without changing joint positions or the prop velocity.
 for(int v=0;v<c->m->nv;v++)
  if(on_practice_robot(c,c->m->dof_bodyid[v]))c->d->qvel[v]*=scale;
 mj_forward(c->m,c->d);
 c->stand_impact_limits++;
}

// The practice preview shares MuJoCo's contact geometry. Compare candidate
// contacts with the measured pose pair by pair, allowing existing contact to
// separate without requiring the entire robot to be clear first.
static int practice_contact_allowed(Driver*c,const double*q,unsigned groups,double fraction){
 mjModel*m=c->m;mjData*d=c->d,*probe=c->directional_probe;
 memcpy(probe->qpos,d->qpos,m->nq*sizeof(mjtNum));
 for(int j=0;j<20;j++)if(groups&(1u<<group(j))){
  const int index=c->ids[j];
  probe->qpos[index]+=fraction*(q[j]-d->qpos[index]);
 }
 mj_kinematics(m,probe);mj_comPos(m,probe);mj_collision(m,probe);
 for(int i=0;i<probe->ncon;i++){
  const mjContact*contact=&probe->contact[i];
  int a=contact->geom[0],b=contact->geom[1];
  if(a<0||b<0||!c->directional_pairs[a*m->ngeom+b])continue;
  if(!isfinite(contact->dist))return 0;
  if(contact->dist>=0)continue;
  double measured=0;
  for(int j=0;j<d->ncon;j++){
   const mjContact*old=&d->contact[j];
   int x=old->geom[0],y=old->geom[1];
   if((a==x&&b==y)||(a==y&&b==x))measured=fmin(measured,old->dist);
  }
  if(contact->dist<measured-1e-7)return 0;
 }
 return 1;
}
static int practice_reference_allowed(Driver*c,const double*q,unsigned groups){
 return practice_contact_allowed(c,q,groups,.5)&&practice_contact_allowed(c,q,groups,1.);
}
static unsigned block_practice_reference(Driver*c,const int*pursuit){
 if(!c->directional_probe)return 0;
 double q[20];unsigned moving=0;
 for(int j=0;j<20;j++){
  q[j]=c->ax[j].q;
  if(pursuit[j]&&fabs(q[j]-c->d->qpos[c->ids[j]])>1e-8)
   moving|=1u<<group(j);
 }
 if(!moving||practice_reference_allowed(c,q,moving))return 0;
 // Keep independently admissible motion even when two simultaneous targets
 // meet. The next fresh programme may immediately move a blocked group away.
 unsigned allowed=0;
 for(int g=0;g<5;g++){
  unsigned bit=1u<<g;
  if((moving&bit)&&practice_reference_allowed(c,q,allowed|bit))allowed|=bit;
 }
 unsigned blocked=moving&~allowed;
 for(int j=0;j<20;j++)if(blocked&(1u<<group(j))){
  Axis*a=&c->ax[j];
  a->q=fmax(c->caps[j*9],fmin(c->caps[j*9+1],c->d->qpos[c->ids[j]]));
  a->v=a->a=0.;a->mode=0;
 }
 if(blocked)c->directional_blocks++;
 return blocked;
}
void driver_coverage(Driver*c,int64_t deadline){c->coverage=deadline;}
// Only an explicit qualified recovery may clear collision Hold. Stop and all
// other faults remain irreversible; the original held-Y deadline still fences.
int driver_recover_collision(Driver*c,int64_t deadline){int64_t now=now_ns();if(atomic_load(&c->stop)||(c->fault&~128)||deadline<=now+2000000||deadline>now+200000000)return 0;c->coverage=deadline;c->fault&=~128;return 1;}
void driver_geometry(Driver*c,const int*ids){c->sites[0]=ids[0];c->sites[1]=ids[1];c->base=ids[2];}
int driver_configure_grippers(Driver*c,const int*actuators){
 if(c->gripper_count||c->m->nu!=27)return 0;
 for(int i=0;i<4;i++){
  int act=actuators[i];
  if(act<0||act>=c->m->nu)return 0;
  for(int j=0;j<N;j++)if(c->ids[46+j]==act)return 0;
  for(int j=0;j<i;j++)if(actuators[j]==act)return 0;
  int joint=c->m->actuator_trnid[2*act];
  if(joint<0||joint>=c->m->njnt||c->m->jnt_type[joint]!=mjJNT_SLIDE)return 0;
  c->grippers[i/2].actuator[i%2]=act;
  c->grippers[i/2].qpos[i%2]=c->m->jnt_qposadr[joint];
 }
 c->gripper_count=2;
 return 1;
}
void driver_gripper_target(Driver*c,int side,double target,int64_t deadline){
 if(side<0||side>=c->gripper_count)return;
 Gripper*g=&c->grippers[side];
 g->target=target;
 g->deadline=isfinite(target)&&target>=0.0&&target<=.0475?deadline:0;
 g->generation=atomic_load(&c->fences[side]);
}
static void gripper_controls(Driver*c,int64_t fence){
 const double stroke=.0475, step=stroke*.002;  // One second for a full no-load command stroke.
 for(int side=0;side<c->gripper_count;side++){
  Gripper*g=&c->grippers[side];
  int live=!atomic_load(&c->stop)&&!c->fault&&fence+2000000<g->deadline&&
      atomic_load(&c->fences[side])==g->generation;
  for(int j=0;j<2;j++){
   double*ctrl=c->d->ctrl+g->actuator[j];
   if(live)*ctrl+=fmax(-step,fmin(step,g->target-*ctrl));
   else if(g->live)*ctrl=fmax(0.0,fmin(stroke,c->d->qpos[g->qpos[j]]));
  }
  g->live=live;
 }
}
void driver_sync(Driver*c,const double*state,int64_t revision){for(int j=0;j<N;j++){c->ax[j].q=state[j];c->ax[j].v=state[23+j];c->ax[j].a=state[46+j];}c->revision=revision;c->last_simulation=c->d->time;}
// Sole owner, measured-rest rearm. Never clears numerical faults; fences advance.
int driver_rearm(Driver*c,double*state,int64_t revision,int clear_stop){
 if(!c || !state || c->saved_active || revision<0 || (clear_stop!=0 && clear_stop!=1) ||
    (c->fault&~128) || (atomic_load(&c->stop) && !clear_stop))return 0;
 for(int j=0;j<N;j++){
  double q=c->d->qpos[c->ids[j]];
  if(!isfinite(q)||q<c->caps[j*9]||q>c->caps[j*9+1])return 0;
 }
 memcpy(c->saved_ax,c->ax,sizeof(c->ax));c->saved_revision=c->revision;c->saved_video=c->video;c->saved_coverage=c->coverage;c->saved_simulation=c->last_simulation;c->saved_fault=c->fault;c->saved_stop=atomic_load(&c->stop);c->saved_active=1;
 for(int g=0;g<6;g++){c->saved_fences[g]=atomic_fetch_add(&c->fences[g],1)+1;}
 for(int j=0;j<N;j++){
  Axis*a=&c->ax[j];memset(a,0,sizeof(*a));a->q=state[j]=c->d->qpos[c->ids[j]];state[23+j]=state[46+j]=0;a->sequence=-1;
 }
 c->revision=revision;c->last_simulation=c->d->time;c->video=0;c->coverage=INT64_MAX;
 c->fault &= ~128;
 if(clear_stop)atomic_store(&c->stop,0);
 return 1;
}
// Rollback never erases a newer native Stop, fault or fence.
int driver_rollback_rearm(Driver*c,double*state){
 if(!c||!state||!c->saved_active||atomic_load(&c->stop)||c->fault)return 0;
 for(int g=0;g<6;g++)if(atomic_load(&c->fences[g])!=c->saved_fences[g])return 0;
 memcpy(c->ax,c->saved_ax,sizeof(c->ax));
 for(int j=0;j<N;j++){state[j]=c->ax[j].q;state[23+j]=c->ax[j].v;state[46+j]=c->ax[j].a;}
 c->revision=c->saved_revision;c->video=c->saved_video;c->coverage=c->saved_coverage;c->last_simulation=c->saved_simulation;c->fault=c->saved_fault;
 atomic_store(&c->stop,c->saved_stop);c->saved_active=0;return 1;
}
void driver_commit_rearm(Driver*c){if(c)c->saved_active=0;}
void driver_health(Driver*c,const int64_t*health,int64_t video){for(int j=0;j<N;j++)c->ax[j].feedback=health[group(j)];c->video=video;}
int driver_fault(Driver*c){return c->fault;}
int driver_rejected_reference(Driver*c,double*reference,int*mode){
 if(!(c->fault&64))return -1;
 memcpy(reference,c->rejected_reference,sizeof(c->rejected_reference));*mode=c->rejected_mode;
 return c->rejected_axis;
}
void driver_destroy(Driver*c){if(c->directional_probe)mj_deleteData(c->directional_probe);free(c->directional_pairs);free(c);}
void driver_signal(Driver*c,unsigned mask,int stop){for(int g=0;g<6;g++)if(mask&(1u<<g))atomic_fetch_add(&c->fences[g],1);if(stop)atomic_store(&c->stop,1);}
uint64_t driver_generation(Driver*c,int g){return atomic_load(&c->fences[g]);}
static void braking(Axis*a,double A,double J){
 if(a->mode!=1)return;a->bq=a->q;a->bv=a->v;a->ba=a->a;a->bn=0;a->age=0;double v=a->v;
 if(a->a!=0){double t=fabs(a->a)/J;a->brake[a->bn][0]=t;a->brake[a->bn++][1]=-copysign(J,a->a);v+=.5*a->a*t;}
 if(fabs(v)>1e-15){double sign=copysign(1.,v),r=fmin(sqrt(fabs(v)/J),A/J),p=fmax(0.,fabs(v)/A-r);a->brake[a->bn][0]=r;a->brake[a->bn++][1]=-sign*J;if(p>0){a->brake[a->bn][0]=p;a->brake[a->bn++][1]=0;}a->brake[a->bn][0]=r;a->brake[a->bn++][1]=sign*J;}
 a->bduration=0;for(int k=0;k<a->bn;k++)a->bduration+=a->brake[k][0];a->mode=a->bn?2:0;
}
// p: nphase, totalduration, finalq/v/a; then9 phases(t,p,v,a,j), padded64.
int driver_install(Driver*c,const double*program,const int64_t*meta,unsigned mask){
 int rejected=0;int64_t now=now_ns();c->video=meta[36];
 for(int g=0;g<6;g++)if(mask&(1u<<g)){
  int bad=atomic_load(&c->stop)||meta[g*6]<=now||(meta[g*6+5]!=0&&meta[g*6+5]!=1)||meta[g*6]>now+(meta[g*6+5]?20000000000LL:c->input_lifetime)||(!meta[g*6+5]&&(meta[g*6+1]<2000000||meta[g*6+1]>c->input_lifetime))||meta[g*6+2]<=now||meta[g*6+3]!=(int64_t)atomic_load(&c->fences[g]);
  for(int j=0;j<N;j++)if(group(j)==g){Axis*a=&c->ax[j];const double*p=program+j*K;int n=isfinite(p[0])&&p[0]>=0&&p[0]<=9?(int)p[0]:-1;if(n<0||p[0]!=n||meta[g*6+4]<=a->sequence)bad=1;
   for(int k=0;k<K;k++)if(!isfinite(p[k]))bad=1;
   if(n&& (fabs(p[6]-a->q)>1e-9||fabs(p[7]-a->v)>1e-9||fabs(p[8]-a->a)>1e-9))bad=1;
   if(p[2]<c->caps[j*9]||p[2]>c->caps[j*9+1]||fabs(p[3])>c->caps[j*9+2]+1e-9)bad=1;
   double elapsed=0;for(int k=0;k<n;k++){const double*z=p+5+k*5;double t=z[0];if(t<0)bad=1;elapsed+=t;if(k+1<n){const double*y=z+5;double q=z[1]+z[2]*t+z[3]*t*t/2+z[4]*t*t*t/6,v=z[2]+z[3]*t+z[4]*t*t/2,a=z[3]+z[4]*t;if(fabs(q-y[1])>1e-8||fabs(v-y[2])>1e-8||fabs(a-y[3])>1e-8)bad=1;}}if(p[1]<0||elapsed>p[1]+1e-8)bad=1;
  }
  if(bad){rejected|=1u<<g;for(int j=0;j<N;j++)if(group(j)==g)braking(&c->ax[j],c->caps[j*9+3]*(j<20?1:fabs(c->ax[j].p[60])),c->caps[j*9+4]*(j<20?1:fabs(c->ax[j].p[60])));continue;}
  for(int j=0;j<N;j++)if(group(j)==g){Axis*a=&c->ax[j];memcpy(a->p,program+j*K,K*sizeof(double));a->age=0;a->mode=1;a->deadline=meta[g*6];a->budget=meta[g*6+1];a->feedback=meta[g*6+2];a->generation=meta[g*6+3];a->sequence=meta[g*6+4];a->park=meta[g*6+5];}
 }
 return rejected;
}
static void sample(Axis*a,double dt){
 if(!a->mode)return;a->age+=dt;double t=a->age;
 if(a->mode==2){double q=a->bq,v=a->bv,acc=a->ba;
  for(int k=0;k<a->bn;k++){double h=fmin(t,a->brake[k][0]),j=a->brake[k][1];q+=v*h+acc*h*h/2+j*h*h*h/6;v+=acc*h+j*h*h/2;acc+=j*h;t-=h;if(t<=0)break;}
  a->q=q;a->v=a->age>=a->bduration?0:v;a->a=a->age>=a->bduration?0:acc;if(a->age>=a->bduration)a->mode=0;return;}
 int n=(int)a->p[0];for(int k=0;k<n;k++){const double*p=a->p+5+k*5;if(t<p[0]){a->q=p[1]+t*(p[2]+t*(p[3]/2+t*p[4]/6));a->v=p[2]+t*(p[3]+t*p[4]/2);a->a=p[3]+t*p[4];return;}t-=p[0];}
 a->q=a->p[2]+a->p[3]*t+a->p[4]*t*t/2;a->v=a->p[3]+a->p[4]*t;a->a=a->p[4];if(!a->p[61]&&a->age>=a->p[1])a->mode=0;
}
static void clamp_stop_roundoff(Axis*a,double lower,double upper){
 if(!isfinite(a->q)||fabs(a->v)>1e-9||fabs(a->a)>1e-9||!isfinite(a->v)||!isfinite(a->a))return;
 double bound=a->q<lower?lower:upper;
 // A completed polynomial can give a few ulps past its exact endpoint.
 if((a->q<lower||a->q>upper)&&fabs(a->q-bound)<=1e-12){
  a->q=bound;a->v=0.;a->a=0.;
 }
}
static void controls(Driver*c){
 mjModel*m=c->m;mjData*d=c->d;double v[128]={0},a[128]={0},eff[128];for(int j=0;j<N;j++){v[c->ids[23+j]]=c->ax[j].v;a[c->ids[23+j]]=c->ax[j].a;}
 mj_fullM(m,d,c->mass);for(int r=0;r<m->nv;r++){double e=0;for(int k=0;k<m->nv;k++)e+=c->mass[r*m->nv+k]*a[k];eff[r]=e+d->qfrc_bias[r]-d->qfrc_gravcomp[r]+m->dof_damping[r]*v[r];}
 for(int j=0;j<N;j++){int dof=c->ids[23+j],act=c->ids[46+j];double e=eff[dof];
  if(j<20){for(int k=0;k<6;k++)e+=c->mass[dof*m->nv+k]*(d->qacc[k]-a[k]);for(int w=20;w<23;w++){int k=c->ids[23+w];e+=c->mass[dof*m->nv+k]*(d->qacc[k]-a[k]);}d->ctrl[act]=c->ax[j].q+(c->caps[j*9+8]*c->ax[j].v+e)/c->caps[j*9+7];}
  else d->ctrl[act]=c->ax[j].v+e/c->caps[j*9+7];
  if(d->ctrl[act]<m->actuator_ctrlrange[2*act])d->ctrl[act]=m->actuator_ctrlrange[2*act];if(d->ctrl[act]>m->actuator_ctrlrange[2*act+1])d->ctrl[act]=m->actuator_ctrlrange[2*act+1];
 }
}
// Each output: sample_ns,simulation_s,revision,flags;23 refs(q,v,a);raw qpos/qvel/qacc/actuator_force.
int driver_run(Driver*c,int steps,double*out,int64_t*stamps,int inject_step,unsigned inject_mask,int inject_stop,int delay_us){
 if(steps<1||steps>20||c->m->nu!=N+2*c->gripper_count)return -1;mjModel*m=c->m;mjData*d=c->d;int stride=4+69+m->nq+3*m->nv+m->nu+36;
 for(int row=0;row<steps;row++){
  if(row==inject_step)driver_signal(c,inject_mask,inject_stop);if(delay_us>0){struct timespec t={0,delay_us*1000};nanosleep(&t,NULL);}
  Axis prior[N];memcpy(prior,c->ax,sizeof(prior));int64_t fence=now_ns();if(fence+2000000>=c->coverage)c->fault|=128;unsigned expired=0;int premode[N];
  for(int j=0;j<N;j++){Axis*a=&c->ax[j];int g=group(j);if(a->mode==1&&(atomic_load(&c->stop)||c->fault||atomic_load(&c->fences[g])!=a->generation||fence+2000000>=a->deadline||(!a->park&&a->budget<2000000)||fence+2000000>=a->feedback||fence+2000000>=c->video)){braking(a,c->caps[j*9+3]*(j<20?1:fabs(c->ax[j].p[60])),c->caps[j*9+4]*(j<20?1:fabs(c->ax[j].p[60])));expired|=1u<<g;}premode[j]=a->mode;sample(a,.002);if(premode[j]==1&&!a->park)a->budget-=2000000;}
  unsigned flags=0;for(int j=0;j<N;j++){
   Axis*a=&c->ax[j];
   if(j<20)clamp_stop_roundoff(a,c->caps[j*9],c->caps[j*9+1]);
   if(!isfinite(a->q)||!isfinite(a->v)||!isfinite(a->a)||a->q<c->caps[j*9]||a->q>c->caps[j*9+1]||fabs(a->v)>c->caps[j*9+2]+1e-9){
    if(!(c->fault&64)){c->rejected_axis=j;c->rejected_mode=premode[j];c->rejected_reference[0]=a->q;c->rejected_reference[1]=a->v;c->rejected_reference[2]=a->a;}
    memcpy(c->ax,prior,sizeof(prior));c->fault|=64;atomic_store(&c->stop,1);return row;
   }
  }
  // Body START control is the prior observed END. The auxiliary grippers
  // honor their own original input deadline before each actual interval.
  unsigned blocked=block_practice_reference(c,premode);
  if(blocked){
   double previous[N];
   for(int j=0;j<N;j++)previous[j]=d->ctrl[c->ids[46+j]];
   controls(c);
   for(int j=0;j<N;j++){
    if(blocked&(1u<<group(j)))premode[j]=0;
    else d->ctrl[c->ids[46+j]]=previous[j];
   }
   expired|=blocked;
  }
  gripper_controls(c,fence);
  int practice_impact=c->practice_stand&&!c->fault&&!atomic_load(&c->stop)&&body_speed_scale(c)==1.;
  int stand_loaded=practice_impact&&practice_stand_loaded(c);
  mj_checkPos(m,d);mj_checkVel(m,d);mj_step2(m,d);mj_forward(m,d);
  if(practice_impact)limit_practice_stand_impact(c,stand_loaded);
  controls(c);mj_forwardSkip(m,d,mjSTAGE_VEL,0);c->revision++;
  int64_t acquired=now_ns();if(acquired<=c->last_sample||fabs(d->time-c->last_simulation-.002)>1e-10)flags|=32;c->last_sample=acquired;c->last_simulation=d->time;double norm=0;for(int k=3;k<7;k++)norm+=d->qpos[k]*d->qpos[k];if(fabs(norm-1)>1e-8)flags|=16;double*r=out+row*stride;r[0]=(double)acquired;r[1]=d->time;r[2]=(double)c->revision;r[3]=expired;
  for(int j=0;j<N;j++){r[4+j]=c->ax[j].q;r[27+j]=c->ax[j].v;r[50+j]=c->ax[j].a;int q=c->ids[j],v=c->ids[23+j],u=c->ids[46+j];if(j<20&&(d->qpos[q]<m->jnt_range[2*m->dof_jntid[v]]||d->qpos[q]>m->jnt_range[2*m->dof_jntid[v]+1]))flags|=2;if(fabs(d->qvel[v])>c->caps[j*9+5]+1e-8)flags|=4;if(fabs(d->qfrc_actuator[v])>c->caps[j*9+6]+1e-8)flags|=8;}
  memcpy(r+73,d->qpos,m->nq*8);memcpy(r+73+m->nq,d->qvel,m->nv*8);memcpy(r+73+m->nq+m->nv,d->qacc,m->nv*8);memcpy(r+73+m->nq+2*m->nv,d->actuator_force,m->nu*8);double*geometry=r+73+m->nq+2*m->nv+m->nu;memcpy(geometry,d->qfrc_actuator,m->nv*8);geometry+=m->nv;for(int k=0;k<2;k++){memcpy(geometry,d->site_xpos+3*c->sites[k],3*8);memcpy(geometry+3,d->site_xmat+9*c->sites[k],9*8);geometry+=12;}memcpy(geometry,d->xpos+3*c->base,3*8);memcpy(geometry+3,d->xmat+9*c->base,9*8);
  for(int k=73;k<stride;k++)if(!isfinite(r[k]))flags|=16;
  if(c->fault&128)flags|=128;if(flags){c->fault|=flags;if(flags&~128u)atomic_store(&c->stop,1);}stamps[166*row]=fence;stamps[166*row+1]=acquired;stamps[166*row+2]=flags;stamps[166*row+3]=c->video;stamps[166*row+4]=atomic_load(&c->stop);for(int j=0;j<N;j++){Axis*a=&c->ax[j];int64_t*b=stamps+166*row+5+j*6;b[0]=a->deadline;b[1]=a->budget;b[2]=a->generation;b[3]=a->mode;b[4]=a->sequence;b[5]=a->feedback;stamps[166*row+143+j]=premode[j];}
 }
 return steps;
}
