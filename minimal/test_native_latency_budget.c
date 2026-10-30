/* Tests native admission logic without constructing/stepping a MuJoCo model. */
#include "native_driver/driver.c"
#include <assert.h>
#include <stdio.h>
static int attempt(int64_t lifetime,int64_t delta,int64_t budget,int stop){
 Driver c={0}; c.input_lifetime=lifetime;atomic_store(&c.stop,stop);
 for(int j=0;j<N;j++)c.ax[j].sequence=-1;
 double program[N*K]={0};int64_t meta[37]={0};int64_t now=now_ns();
 meta[0]=now+delta;meta[1]=budget;meta[2]=now+2000000000;meta[3]=0;meta[4]=1;meta[36]=now+2000000000;
 return driver_install(&c,program,meta,1);
}
int main(void){
 assert(attempt(200000000,300000000,300000000,0)==1);
 assert(attempt(400000000,300000000,300000000,0)==0);
 assert(attempt(400000000,500000000,300000000,0)==1);
 assert(attempt(400000000,300000000,400000001,0)==1);
 assert(attempt(400000000,300000000,300000000,1)==1);
 assert(attempt(500000000,450000000,450000000,0)==0);
 assert(attempt(400000000,450000000,450000000,0)==1);
 assert(attempt(500000000,450000000,500000001,0)==1);
 assert(attempt(500000000,450000000,450000000,1)==1);
 Driver recovery={0};int64_t t=now_ns();
 assert(driver_recover_collision(&recovery,t+199000000)==1);
 assert(driver_recover_collision(&recovery,t+201000000)==0);
 mjModel model={0};mjData data={0};double qpos[N]={0},caps[N*9]={0};int ids[N*3];
 model.nq=model.nv=model.nu=N;model.opt.integrator=mjINT_IMPLICITFAST;model.opt.timestep=.002;data.qpos=qpos;
 for(int j=0;j<N;j++)ids[j]=ids[N+j]=ids[2*N+j]=j;
 int64_t lifetimes[]={200000000,400000000,500000000,500000001};
 for(int i=0;i<4;i++){void* owner=driver_create(&model,&data,ids,caps,lifetimes[i]);assert((owner!=NULL)==(i<3));driver_destroy(owner);}
 puts("native per-instance budget and Stop fences passed (no model/physics)");return 0;
}
