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
 puts("native per-instance budget and Stop fences passed (no model/physics)");return 0;
}
