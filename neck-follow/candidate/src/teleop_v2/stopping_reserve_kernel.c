/* Exact signed finite-jerk brake algebra; no motion/geometry authority. */
#include <math.h>
#include <stddef.h>
#include <stdint.h>
static double st(double v,double A,double J){v=fabs(v);return v<=A*A/J?2*sqrt(v/J):v/A+A/J;}
static int box(double vl,double vh,double al,double ah,double A,double J,double*r){
 if(!isfinite(vl)||!isfinite(vh)||!isfinite(al)||!isfinite(ah)||!(A>0)||!(J>0)||vl>vh||al>ah||al< -A-1e-9||ah>A+1e-9)return 1;
 r[0]=INFINITY;r[1]=-INFINITY;r[2]=r[3]=0;
 for(int sg=1;sg>=-1;sg-=2){
  if(sg>0?ah<0:al>0)continue;
  double l=fmax(0,sg>0?al:-ah),h=fmax(0,sg>0?ah:-al),tl=l/J,th=h/J;
  double cl=fmin(fmin(vl*tl,vl*th),fmin(vh*tl,vh*th));
  double ch=fmax(fmax(vl*tl,vl*th),fmax(vh*tl,vh*th));double bl,bh;
  if(sg>0){bl=vl+l*l/(2*J);bh=vh+h*h/(2*J);cl+=l*l*l/(3*J*J);ch+=h*h*h/(3*J*J);}
  else{bl=vl-h*h/(2*J);bh=vh-l*l/(2*J);cl-=h*h*h/(3*J*J);ch-=l*l*l/(3*J*J);}
  int inc=vl>=0&&bl>=0,dec=vh<=0&&bh<=0;
  double il=inc?0:dec?fmin(0,cl):fmin(fmin(vl,bl),0)*th;
  double ih=dec?0:inc?fmax(0,ch):fmax(fmax(vh,bh),0)*th;
  double t0=st(bl,A,J),t1=st(bh,A,J),dl=.5*bl*t0,dh=.5*bh*t1;
  r[0]=fmin(r[0],fmin(fmin(il,cl+fmin(0,dl)),0));
  r[1]=fmax(r[1],fmax(fmax(ih,ch+fmax(0,dh)),0));r[2]=fmax(r[2],th+fmax(t0,t1));
  r[3]=fmax(r[3],fmax(fmax(fabs(vl),fabs(vh)),fmax(fabs(bl),fabs(bh))));
 }
 for(int i=0;i<4;i++)if(!isfinite(r[i]))return 1;return 0;
}
int teleop_stopping_set_v1(size_t n,const double*q,const double*v,const double*a,const double*V,const double*A,const double*J,const double*M,const uint8_t*mask,double reaction,double*out){
 if(n<1||n>20||!isfinite(reaction)||reaction<0||reaction>.065)return 1;
 for(size_t i=0;i<n;i++){
  if(!isfinite(q[i])||!isfinite(v[i])||!isfinite(a[i])||!isfinite(V[i])||!isfinite(A[i])||!isfinite(J[i])||!isfinite(M[i])||V[i]<=0||A[i]<=0||J[i]<=0||M[i]<V[i]||mask[i]>1||fabs(a[i])>A[i]+1e-10||fabs(v[i])>M[i]+1e-10)return 2;
  double t=mask[i]?reaction:0;if(t&&fabs(v[i])>V[i]+1e-10)return 3;
  double vl=fmax(v[i]-A[i]*t,v[i]+a[i]*t-.5*J[i]*t*t),vh=fmin(v[i]+A[i]*t,v[i]+a[i]*t+.5*J[i]*t*t);
  double al=t?fmax(-A[i],a[i]-J[i]*t):a[i],ah=t?fmin(A[i],a[i]+J[i]*t):a[i];
  double ql=fmin(0,v[i]*t)-.5*A[i]*t*t,qh=fmax(0,v[i]*t)+.5*A[i]*t*t;
  if(t){vl=fmax(vl,-V[i]);vh=fmin(vh,V[i]);ql=fmax(ql,-V[i]*t);qh=fmin(qh,V[i]*t);}
  double b[4],im[4];if(box(vl,vh,al,ah,A[i],J[i],b)||box(v[i],v[i],a[i],a[i],A[i],J[i],im))return 4;
  double low=fmin(q[i]+fmin(ql,ql+b[0]),q[i]+im[0]),high=fmax(q[i]+fmax(qh,qh+b[1]),q[i]+im[1]);
  double ep=32*0x1p-52*(1+fabs(q[i])+fmax(fabs(low),fabs(high)));
  out[i]=low-ep;out[n+i]=high+ep;out[2*n+i]=fmax(b[2],im[2]);out[3*n+i]=fmax(fabs(fmin(b[0],im[0])),fabs(fmax(b[1],im[1])));out[4*n+i]=fmax(q[i]-low,high-q[i])+ep;out[5*n+i]=fmax(b[3],im[3]);
  out[6*n+i]=q[i]+im[0]-ep;out[7*n+i]=q[i]+im[1]+ep;out[8*n+i]=im[2];out[9*n+i]=fmax(fabs(im[0]),fabs(im[1]));out[10*n+i]=out[9*n+i]+ep;out[11*n+i]=im[3];
  for(int k=0;k<12;k++)if(!isfinite(out[k*n+i]))return 5;
 }
 return 0;
}
