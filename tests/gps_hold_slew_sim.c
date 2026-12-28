#include <math.h>
#include <assert.h>
#include <stdio.h>
#include "flight/gps_hold_controller.h"
#define PI 3.14159265358979323846f
static h3cConfig_t cfg(void){return (h3cConfig_t){.trackingTolerance=.3f,.kpRadial=1,.kiRadial=.2f,.kdRadial=2,.kpAxial=4,.kiAxial=.3f,.kdAxial=5.6f,.brakingAccel=10,.brakingMin=2,.brakingTime=1,.slewAccel=2,.jerk=50,.slewDecel=2,.slewAccelTime=3,.slewDecelTime=1,.slewAccelJerk=2.5f,.slewDecelJerk=2.5f,.accelFF=1,.slewAccelZ=3,.slewDecelZ=5,.slewAccelTimeZ=1,.slewDecelTimeZ=.5f,.slewAccelJerkZ=5,.slewDecelJerkZ=10,.rate=300,.angularAccel=1500,.alignStart=45,.alignFull=15,.exitSpeed=.6f,.settle=.3f,.blend=.2f,.hoverPitch=5,.pitchMin=-14,.pitchMax=14,.maxXY=7,.maxZ=5,.minZ=.3f,.deadbandXY=.02f,.deadbandZ=3,.integralMax=3,.tiltLow=45,.tiltLowSpeed=7,.tiltHighSpeed=13,.airflowComp=1,.rotorRadius=.25f,.uprightOnly=true};}
int main(void) {
 for(int trial=0;trial<3;trial++){
 h3cConfig_t c=cfg(); h3cInput_t i={.request=true,.valid=true,.dt=.005f,.pitch=5,.appliedPitch=5,.captureSampleValid=true,.rpm=2300};h3cState_t s;h3cReset(&s);
 float th=0,pitch=5,rate=0;
 for(int k=0;k<4000;k++){
   i.cyclic[0]=(!trial||trial==2)&&k>=400&&k<1000?.7f:0;
   i.pitch=(trial==1||trial==2)&&k>=400&&k<1000?10:5;
   const float co=cosf(th),si=sinf(th);
   i.r[0][0]=co;i.r[0][2]=si;i.r[1][1]=-1;i.r[2][0]=-si;i.r[2][2]=co;
   i.gyro[1]=rate;i.appliedPitch=pitch;
   assert(h3cStep(&s,&c,&i));
   rate+=(s.rate[1]-rate)*.005f/.035f;th+=rate*(PI/180)*.005f;
   pitch+=(s.pitch-pitch)*.005f/.07f;
   float axial=i.v[0]*sinf(th)+i.v[2]*cosf(th);
   float ph=atan2f(axial,i.rpm*.1047197551f*c.rotorRadius)*180/PI;
   float thrust=9.80665f*(pitch-ph)/5;
   i.a[0]=thrust*sinf(th)-.015f*fabsf(i.v[0])*i.v[0];i.a[2]=thrust*cosf(th)-9.80665f-.01f*fabsf(i.v[2])*i.v[2];
   for(unsigned j=0;j<3;j++){i.v[j]+=i.a[j]*i.dt;i.p[j]+=i.v[j]*i.dt;}
   if(k==1000)printf("release trial %d p %.2f %.2f target %.2f %.2f speed %.2f %.2f\n",trial,i.p[0],i.p[2],s.target[0],s.target[2],i.v[0],i.v[2]);
 }
 printf("trial %d final mode %d p %.3f %.3f target %.3f %.3f speed %.3f %.3f\n",trial,s.mode,i.p[0],i.p[2],s.target[0],s.target[2],i.v[0],i.v[2]);
 assert(s.mode==H3C_HOLD);assert(hypotf(i.v[0],i.v[2])<.2f);assert(hypotf(i.p[0]-s.target[0],i.p[2]-s.target[2])<.5f);
 }
}
