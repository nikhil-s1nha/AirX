#include "BoosterControl.h"
#include <cassert>
#include <cstdio>
#include <limits>
#include <random>
using namespace booster;
static unsigned checks=0;
void checked(bool ok,int line) { ++checks;if(!ok) {std::fprintf(stderr,"FAILED check %u at line %d\n",checks,line);std::abort();} }
#define check(x) checked((x),__LINE__)
void near(float a,float b,float tolerance=2.e-5f) {if(std::fabs(a-b)>=tolerance)std::fprintf(stderr,"near: %.9g versus %.9g\n",a,b);check(std::fabs(a-b)<tolerance);}
const float angles[]={-15*kDegToRad,-10*kDegToRad,-5*kDegToRad,0,5*kDegToRad,10*kDegToRad,15*kDegToRad};
const float thrusts[]={8,14.2f,20.4f};
const float forces[]={-.40f,-.30f,-.16f,0,.16f,.30f,.40f,
 -.71f,-.53f,-.28f,0,.28f,.53f,.71f,-1.02f,-.76f,-.40f,0,.40f,.76f,1.02f};
Model makeModel(Method method) {
 Model m;m.method=method;
 for(int i=0;i<4;i++) {
  Physics &p=m.physics[i];p.rho_kg_m3=1.225f;p.area_m2=.00105f;p.liftSlope_per_rad=2.46f;
  p.eta=.9f;p.referenceSpeed_m_s=47.5f;p.referenceThrust_N=14.2f;
  p.minThrust_N=8;p.maxThrust_N=20.4f;p.maxLinearAngle_rad=15*kDegToRad;
  Table &t=m.table[i];t.angle_rad=angles;t.thrust_N=thrusts;t.force_N=forces;t.angleCount=7;t.thrustCount=3;
 }
 return m;
}
Vec3 physicalTorque(const float *f,Geometry g) {
 // Independent cross-product implementation verifies mixer signs and lever arms.
 const Vec3 r[]={Vec3(g.a_m,0,-g.L_m),Vec3(0,g.a_m,-g.L_m),Vec3(-g.a_m,0,-g.L_m),Vec3(0,-g.a_m,-g.L_m)};
 const Vec3 v[]={Vec3(0,f[0],0),Vec3(-f[1],0,0),Vec3(0,-f[2],0),Vec3(f[3],0,0)};
 Vec3 tau;
 for(int i=0;i<4;i++) {
  tau.x+=r[i].y*v[i].z-r[i].z*v[i].y;
  tau.y+=r[i].z*v[i].x-r[i].x*v[i].z;
  tau.z+=r[i].x*v[i].y-r[i].y*v[i].x;
 }
 return tau;
}
int main() {
 Geometry g(.170f,.0215f);
 Gains gains(.2223f,.1482f,.2223f,.1482f,.005f);
 const float limits[]={15*kDegToRad,15*kDegToRad,15*kDegToRad,15*kDegToRad};
 Model p=makeModel(Method::Physics),t=makeModel(Method::Lookup);
 std::mt19937 rng(42);std::uniform_real_distribution<float> d(-1,1);
 for(int i=0;i<2000;i++) {
  Vec3 requested(d(rng),d(rng),d(rng));float f[4];check(mix(requested,g,f));
  const Vec3 actual=physicalTorque(f,g);
  near(actual.x,requested.x);near(actual.y,requested.y);near(actual.z,requested.z);
 }
 for(int method=0;method<2;method++) {
  const Model &m=method?p:t;
  for(int i=0;i<1000;i++) {
   const float T=8+12.4f*(d(rng)+1)*.5f,delta=d(rng)*14.9f*kDegToRad;
   float F,back;check(forward(m,0,T,delta,F));check(inverse(m,0,T,F,back));near(delta,back);
   Input in;in.availableFanThrust_N=T;in.errorX_rad=d(rng);in.errorY_rad=d(rng);
   in.rate_rad_s=Vec3(d(rng),d(rng),d(rng));const Output o=control(in,gains,g,m,limits);
   check(o.valid);near(o.allocatedTorque.x,o.allocationScale*o.requestedTorque.x);
   near(o.allocatedTorque.y,o.allocationScale*o.requestedTorque.y);
   near(o.allocatedTorque.z,o.allocationScale*o.requestedTorque.z);
   for(int j=0;j<4;j++) {
    check(std::fabs(o.vane_rad[j])<=limits[j]+1.e-6f);
    float achieved;check(forward(m,j,T,o.vane_rad[j],achieved));near(achieved,o.allocatedForce_N[j]);
   }
  }
 }
 float F,angle;check(tableForward(t.table[0],14.2f,5*kDegToRad,F));near(F,.28f);
 check(tableInverse(t.table[0],14.2f,.405f,angle));near(angle,7.5f*kDegToRad);
 check(tableForward(t.table[0],11.1f,5*kDegToRad,F));near(F,.22f);
 check(!tableInverse(t.table[0],14.2f,10,angle));
 check(!tableForward(t.table[0],30,0,F));
 check(!inverse(p,0,14.2f,100,angle));
 Input s;s.availableFanThrust_N=14.2f;s.errorX_rad=5*kDegToRad;
 const Vec3 tau=torqueRequest(s,gains);check(tau.x<0);near(tau.y,0);near(tau.z,0);
 s.rate_rad_s.z=.5f;near(torqueRequest(s,gains).z,-.0025f);
 s.errorX_rad=2.0f;s.errorY_rad=-1.5f;const Output limited=control(s,gains,g,p,limits);
 check(limited.valid&&limited.limited&&limited.allocationScale<1);
 Model different=p;different.physics[2].eta=.1f;
 check(control(s,gains,g,different,limits).allocationScale<limited.allocationScale);
 s.availableFanThrust_N=0;check(!control(s,gains,g,p,limits).valid);
 s.availableFanThrust_N=14.2f;s.errorX_rad=std::numeric_limits<float>::quiet_NaN();
 check(!control(s,gains,g,p,limits).valid);
 s.errorX_rad=.1f;check(!control(s,gains,Geometry(),p,limits).valid);
 p.physics[0].area_m2=0;check(!control(s,gains,g,p,limits).valid);
 float invalid[21];for(int i=0;i<21;i++) invalid[i]=forces[i];
 t.table[0].force_N=invalid;invalid[6]=invalid[5];check(!validTable(t.table[0]));
 invalid[6]=forces[6];invalid[3]=.02f;check(!validTable(t.table[0]));
 t.table[0].force_N=forces;check(validTable(t.table[0]));
 const float la[]={-15*kDegToRad,0,15*kDegToRad};
 const float lp[]={1900,1500,1100};Linkage l;l.vane_rad=la;l.pulse_us=lp;l.count=3;
 check(validLinkage(l));float pulse;check(pulseForAngle(l,7.5f*kDegToRad,pulse));near(pulse,1300);
 check(!pulseForAngle(l,20*kDegToRad,pulse));
 Linkage links[4]={l,l,l,l};float pulses[4]={42,42,42,42};Output invalidOutput;
 check(!pulsesForOutput(invalidOutput,links,pulses));near(pulses[0],42);
 check(pulsesForOutput(limited,links,pulses));
 for(int i=0;i<4;i++) check(pulses[i]>=1100&&pulses[i]<=1900);
 std::printf("PASS: %u assertions (mixer geometry, both inverses, joint limits, bad inputs, linkage mapping).\n",checks);
 // Same sample as Arduino dry-run example, emitted for review.
 s.errorX_rad=5*kDegToRad;s.errorY_rad=-3*kDegToRad;
 s.rate_rad_s=Vec3(.1f,-.05f,.4f);s.availableFanThrust_N=14.2f;
 for(Method method:{Method::Physics,Method::Lookup}) {
  Model m=makeModel(method);Output o=control(s,gains,g,m,limits);
  std::printf("%s: torque=(%.6f,%.6f,%.6f) Nm; scale=%.5f\n",method==Method::Physics?"Physics":"Lookup",o.requestedTorque.x,o.requestedTorque.y,o.requestedTorque.z,o.allocationScale);
  for(int i=0;i<4;i++) std::printf(" V%d: %.6f N -> %.4f deg\n",i+1,o.allocatedForce_N[i],o.vane_rad[i]/kDegToRad);
 }
}
