#pragma once
// Portable C++11. No sensor reads, pin assignments, PWM writes, heap, or Arduino dependency.
#include <cmath>
#include <cstddef>

namespace booster {
constexpr float kPi=3.14159265358979323846f;
constexpr float kDegToRad=kPi/180.0f;
inline bool finite(float x) { return std::isfinite(x); }
inline float clamp(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
inline float lerp(float a,float b,float t) { return a+t*(b-a); }
struct Vec3 {
  float x,y,z;
  constexpr Vec3(float X=0,float Y=0,float Z=0):x(X),y(Y),z(Z) {}
};
inline bool finite(Vec3 v) { return finite(v.x)&&finite(v.y)&&finite(v.z); }
struct Gains {
  float kpX,kdX,kpY,kdY,kdZ;
  constexpr Gains(float px=0,float dx=0,float py=0,float dy=0,float dz=0)
    :kpX(px),kdX(dx),kpY(py),kdY(dy),kdZ(dz) {}
};
struct Geometry {
  float L_m,a_m;
  constexpr Geometry(float L=0,float a=0):L_m(L),a_m(a) {}
};
struct Input {
  // Small angular error about BODY x,y, measured relative to upright.
  // Positive x error -> negative x corrective torque at zero rate.
  float errorX_rad=0,errorY_rad=0;
  Vec3 rate_rad_s;
  float availableFanThrust_N=0; // actual/estimated current thrust, NOT requested throttle
};
inline bool validGains(Gains g) {
  return finite(g.kpX)&&finite(g.kdX)&&finite(g.kpY)&&finite(g.kdY)&&finite(g.kdZ)
    &&g.kpX>=0&&g.kdX>=0&&g.kpY>=0&&g.kdY>=0&&g.kdZ>=0;
}
inline Vec3 torqueRequest(const Input &s,Gains g) {
  return Vec3(-g.kpX*s.errorX_rad-g.kdX*s.rate_rad_s.x,
              -g.kpY*s.errorY_rad-g.kdY*s.rate_rad_s.y,-g.kdZ*s.rate_rad_s.z);
}
inline bool mix(Vec3 tau,Geometry g,float force[4]) {
  if(!finite(tau)||!finite(g.L_m)||!finite(g.a_m)||g.L_m<=0||g.a_m<=0) return false;
  const float x=tau.x/(2*g.L_m),y=tau.y/(2*g.L_m),z=tau.z/(4*g.a_m);
  force[0]=x+z;force[1]=y+z;force[2]=-x+z;force[3]=-y+z;
  for(int i=0;i<4;i++) if(!finite(force[i])) return false;
  return true;
}
inline Vec3 torqueFromForces(const float f[4],Geometry g) {
  return Vec3(g.L_m*(f[0]-f[2]),g.L_m*(f[1]-f[3]),g.a_m*(f[0]+f[1]+f[2]+f[3]));
}

// ---- Physics method ----
// F = .5*rho*V(T)^2*area*liftSlope*eta*delta.
// V(T)^2 = referenceSpeed^2*T/referenceThrust is an ASSUMPTION to fit/validate.
// The inferred T is net EDF thrust at the selected calibration convention,
// before additional vane-deflection loss; do not infer V from arbitrary throttle.
struct Physics {
  float rho_kg_m3=0,area_m2=0,liftSlope_per_rad=0,eta=0;
  float referenceSpeed_m_s=0,referenceThrust_N=0;
  float minThrust_N=0,maxThrust_N=0,maxLinearAngle_rad=0;
};
inline bool validPhysics(const Physics &p) {
  const float v[]={p.rho_kg_m3,p.area_m2,p.liftSlope_per_rad,p.eta,
    p.referenceSpeed_m_s,p.referenceThrust_N,p.minThrust_N,p.maxThrust_N,p.maxLinearAngle_rad};
  for(unsigned i=0;i<sizeof(v)/sizeof(v[0]);i++) if(!finite(v[i])||v[i]<=0) return false;
  return p.maxThrust_N>p.minThrust_N&&p.eta<=1&&p.maxLinearAngle_rad<kPi/2;
}
inline bool physicsSlope(const Physics &p,float thrust,float &k) {
  if(!validPhysics(p)||!finite(thrust)||thrust<p.minThrust_N||thrust>p.maxThrust_N) return false;
  k=.5f*p.rho_kg_m3*p.referenceSpeed_m_s*p.referenceSpeed_m_s*
    (thrust/p.referenceThrust_N)*p.area_m2*p.liftSlope_per_rad*p.eta;
  return finite(k)&&k>0; // N per radian
}

// ---- Lookup method ----
// force_N is thrust-major: forces at every angle for thrust[0], then thrust[1], ...
// All grids for one vane share the same angle knots. Different vanes may differ.
// Use the pre-stall monotonic branch. Tables must contain a zero-angle/zero-force knot.
struct Table {
  const float *angle_rad=nullptr,*thrust_N=nullptr,*force_N=nullptr;
  size_t angleCount=0,thrustCount=0;
};
inline bool validTable(const Table &t) {
  if(!t.angle_rad||!t.thrust_N||!t.force_N||t.angleCount<3||t.thrustCount<2) return false;
  if(t.angleCount>65||t.thrustCount>32) return false;
  if(t.angle_rad[0]>=0||t.angle_rad[t.angleCount-1]<=0) return false;
  size_t zero=t.angleCount;
  for(size_t j=0;j<t.angleCount;j++) {
    if(!finite(t.angle_rad[j])||std::fabs(t.angle_rad[j])>=kPi/2) return false;
    if(j&&t.angle_rad[j]<=t.angle_rad[j-1]) return false;
    if(std::fabs(t.angle_rad[j])<1.e-7f) zero=j;
  }
  if(zero==t.angleCount) return false;
  for(size_t i=0;i<t.thrustCount;i++) {
    if(!finite(t.thrust_N[i])||t.thrust_N[i]<=0) return false;
    if(i&&t.thrust_N[i]<=t.thrust_N[i-1]) return false;
    const float *row=t.force_N+i*t.angleCount;
    for(size_t j=0;j<t.angleCount;j++) {
      if(!finite(row[j])||(j&&row[j]<=row[j-1])) return false;
    }
    if(std::fabs(row[zero])>1.e-5f) return false;
  }
  return true;
}
inline size_t segment(const float *x,size_t n,float v) {
  for(size_t i=0;i<n-1;i++) if(v<=x[i+1]) return i;
  return n-2;
}
inline float rowForce(const Table &t,size_t row,size_t col) { return t.force_N[row*t.angleCount+col]; }
inline float interpolatedForceKnot(const Table &t,size_t row,float fraction,size_t col) {
  return lerp(rowForce(t,row,col),rowForce(t,row+1,col),fraction);
}
inline bool tableForward(const Table &t,float thrust,float angle,float &force) {
  if(!validTable(t)||!finite(thrust)||!finite(angle)||thrust<t.thrust_N[0]
     ||thrust>t.thrust_N[t.thrustCount-1]||angle<t.angle_rad[0]||angle>t.angle_rad[t.angleCount-1]) return false;
  const size_t i=segment(t.thrust_N,t.thrustCount,thrust),j=segment(t.angle_rad,t.angleCount,angle);
  const float u=(thrust-t.thrust_N[i])/(t.thrust_N[i+1]-t.thrust_N[i]);
  const float v=(angle-t.angle_rad[j])/(t.angle_rad[j+1]-t.angle_rad[j]);
  force=lerp(interpolatedForceKnot(t,i,u,j),interpolatedForceKnot(t,i,u,j+1),v);
  return finite(force);
}
inline bool tableInverse(const Table &t,float thrust,float force,float &angle) {
  if(!validTable(t)||!finite(thrust)||!finite(force)||thrust<t.thrust_N[0]
    ||thrust>t.thrust_N[t.thrustCount-1]) return false;
  const size_t i=segment(t.thrust_N,t.thrustCount,thrust);
  const float u=(thrust-t.thrust_N[i])/(t.thrust_N[i+1]-t.thrust_N[i]);
  const float lo=interpolatedForceKnot(t,i,u,0),hi=interpolatedForceKnot(t,i,u,t.angleCount-1);
  // Small tolerance for roundoff at the bounds; never extrapolate physically.
  if(force<lo-1.e-5f||force>hi+1.e-5f) return false;
  force=clamp(force,lo,hi);
  for(size_t j=0;j<t.angleCount-1;j++) {
    const float a=interpolatedForceKnot(t,i,u,j),b=interpolatedForceKnot(t,i,u,j+1);
    if(force<=b) {
      angle=lerp(t.angle_rad[j],t.angle_rad[j+1],(force-a)/(b-a));return finite(angle);
    }
  }
  return false;
}

enum class Method { Physics,Lookup };
struct Model {
  Method method=Method::Physics;
  Physics physics[4];
  Table table[4];
};
inline bool angleDomain(const Model &m,int i,float &lo,float &hi) {
  if(i<0||i>3) return false;
  if(m.method==Method::Physics) {
    if(!validPhysics(m.physics[i])) return false;
    hi=m.physics[i].maxLinearAngle_rad;lo=-hi;return true;
  }
  if(m.method!=Method::Lookup||!validTable(m.table[i])) return false;
  lo=m.table[i].angle_rad[0];hi=m.table[i].angle_rad[m.table[i].angleCount-1];return true;
}
inline bool forward(const Model &m,int i,float thrust,float angle,float &force) {
  float lo,hi;
  if(!angleDomain(m,i,lo,hi)||!finite(angle)||angle<lo||angle>hi) return false;
  if(m.method==Method::Lookup) return tableForward(m.table[i],thrust,angle,force);
  float k;
  if(!physicsSlope(m.physics[i],thrust,k)) return false;
  force=k*angle;return finite(force);
}
inline bool inverse(const Model &m,int i,float thrust,float force,float &angle) {
  if(i<0||i>3||!finite(force)) return false;
  if(m.method==Method::Lookup) return tableInverse(m.table[i],thrust,force,angle);
  if(m.method!=Method::Physics) return false;
  float k;
  if(!physicsSlope(m.physics[i],thrust,k)) return false;
  angle=force/k;
  const float limit=m.physics[i].maxLinearAngle_rad;
  if(!finite(angle)||std::fabs(angle)>limit+1.e-6f) return false;
  angle=clamp(angle,-limit,limit);return true;
}
enum class Error { None,Input,Geometry,Model,Limits,Inversion };
struct Output {
  bool valid=false,limited=false;
  Error error=Error::Input;
  Vec3 requestedTorque,allocatedTorque;
  float requestedForce_N[4]={},allocatedForce_N[4]={},vane_rad[4]={};
  float allocationScale=0;
};
inline Output control(const Input &s,Gains gains,Geometry geo,const Model &model,const float maxAngle_rad[4]) {
  Output o;
  if(!finite(s.errorX_rad)||!finite(s.errorY_rad)||!finite(s.rate_rad_s)
     ||!finite(s.availableFanThrust_N)||s.availableFanThrust_N<=0||!validGains(gains)) return o;
  if(!maxAngle_rad) {o.error=Error::Limits;return o;}
  o.requestedTorque=torqueRequest(s,gains);
  if(!mix(o.requestedTorque,geo,o.requestedForce_N)) {o.error=Error::Geometry;return o;}
  float factor=1;
  for(int i=0;i<4;i++) {
    float lo,hi,fmin,fmax;
    if(!finite(maxAngle_rad[i])||maxAngle_rad[i]<=0||maxAngle_rad[i]>=kPi/2) {o.error=Error::Limits;return o;}
    if(!angleDomain(model,i,lo,hi)) {o.error=Error::Model;return o;}
    lo=std::fmax(lo,-maxAngle_rad[i]);hi=std::fmin(hi,maxAngle_rad[i]);
    if(lo>=0||hi<=0) {o.error=Error::Limits;return o;}
    if(!forward(model,i,s.availableFanThrust_N,lo,fmin)||!forward(model,i,s.availableFanThrust_N,hi,fmax)
       ||fmin>=0||fmax<=0) {o.error=Error::Model;return o;}
    const float f=o.requestedForce_N[i];
    if(f>fmax) factor=std::fmin(factor,fmax/f);
    if(f<fmin) factor=std::fmin(factor,fmin/f);
  }
  // Scale ALL four requests together, preserving torque direction/ratios.
  // This is proportional allocation, not a priority-aware optimal allocator.
  for(int i=0;i<4;i++) {
    o.allocatedForce_N[i]=factor*o.requestedForce_N[i];
    if(!inverse(model,i,s.availableFanThrust_N,o.allocatedForce_N[i],o.vane_rad[i])) {
      o.error=Error::Inversion;return o;
    }
  }
  o.allocatedTorque=torqueFromForces(o.allocatedForce_N,geo);
  o.allocationScale=factor;o.limited=factor<.99999f;o.valid=true;o.error=Error::None;
  return o;
}

// Linkage mapping is separate from the aerodynamic model. Calibrate each actual
// vane angle against servo pulse, in order of increasing aerodynamic vane angle.
struct Linkage {
  const float *vane_rad=nullptr,*pulse_us=nullptr;
  size_t count=0;
};
inline bool validLinkage(const Linkage &l) {
  if(!l.vane_rad||!l.pulse_us||l.count<3||l.count>65) return false;
  float direction=0;
  for(size_t i=0;i<l.count;i++) {
    if(!finite(l.vane_rad[i])||!finite(l.pulse_us[i])||l.pulse_us[i]<500||l.pulse_us[i]>2500) return false;
    if(i) {
      const float d=l.pulse_us[i]-l.pulse_us[i-1];
      if(l.vane_rad[i]<=l.vane_rad[i-1]||d==0) return false;
      if(i==1) direction=d;
      else if(d*direction<=0) return false;
    }
  }
  return l.vane_rad[0]<0&&l.vane_rad[l.count-1]>0;
}
inline bool pulseForAngle(const Linkage &l,float angle,float &pulse) {
  if(!validLinkage(l)||!finite(angle)||angle<l.vane_rad[0]||angle>l.vane_rad[l.count-1]) return false;
  const size_t j=segment(l.vane_rad,l.count,angle);
  pulse=lerp(l.pulse_us[j],l.pulse_us[j+1],(angle-l.vane_rad[j])/(l.vane_rad[j+1]-l.vane_rad[j]));
  return finite(pulse);
}
// All-or-nothing: on failure, caller-owned pulse values remain untouched.
inline bool pulsesForOutput(const Output &o,const Linkage linkage[4],float pulse_us[4]) {
  if(!o.valid||!linkage||!pulse_us) return false;
  float tmp[4];
  for(int i=0;i<4;i++) if(!pulseForAngle(linkage[i],o.vane_rad[i],tmp[i])) return false;
  for(int i=0;i<4;i++) pulse_us[i]=tmp[i];
  return true;
}
}
