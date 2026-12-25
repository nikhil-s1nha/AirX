#pragma once
#include "BoosterControl.h"
#include <cstring>

namespace airx {
enum Mode { Legacy=0,Physics=1,Lookup=2 };
struct Params {
  float kpx=6.75f,kdx=.585f,kpy=1.0f,kdy=.5f,kdz=.005f;
  float koffx=0.0f,koffy=0.0f; // constant torque offset N.m toward +tilt (stand only: cancels the stand's restoring torque; 0 = off)
  float kffx=2.1f,kffy=0.0f;   // feedforward N.m/rad: extra torque in proportion to the commanded lean (0 = off). X 2.1 from the stand leanchecks; Y untuned
  float L=.170f,radius=.0215f,rho=1.225f,area=.00105f,slope=2.46f,eta=.9f;
  float vref=47.5f,tref=14.2f,minThrust=.5f,maxThrust=60.0f;
  float angleLimit=40.0f,linearLimit=45.0f,motorTau=.12f,previewThrust=14.2f;
  // Repository convention: +mechanical vane angle makes NEGATIVE tangential force.
  float forceSign=-1;
};
struct Key { const char *name;float Params::*member;float lo,hi; };
inline const Key *keys(size_t &n) {
  static const Key list[]={
    {"tkpx",&Params::kpx,0,20},{"tkdx",&Params::kdx,0,5},{"tkpy",&Params::kpy,0,20},{"tkdy",&Params::kdy,0,5},{"tkdz",&Params::kdz,0,.1f},{"tkox",&Params::koffx,-1,1},{"tkoy",&Params::koffy,-1,1},{"tkffx",&Params::kffx,0,10},{"tkffy",&Params::kffy,0,10},
    {"tlever",&Params::L,.02f,.5f},{"trad",&Params::radius,.003f,.06f},{"trho",&Params::rho,.5f,2},
    {"tarea",&Params::area,.0001f,.01f},{"tslope",&Params::slope,.1f,8},{"teta",&Params::eta,.05f,1},
    {"tvref",&Params::vref,5,150},{"ttref",&Params::tref,1,60},{"ttmin",&Params::minThrust,.1f,20},{"ttmax",&Params::maxThrust,1,100},
    {"tlimit",&Params::angleLimit,1,45},{"tlinear",&Params::linearLimit,1,45},{"ttau",&Params::motorTau,.01f,1},
    {"tpreview",&Params::previewThrust,1,60},{"tforce",&Params::forceSign,-1,1}
  };n=sizeof(list)/sizeof(list[0]);return list;
}
inline bool valid(const Params &p) {
  size_t n;const Key *k=keys(n);
  for(size_t i=0;i<n;i++){const float v=p.*(k[i].member);if(!booster::finite(v)||v<k[i].lo||v>k[i].hi)return false;}
  return (p.forceSign==1||p.forceSign==-1)&&p.maxThrust>p.minThrust
    &&p.angleLimit<=p.linearLimit&&p.previewThrust>=p.minThrust&&p.previewThrust<=p.maxThrust;
}
inline bool set(Params &p,const char *key,float value) {
  if(!key||!booster::finite(value))return false;
  size_t n;const Key *k=keys(n);
  for(size_t i=0;i<n;i++)if(!std::strcmp(key,k[i].name)){
    Params next=p;next.*(k[i].member)=value;if(!valid(next))return false;p=next;return true;
  }
  return false;
}
inline bool isKey(const char *key) {size_t n;const Key *k=keys(n);for(size_t i=0;i<n;i++)if(!std::strcmp(key,k[i].name))return true;return false;}
// Fixed-size calibration store; all edits go to staging, not the active model.
// 7 vane angles and 3 thrust levels, independently measured for 4 vanes.
struct Grid {
  float angles[7],thrust[3],forces[4][21];
  Grid(){reset();}
  void reset(){
    for(float &v:angles)v=NAN;for(float &v:thrust)v=NAN;
    for(auto &row:forces)for(float &v:row)v=NAN;
  }
  booster::Table table(int i)const{
    booster::Table t;t.angle_rad=angles;t.thrust_N=thrust;t.force_N=forces[i];t.angleCount=7;t.thrustCount=3;return t;
  }
  bool valid()const{for(int i=0;i<4;i++)if(!booster::validTable(table(i)))return false;return true;}
};
inline void demo(Grid &g) {
  const float angle[]={-15,-10,-5,0,5,10,15},t[]={8,14.2f,20.4f};
  const float f[]={-.40f,-.30f,-.16f,0,.16f,.30f,.40f,-.71f,-.53f,-.28f,0,.28f,.53f,.71f,-1.02f,-.76f,-.40f,0,.40f,.76f,1.02f};
  for(int i=0;i<7;i++)g.angles[i]=angle[i]*booster::kDegToRad;
  for(int i=0;i<3;i++)g.thrust[i]=t[i];
  for(int i=0;i<4;i++)for(int j=0;j<21;j++)g.forces[i][j]=f[j];
}
inline booster::Model model(const Params &p,Mode mode,const Grid &grid) {
  booster::Model m;m.method=mode==Lookup?booster::Method::Lookup:booster::Method::Physics;
  for(int i=0;i<4;i++){
    booster::Physics &a=m.physics[i];a.rho_kg_m3=p.rho;a.area_m2=p.area;a.liftSlope_per_rad=p.slope;a.eta=p.eta;
    a.referenceSpeed_m_s=p.vref;a.referenceThrust_N=p.tref;a.minThrust_N=p.minThrust;a.maxThrust_N=p.maxThrust;
    a.maxLinearAngle_rad=p.linearLimit*booster::kDegToRad;m.table[i]=grid.table(i);
  }return m;
}
inline float thrustTarget(uint16_t pulse,float tmax_kgf,float vfac,float exponent) {
  if(!booster::finite(tmax_kgf)||!booster::finite(vfac)||!booster::finite(exponent)||tmax_kgf<=0||vfac<=0||exponent<=0)return NAN;
  const float u=booster::clamp((float(pulse)-1000)/1000,0,1);
  return 9.80665f*tmax_kgf*vfac*std::pow(u,exponent);
}
inline float updateThrust(float current,float target,float dt,float tau) {
  if(!booster::finite(current)||!booster::finite(target)||!booster::finite(dt)||!booster::finite(tau)||current<0||target<0||dt<0||tau<=0)return NAN;
  return current+(target-current)*(1-std::exp(-dt/tau));
}
struct Result {
  bool valid=false,lowThrust=false;
  float mechanical_deg[4]={};
  booster::Output allocation;
};
inline Result compute(const Params &p,Mode mode,const Grid &grid,float ex_deg,float ey_deg,const float rate_dps[3],float thrust,float globalLimit) {
  Result r;
  if(!valid(p)||mode==Legacy||!rate_dps||!booster::finite(thrust)||thrust<0||!booster::finite(globalLimit)||globalLimit<=0)return r;
  if(!booster::finite(ex_deg)||!booster::finite(ey_deg))return r;
  for(int i=0;i<3;i++)if(!booster::finite(rate_dps[i]))return r;
  if(thrust<p.minThrust || (mode==Lookup && grid.valid() && thrust<grid.thrust[0])){
    r.valid=true;r.lowThrust=true;return r;
  }
  booster::Input in;in.errorX_rad=ex_deg*booster::kDegToRad;in.errorY_rad=ey_deg*booster::kDegToRad;
  in.rate_rad_s=booster::Vec3(rate_dps[0]*booster::kDegToRad,rate_dps[1]*booster::kDegToRad,rate_dps[2]*booster::kDegToRad);in.availableFanThrust_N=thrust;
  const float limit=std::fmin(p.angleLimit,globalLimit)*booster::kDegToRad;
  const float limits[]={limit,limit,limit,limit};
  r.allocation=booster::control(in,booster::Gains(p.kpx,p.kdx,p.kpy,p.kdy,p.kdz),booster::Geometry(p.L,p.radius),model(p,mode,grid),limits);
  if(!r.allocation.valid)return r;
  for(int i=0;i<4;i++)r.mechanical_deg[i]=p.forceSign*r.allocation.vane_rad[i]/booster::kDegToRad;
  r.valid=true;return r;
}
}
