#include "TorqueStand.h"
#include <cassert>
#include <cstdio>
#include <limits>
#include <initializer_list>

int main() {
  airx::Params p;airx::Grid grid;assert(airx::valid(p));assert(!grid.valid());airx::demo(grid);assert(grid.valid());
  const float zero[]={0,0,0};
  auto r=airx::compute(p,airx::Physics,grid,5,0,zero,14.2f,22);
  assert(r.valid && r.mechanical_deg[0]>0 && r.mechanical_deg[2]<0);
  assert(r.allocation.requestedTorque.x<0);
  const float spinning[]={0,0,20};r=airx::compute(p,airx::Physics,grid,0,0,spinning,14.2f,22);
  assert(r.valid);for(float d:r.mechanical_deg)assert(d>0); // matches repo: positive vane opposes positive spin
  p.angleLimit=10;p.linearLimit=15; // exercise the limiter at a small cap; the shipped default is now 20/22
  for(airx::Mode mode:{airx::Physics,airx::Lookup}) {
    r=airx::compute(p,mode,grid,5,-3,spinning,14.2f,22);assert(r.valid);
    for(float d:r.mechanical_deg)assert(std::fabs(d)<=p.angleLimit+.0001f);
    r=airx::compute(p,mode,grid,80,-80,spinning,14.2f,22);assert(r.valid&&r.allocation.limited);
    const auto &o=r.allocation;const float s=o.allocationScale;
    assert(std::fabs(o.allocatedTorque.x-s*o.requestedTorque.x)<1e-5f);
  }
  r=airx::compute(p,airx::Lookup,grid,5,0,zero,2,22);assert(r.valid&&r.lowThrust); // spool-up below table domain is neutral
  r=airx::compute(p,airx::Lookup,grid,5,0,zero,30,22);assert(!r.valid); // no high-thrust extrapolation
  r=airx::compute(p,airx::Physics,grid,5,0,zero,0,22);assert(r.valid&&r.lowThrust);
  assert(!airx::set(p,"tforce",0));assert(!airx::set(p,"tkpx",NAN));assert(!airx::set(p,"tlimit",46));
  assert(airx::set(p,"tlimit",5));assert(airx::set(p,"tforce",1));assert(p.angleLimit==5&&p.forceSign==1);
  assert(!airx::set(p,"unknown",1));
  const float T=airx::thrustTarget(1500,2.9f,1,1);assert(std::fabs(T-14.2196425f)<1e-4f);
  assert(airx::thrustTarget(1000,2.9f,1,1)==0);
  assert(!std::isfinite(airx::thrustTarget(1500,2.9f,1,NAN)));
  const float updated=airx::updateThrust(0,10,.12f,.12f);assert(std::fabs(updated-6.3212056f)<1e-5f);
  airx::Grid staging;assert(!staging.valid()); // partial uploads cannot be committed
  staging=grid;staging.forces[0][6]=staging.forces[0][5];assert(!staging.valid());assert(grid.valid());
  std::puts("PASS: torque signs match AirX, both force inverses, allocation limits, spool/domain handling, finite config, thrust lag, staging validation.");
}
