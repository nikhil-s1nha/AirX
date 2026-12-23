// Dry-run example: prints results; NEVER attaches servos or drives an ESC.
#include <BoosterControl.h>
using namespace booster;

// Entire lookup table below is SYNTHETIC DEMONSTRATION DATA, not measurements.
const float ANGLES[]={-15*kDegToRad,-10*kDegToRad,-5*kDegToRad,0,5*kDegToRad,10*kDegToRad,15*kDegToRad};
const float THRUST[]={8,14.2f,20.4f};
const float FORCES[]={
 -.40f,-.30f,-.16f,0,.16f,.30f,.40f,
 -.71f,-.53f,-.28f,0,.28f,.53f,.71f,
 -1.02f,-.76f,-.40f,0,.40f,.76f,1.02f
};
Model physicsModel,lookupModel;
const Gains gains(.2223f,.1482f,.2223f,.1482f,.005f); // illustrative, INCLUDING kdZ
const Geometry geometry(.170f,.0215f); // radial force CP is assumed midpoint
const float limits[]={15*kDegToRad,15*kDegToRad,15*kDegToRad,15*kDegToRad};

void report(const char *name,const Output &o) {
  Serial.print(name);Serial.print(" valid=");Serial.print(o.valid);
  Serial.print(" allocation_scale=");Serial.println(o.allocationScale,4);
  if(!o.valid) {Serial.print("error=");Serial.println(int(o.error));return;}
  for(int i=0;i<4;i++) {
    Serial.print("V");Serial.print(i+1);Serial.print(" force_N=");
    Serial.print(o.allocatedForce_N[i],5);Serial.print(" vane_deg=");
    Serial.println(o.vane_rad[i]/kDegToRad,3);
  }
}
void setup() {
  Serial.begin(115200);
  const unsigned long begin=millis();
  while(!Serial&&millis()-begin<2000) {}
  lookupModel.method=Method::Lookup;
  for(int i=0;i<4;i++) {
    Physics &p=physicsModel.physics[i];
    p.rho_kg_m3=1.225f;p.area_m2=.035f*.030f;p.liftSlope_per_rad=2.46f;p.eta=.9f;
    p.referenceSpeed_m_s=47.5f;p.referenceThrust_N=14.2f;
    p.minThrust_N=8;p.maxThrust_N=20.4f;p.maxLinearAngle_rad=15*kDegToRad;
    lookupModel.table[i].angle_rad=ANGLES;lookupModel.table[i].thrust_N=THRUST;
    lookupModel.table[i].force_N=FORCES;lookupModel.table[i].angleCount=7;lookupModel.table[i].thrustCount=3;
  }
  Input in;
  in.errorX_rad=5*kDegToRad;in.errorY_rad=-3*kDegToRad;
  in.rate_rad_s=Vec3(.1f,-.05f,.4f);in.availableFanThrust_N=14.2f;
  Serial.println("DEMONSTRATION ONLY: estimated physics and synthetic table.");
  report("Physics",control(in,gains,geometry,physicsModel,limits));
  report("Lookup",control(in,gains,geometry,lookupModel,limits));
}
void loop() {}
