#include "BoosterControl.h"
#include TUNED_HEADER
#include <cassert>
int main() {
  const booster::Model model=tuned_booster::makeModel();
  booster::Linkage link[4];tuned_booster::configureLinkages(link);
  booster::Input input;input.errorX_rad=5*booster::kDegToRad;
  input.errorY_rad=-3*booster::kDegToRad;input.rate_rad_s=booster::Vec3(.1f,-.05f,.4f);
  input.availableFanThrust_N=14.2f;
  const booster::Output result=booster::control(input,tuned_booster::gains,tuned_booster::geometry,model,tuned_booster::maxAngle_rad);
  assert(result.valid);float pulses[4];assert(booster::pulsesForOutput(result,link,pulses));
  assert(pulses[0]<1500&&pulses[1]>1500&&pulses[2]>1500&&pulses[3]<1500);
}
