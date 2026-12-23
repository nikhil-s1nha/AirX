# Booster controller and tuning interface

Open **tuner.html** in a current desktop browser. It is a self-contained offline page: no server, account, network access, hardware connection, or metadata entry is needed. On iPad, transfer the file and use a browser/app that executes local HTML; Files/Quick Look may show a noninteractive preview.

## What is complete

- Portable C++11 attitude PD controller: correcting torque about body x/y, rate damping only about body z.
- Symmetric four-vane force mixer, with proportional joint saturation.
- Two selectable force-to-angle methods: small-angle physics and nonlinear measured-grid interpolation/inversion.
- Independent per-vane angle-to-servo-pulse linkage calibration. Both increasing and decreasing pulse directions are supported.
- Offline tuning interface: sliders/numeric inputs, model selection, animation, time scrubber, plots, custom tables/linkages, JSON import/export, C++ configuration export, and run CSV export.
- Exploratory six-DOF simulator: quaternion orientation; three-axis rigid-body dynamics with gyroscopic coupling; translation and gravity; body-frame forces applied at vane force locations; CG offsets; servo lag/rate/refresh; fan lag; simple aerodynamic drag; approximate deflection-dependent axial loss; attitude delay/noise and rate filtering. Includes a simulated height PD loop using perfect height/velocity.

## What is not established

This is a complete implementation of the stated simplified controller/model, **not a complete validated model of the actual booster**. The physical coefficients, roll inertia, centers of pressure, exact linkage curves, thrust estimate, and actuator timing need verification. The default lookup is synthetic. No extra provenance fields are required to run it, but removing fields does not turn estimates into measurements.

No MKR/XIAO drivers or pin mappings have been replaced. Repository integration remains pending the existing firmware. The simulator's height loop is not implemented as a hardware height estimator. There is no horizontal position-hold controller, tower guidance, arm/contact dynamics, flexible-body model, detailed EDF wake, rotor/motor reaction model, or power-electronics model. A stable upright vehicle can still drift horizontally; the interface plots that drift explicitly.

## Using the tuner

1. Start with the default small tilt and compare **Physics model** versus **Lookup table**.
2. Change x/y proportional and damping gains, and z spin damping. Changes rerun the simulation. The **Calculate x/y gains** button provides initial values from inertia, natural frequency, and damping ratio.
3. Add servo delay, limited vane travel, sensor delay, CG offset, wind, and force-model mismatch to see where ideal tuning stops working.
4. Paste real force grids under **Lookup grids** and real angle/pulse calibrations under **Per-vane linkages**. Press Apply; edits are not silently applied while text is incomplete.
5. Export settings JSON to preserve **all** simulator settings, tables, and linkages. Export C++ settings to generate `TunedBooster.h` for the controller library. The C++ export contains controller/model/linkage configuration, not a replacement sensor/ESC driver or every simulator-only parameter.
6. Playback and scrubbing show simulated actual vane angles/pulses after actuator lag. The force/angle mapping is not exact when the actual plant differs from the controller model.

No live gain tuning or automatic firmware upload is included. Once the repository is supplied, these same parameters can be connected to its existing commands and telemetry rather than inventing a second communication protocol.

## Mixer conventions

Body z points to the nose. Nose view: V1 is on +x, V2 +y, V3 -x, V4 -y. Positive lateral force is tangential: V1 +y, V2 -x, V3 -y, V4 +x. Servo mounting directions are handled by the separate linkage calibration, not by changing these equations.

`L` is vertical CG-to-force distance; `a` is radial force-center distance. An outside servo location is not the aerodynamic force center.

```
tauX = -kpX*errorX - kdX*rateX
tauY = -kpY*errorY - kdY*rateY
tauZ = -kdZ*rateZ

F1 =  tauX/(2L) + tauZ/(4a)
F2 =  tauY/(2L) + tauZ/(4a)
F3 = -tauX/(2L) + tauZ/(4a)
F4 = -tauY/(2L) + tauZ/(4a)
```

The firmware mixer assumes centered CG and identical force lever arms. The simulated plant can have radial CG offset; that deliberately exposes the mismatch. All four force requests are scaled together if any vane runs out of authority. This preserves torque ratios but does not give tipping priority over spin; priority allocation is a future option.

## Physics method

```
F = k(T)*delta
k(T) = .5*rho*Vref^2*(T/Tref)*S*liftSlope*eta
delta = F/k(T)
```

Units: N, m, kg, s, radians. `k` has units N/rad. `T` must represent the current measured/estimated fan thrust under the calibration convention, not raw throttle or an instantaneous target. The `V^2 proportional to T` relation is an approximation; the real jet is nonuniform. The example uses a 35×30 mm vane, density 1.225 kg/m³, reference speed 47.5 m/s at 14.2 N, slope 2.46/rad and eta 0.9. These are modeling assumptions, not newly measured values. Define a validated linear-angle interval and thrust interval.

The simulated plant uses this physics model with optional independent effectiveness/curvature perturbations. Selecting a lookup controller does not make the plant a second verified representation of the real vehicle.

## Lookup method

Provide one grid per vane, or one grid shared by all four in the tuner:

```
{
  "angle_deg": [-10, 0, 10],
  "thrust_N": [8, 14],
  "force_N": [
    [-0.30, 0, 0.30],
    [-0.52, 0, 0.52]
  ]
}
```

The values above are **format examples only**. Forces are thrust-major. At a requested thrust, first interpolate the force curves between thrust levels, then invert the resulting monotonic angle/force curve. No extrapolation outside thrust coverage is allowed. Crop out the stall/post-stall branch, establish aerodynamic neutral, and provide increasing signed forces. If nonzero neutral force is real, incorporate it as a measured trim/disturbance in the model rather than quietly deleting it; this version assumes a zero-force neutral.

`vane_curves.json` from the original handoff is not imported automatically: the README explicitly says its units and operating conditions were not recorded, and its full angle range includes post-stall behavior. The project needs to confirm those values before treating them as calibration.

For CSV calibration, fill `measured_forces_template.csv` with columns `vane,thrust_N,angle_deg,force_N`. Include vanes 1..4, at least two thrust levels and three angles including zero. Each vane needs a complete rectangular grid. Convert to a C++ header:

```
python3 tools/csv_to_header.py measurements.csv MeasuredVanes.h
```

## Integrating with the existing firmware

Copy this directory into the Arduino sketchbook's libraries directory, or pass it as an explicit Arduino library. After exporting C++ settings from the tuner:

```cpp
#include <BoosterControl.h>
#include "TunedBooster.h"

// Initialize once, not every control tick.
booster::Model model = tuned_booster::makeModel();
booster::Linkage linkage[4];
// Call once in setup(): tuned_booster::configureLinkages(linkage);

void updateControl(float tiltX_rad, float tiltY_rad,
                   booster::Vec3 gyroBody_rad_s, float estimatedThrust_N) {
  booster::Input input;
  input.errorX_rad = tiltX_rad;
  input.errorY_rad = tiltY_rad;
  input.rate_rad_s = gyroBody_rad_s;
  input.availableFanThrust_N = estimatedThrust_N;
  const booster::Output output = booster::control(
      input, tuned_booster::gains, tuned_booster::geometry,
      model, tuned_booster::maxAngle_rad);
  float pulse_us[4];
  if (!booster::pulsesForOutput(output, linkage, pulse_us)) {
    // Invoke the existing rig's fault/disarm handling. Do not reuse stale commands.
    return;
  }
  // Only inside the existing armed, sensor-healthy control path:
  // write pulse_us[0..3] using the repository's actual actuator functions.
}
```

The adapter must supply aligned body-frame data, calibrated gyro bias, finite/stale-data checks, near-upright operating limits, arming/kill behavior, thrust estimation, and the existing timing/servo refresh logic. The function does not implement those hardware responsibilities. PD uses measured gyro rates directly; do not numerically differentiate noisy angle readings for the damping term.

If `output.valid` is false, do not consume its arrays. If `output.limited` is true, `allocatedTorque` is below the requested torque. If adding servo slew limits later, the instantaneous actual torque will differ further; log/observe it rather than treating the allocation result as a measured torque.

## Validation

From this directory:

```
clang++ -std=c++11 -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined -I src tests/test_control.cpp -o /tmp/test_booster_control
/tmp/test_booster_control
node tests/test_simulator.js
node tests/test_interface.js
python3 tests/test_table_import.py
```

The C++ tests verify mixer signs using independent 3-D cross products, both force inverses, saturation, invalid inputs, and reversed linkage interpolation. Simulator tests check default behavior, lookup operation, timestep convergence, damping response, drift, and validation. Interface tests execute initialization, controls, invalid-table handling, import/export, and scrubbing against an in-memory DOM adapter. Both exported C++ model selections were compiled and run. A live browser visual check was unavailable because local-file preview was blocked; the interface has not been visually inspected in a browser. Passing numerical tests does not validate the aerodynamic assumptions or hardware behavior.

To modify/rebuild the standalone tuner: edit `tools/tuner_engine.js`, `tools/tuner_ui.js`, or `tools/tuner_shell.html`, then run `python3 tools/build_tuner.py`.
