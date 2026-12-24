# AirX commissioning report

Run 2026-12-24 12:57, rig: spring, Hold 7.25, 8, 9 %, lean 8 deg, gyro filter 20 Hz, 20 spin-ups.

## Gates

- **PASS** IMU stable for 10 s
- **PASS** gyro zero
- **SKIPPED** pack sensor calibrated: no divider yet: nothing watches the battery
- **SKIPPED** thrust model checked: thrust is unmeasured; the controller's torque scale is unverified
- **PASS** X axis has a calm gain: edge: calm P 4.5, fails 6.75; chosen P 4.39, D 0.373
- **PASS** X verified at every thrust: lowest held/target 0.56
- **PASS** Y axis has a calm gain: edge: calm P 4.5, fails 6.75; chosen P 4.39, D 0.373
- **PASS** Y verified at every thrust: lowest held/target 0.57

## Gains to use

- X axis: `cfg tkpx 4.39`, `cfg tkdx 0.373`
- Y axis: `cfg tkpy 4.39`, `cfg tkdy 0.373`
- `cfg sglpf 20`

To make them the firmware defaults: `python3 tools/apply_gains.py <this folder>/gains.json`, then rebuild and flash.

## Notes

- X held/target 0.56 on the sprung stand: expected to be below 1 (the spring); rerun with --rig free to check the real tracking
- Y held/target 0.57 on the sprung stand: expected to be below 1 (the spring); rerun with --rig free to check the real tracking

## NOT checked by this run (each one can stop a flight)

- Thrust-to-weight: the vehicle's mass and its thrust on your 6S pack at full throttle.
- Yaw / roll damping (`tkdz`): never excited.
- Failsafe: today a lost link stops the motor, which in flight means falling. Decide the behaviour first.
- Radio range: the ground station is Wi-Fi; check it outdoors with the motor off.
- Altitude sensing outdoors: the VL53L0X time-of-flight sensors fail in sunlight.
- Low-voltage cutoff: the firmware has the limit but no command to set it.
- Steady offsets: with no integral, a center-of-mass or thrust-line offset leaves a constant tilt.
- Free-flight dynamics: run this again with `--rig free` and then on a tether.
