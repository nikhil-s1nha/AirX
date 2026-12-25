# AirX commissioning report

Run 2026-12-24 17:37, rig: spring, Hold 7.25, 8, 9 %, lean 8 deg, gyro filter 20 Hz, 0 spin-ups.

## Gates

- **PASS** link to the stand: state OFF
- **PASS** IMU stable for 10 s
- **FAIL** run completed: # ERR gyro zero: keep rig still, fan OFF  (hands off the stand, fan off, no vibration; wait for the ESC start-up beeps to finish: they shake the motor)

## Gains to use

- `cfg sglpf 20`

To make them the firmware defaults: `python3 tools/apply_gains.py <this folder>/gains.json`, then rebuild and flash.

## NOT checked by this run (each one can stop a flight)

- Thrust-to-weight: the vehicle's mass and its thrust on your 6S pack at full throttle.
- Yaw / roll damping (`tkdz`): never excited.
- Failsafe: today a lost link stops the motor, which in flight means falling. Decide the behaviour first.
- Radio range: the ground station is Wi-Fi; check it outdoors with the motor off.
- Altitude sensing outdoors: the VL53L0X time-of-flight sensors fail in sunlight.
- Low-voltage cutoff: the firmware has the limit but no command to set it.
- Steady offsets: with no integral, a center-of-mass or thrust-line offset leaves a constant tilt.
- Free-flight dynamics: run this again with `--rig free` and then on a tether.
