# AirX commissioning report

Run 2026-12-24 14:17, rig: spring, Hold 7.25 %, lean 8 deg, gyro filter 20 Hz, 2 spin-ups.

## Gates

- **PASS** link to the stand: state OFF
- **PASS** IMU stable for 10 s
- **PASS** gyro zero
- **PASS** pack sensor calibrated: meter 25.27 V, stand 25.14 V (gain 1.012), 4.19 V/cell
- **SKIPPED** thrust model checked: thrust is unmeasured; the controller's torque scale is unverified
- **FAIL** run completed: link to the MKR lost (write failed: [Errno 6] Device not configured). CUT MOTOR POWER BY HAND.

## Gains to use

- `cfg sglpf 20`

To make them the firmware defaults: `python3 tools/apply_gains.py <this folder>/gains.json`, then rebuild and flash.

## Notes

- The pack settings reset at reboot: send `cfg vsense 1` and `cfg gain 1.012` after every boot, or bake them in. The firmware has no command to set a low-voltage cutoff yet.

## NOT checked by this run (each one can stop a flight)

- Thrust-to-weight: the vehicle's mass and its thrust on your 6S pack at full throttle.
- Yaw / roll damping (`tkdz`): never excited.
- Failsafe: today a lost link stops the motor, which in flight means falling. Decide the behaviour first.
- Radio range: the ground station is Wi-Fi; check it outdoors with the motor off.
- Altitude sensing outdoors: the VL53L0X time-of-flight sensors fail in sunlight.
- Low-voltage cutoff: the firmware has the limit but no command to set it.
- Steady offsets: with no integral, a center-of-mass or thrust-line offset leaves a constant tilt.
- Free-flight dynamics: run this again with `--rig free` and then on a tether.
