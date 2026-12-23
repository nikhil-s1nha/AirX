# AirX stand-3.0 torque test package

Based on AirX commit `45832361b6a54f7b6f38895a05a715fa9403e8cc`. This package integrates the new math into the real firmware; it does not replace your hardware drivers or servo calibration.

## What to flash

- MKR: `mkr_stand_arduino/mkr_stand_arduino.ino` with its adjacent headers, board **Arduino MKRZERO**.
- XIAO C6: `xiao_bridge/xiao_bridge.ino`, board **XIAO_ESP32C6**, USB CDC enabled. C3 is also supported, as in the original repository.
- Prebuilt binaries and exact build results are in the release's `firmware/` and `BUILD_REPORT.md`.
- Do not use the MKR `with_bootloader` file to overwrite a bootloader. The normal application binary is the intended Arduino/bossac upload image.

The checked build with A1 interlock requires the switch to be seen OFF then ON. A separate **mkr-stand-no-switch** build omits only A1 for the constrained stand; watchdog, link timeout, voltage configuration and STOP remain. Select the variant matching the actual stand. The independent physical motor kill is still needed. Nothing here uploads automatically.

## Preserved hardware

ESC A5/TCC1; vanes TCC0 channels D4,D5,D2,D3. The user's latest VCAL replaces the upstream values: **V1→D3, V2→D4, V3→D2, V4→D5**. Neutral/+45/−45 pulses are V1 **1320/1800/900**, V2 **1409/1900/900**, V3 **1589/2069/1100**, V4 **1699/2200/1200** μs. UART is MKR D14 TX→XIAO D7 RX and MKR D13 RX←XIAO D6 TX, at 921600 baud. Existing BNO/LSM mount uses sensor ±y as the nose axis and `syaw=30°`.

The repository now describes direct drive. A screenshot alone was not sufficient to establish that earlier; the existing measured pulse calibration remains the actuator mapping. Do not substitute the illustrative linkage table from the previous simulator.

## First bench sequence

1. Flash both boards with the fan electrically disconnected. Power the servo rail and open the existing `EDF-STAND` Wi-Fi panel at `http://192.168.4.1`.
2. Find **Torque controller · physics / lookup**. Click **Read settings**. Keep conversion on **Physics**. The new controller is opt-in; legacy behavior remains available.
3. Keep the rig upright/still and press **Zero gyro (fan OFF)**. Wait for `TZERO` / "zeroed". This is a two-second, nonblocking bias estimate, not an orientation calibration.
4. Press **Preview corrections**. The new panel shows requested torques, forces and target vane angles; the real outputs remain neutral. Leaning +body-x must request negative x torque. Positive spin about body z must request negative z torque. Preview uses `tpreview` N, explicitly hypothetical at motor off.
5. Press **Stabilizer off**, then **Enable stand output**, still with the fan disconnected. With no airflow, live mode stays neutral below its minimum thrust. To inspect physical vane motion without airflow use the existing low-angle manual vane controls after switching the stabilizer off; verify logical V1..V4, neutrals and directions against the unchanged port map.
6. Verify STOP/Esc, A1 if fitted, and link-loss behavior with the motor disconnected. STOP now immediately neutralizes the vane controller as well as returning the ESC to 1000 μs; it does not wait for the normal vane slew.
7. Reconnect only for the restrained powered test. Use the original **ON**, three-second ESC arming wait, A1 if fitted, and a low **Hold** setting. New torque output is capped at **10°** by default (and by the existing `vlim`). Increase throttle in measured increments while watching the existing plots. Do not start with a sweep, bank test, or full throttle.
8. Stop to change gains or model parameters. **Apply values** waits for the MKR's acknowledgement for each setting. Export JSON to preserve them. They reset on reboot.

The physics coefficients and torque gains are starting estimates, not verified flight gains. No powered stand run was performed while creating this package. This is ready for the motor-disconnected/low-power bring-up sequence, not certified autonomous flight.

## New controller path

`body tilt/rates → torque PD (N·m) → four signed lateral forces (N) → physics/table inverse → mechanical vane degrees → existing calibrated vaneUs()/port map`.

The repo defines positive mechanical deflection as **negative tangential vehicle force**. The adapter therefore defaults to `tforce=-1`. Positive body-z spin produces positive mechanical vane commands, matching the repository's documented spin-check direction. Changing this sign is a physical force-direction correction, not a substitute for fixing the mount transform.

New z control is **rate damping only**, no angle target or integrator. It reduces spin but will generally leave a steady spin rate under constant motor reaction torque; it does not provide heading hold or perfect rejection of constant torque. The new controller ignores legacy `skp/skd/srkp` gains, thrust-point trims, and roll-angle bank targets. Existing A telemetry remains compatible; B telemetry carries SI torque/force values. `/plot` exposes `torque/*` curves, and the main CSV export includes them.

Thrust is **estimated**, not measured: the adapter uses the repo's existing `ztmax`, `ztgam`, voltage model, and commanded ESC pulse, with configurable first-order spool lag `ttau`. It does not use a guessed new 1.8 exponent. Verify those existing thrust-model settings against the stand before interpreting force predictions.

## Lookup option

Factory lookup data is synthetic and **preview-only**. Live lookup is refused until a complete grid has been uploaded and committed. No calibration provenance/metadata forms are required.

Paste JSON under **Measured force table**: one grid for all four vanes, or four grids with shared axes. Each grid has `angle_deg` (7 increasing knots including zero), `thrust_N` (3 increasing positive levels), and `force_N` (3×7 increasing signed forces, zero at neutral).

`angle_deg` is the **force-positive aerodynamic angle**, not necessarily the existing mechanical angle. With `tforce=-1`, negate mechanical vane angles when constructing the increasing-angle grid. Forces use positive tangential vehicle-force directions: V1 +y, V2 −x, V3 −y, V4 +x. Do not upload forces with the air-deflection sign instead.

An upload edits staging RAM. Only a complete, finite, monotonic pre-stall grid can replace the active grid. A failed/cancelled upload leaves the active table unchanged. Below the first calibrated thrust live lookup keeps vanes neutral; above the last calibrated thrust it aborts rather than extrapolating. Upload again after a reset.

## Commands

```
torque status
torque zero
torque physics             # select backend; always returns to preview
torque lookup
torque preview
torque live                # requires zeroed selected gyro and valid calibration
stab on
stab off
torque legacy
```

`cfg tkpx/tkdx/tkpy/tkdy/tkdz` are SI gains; `tlever/trad` are lever arms in m. `trho/tarea/tslope/teta/tvref/ttref` configure physics. `ttmin/ttmax/tlimit/tlinear/ttau/tpreview/tforce` configure its usable interval and adapter. `torque status` lists exact values as `TPAR key value×1e6`. The panel does the unit conversion.

Settings and backend changes require the motor and stabilizer stopped. The new live mode enforces a 1-second communication deadman even if legacy `cfg hb 0` is sent. IMU read failure, invalid force model, >50 ms control deadline, or excessive tilt aborts the motor run and neutralizes vanes. The XIAO now sends STOP on lost browser/TCP connection by default. Original manual fault switches still affect legacy behavior, not this new live deadman.

## Rebuild

Arduino CLI dependencies: `arduino:samd@1.8.14`, `esp32:esp32@3.3.13`, `SD@1.2.4`, `VL53L0X@1.3.1`. Add Espressif's official board index when installing its core. Then:

```
python3 tools/sync_firmware.py --check
python3 tools/build_release.py --target all
```

`platformio.ini` was empty upstream; it now contains explicit MKR profiles. Arduino CLI is the tested release build path. Main.cpp/.ino and common headers are mirrored by `tools/sync_firmware.py`; do not edit only one copy.
