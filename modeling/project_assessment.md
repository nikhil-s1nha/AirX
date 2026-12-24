# EDF tower-catch project assessment

## Project context

This is an electrically powered model booster intended to stabilize, descend, and be caught by a tower. EDF means **electric ducted fan**: a motor-driven rotor inside a duct. Exhaust vanes redirect its airflow for attitude control. It is an electric aircraft propulsion system, with no combustion engine.

The design evolved considerably. Early 160 mm/three-fan simulations are not the latest configuration. Later work centers on a single nominal 90 mm, 6S EDF, four exhaust vanes, an approximately 109 mm body, 500 mm structural rods, and a nose tip around 578 mm. A Dec 17 CAD estimate gives 1.518 kg and CG z≈205 mm from the tail; subsequent nose and battery changes mean this is only a baseline. The latest discussion mentions a 1600 mAh pack, rather than the earlier 1300 mAh pack. The exact installed mass, thrust, inertia, and pack remain unverified here.

The latest handoff lists Arduino MKR Zero, BNO055 attitude fusion, LSM6DSOX raw inertial sensing, LIS3MDL magnetometer (not used in flight near power wiring), voltage sensing, two VL53L0X range sensors planned, ELRS kill, and XIAO ESP32C6 communications. GPS is coarse only; there is no current sensor or ESC telemetry. Some earlier CAD accommodates four range sensors, which conflicts with the final two-sensor handoff. Tower planning eventually converged on two cameras and a PC feeding position fixes over ESP-NOW.

The project has reached hardware/rig stabilization discussions. Oscillation diagnosis remains unresolved. A rig permitting vertical translation, pitch, and yaw still constrains horizontal translation and roll; it is not a free-flight plant. Its pivot and bearing behavior must be represented when tuning from rig data.

## Thrust simulation actually run

Reproducible standard-library script: `edf_envelope.py`. Results: `braking_thresholds.csv` (24 scenarios) and `thrust_sweep.csv`. This is a vertical stopping-envelope simulation, not a 6-DOF catch simulation, CFD, or measured success probability.

Definitions:

- Reference T/W R = selected reference maximum thrust / vehicle weight.
- In this hypothetical envelope, available installed thrust is 0.80 times reference thrust. This is a sensitivity assumption, not a measured EDF derating.
- Maximum vertical thrust is further multiplied by cos(10°), representing an assumed net thrust tilt. Vane losses are included only in the aggregate 0.80 factor.
- Fan response is first order with time constants 80, 150, and 300 ms; full-thrust command begins after 35 ms.
- Initial thrust is either weight-equivalent or zero. The thrust target then steps to maximum; this computes stopping capability, not a tracking controller.
- Gravity is 9.80665 m/s². No aerodynamic drag, flip, lateral motion, actuator allocation, wind, battery dynamics, or catch mechanics. Braking distance is measured from command initiation to zero downward speed; no subsequent settling allowance.

Nominal results: initially weight-equivalent thrust, 150 ms fan time constant.

| Downward speed | Available braking distance | Minimum reference T/W | Available installed T/W before tilt |
|---|---|---|---|
| 3 m/s | 2 m | 1.67 | 1.34 |
| 5 m/s | 2 m | 2.64 | 2.12 |
| 5 m/s | 1 m | 5.93 | 4.74 |
| 8 m/s | 3 m | 3.69 | 2.95 |

The no-lag check is R ≥ [1+v²/(2gh)]/[0.80 cos(10°)]. Numerical stopping distance was checked at 1 ms versus 0.5 ms timesteps, agreeing within 5 mm for the check case; stopping distance decreases monotonically across the thrust sweep. These check numerical behavior, not real-world model fidelity.

**Provisional sizing decision:** for an already-upright, running-fan approach at up to 5 m/s with at least 2 m braking distance, a reference T/W around 2.7–3.0 is a reasonable starting trade-study range under these assumptions. It is not a proven optimum. At the baseline 1.518 kg, this corresponds to 40.2–44.7 N reference thrust (about 4.10–4.55 kgf). At 3 m/s, substantially less thrust can brake within 2 m. Start braking earlier rather than sizing around a last-metre stop.

Hover alone requires available vertical T/W ≥1, or reference R≥1.27 under this assumed derating and tilt. That is a theoretical boundary, not a useful catch margin. There is no universal EDF T/W maximum: minimum controllable thrust, resolution, actuator lag, power, heat, and added system mass set practical limits. Command percentage is not thrust percentage.

An optimum requires an objective: minimum mass/cost/energy subject to a defined capture envelope and reliability target. Measure all-up mass, installed thrust vs command and loaded voltage, fan step response, vane side force and axial loss, servo response, and usable pack discharge. Then rerun with a coupled attitude/translation model and actual catch geometry. The shared chat's numerical catch percentages are not independently verified by this assessment.

## CG tolerance

Use z=205 mm and vane hinge z=34 mm only as a baseline, giving a 171 mm lever arm L. Radial CG offset means distance from the effective neutral thrust line, not just the cosmetic shell axis. Thrust misalignment or asymmetric inlet flow also creates trim demand.

For small steady moments, a useful geometric estimate is tan(delta)≈e/L, where e is radial offset and delta is effective thrust turn. If vane effectiveness k=0.5 (jet turn / vane angle, an unmeasured project assumption), vane travel≈delta/k. A free vehicle will also need body tilt so the resultant force can be vertical; a vertical-only attitude requirement changes the equilibrium.

| Radial CG offset | Effective thrust trim | Approximate vane trim, k=0.5 |
|---|---|---|
| 2 mm | 0.67° | 1.34° |
| 5 mm | 1.67° | 3.35° |
| 10 mm | 3.35° | 6.69° |
| 25.4 mm | 8.45° | 16.90° |

Against the earlier ±18° software vane limit, an inch radial offset consumes nearly all the travel in an unfavorable direction. Actual allocation among four vanes, roll control, nonlinear effectiveness, and trim losses may make it worse.

**Radial:** target ≤2–3 mm; use ≤5 mm as a provisional prototype limit pending measured trim and disturbance margin. Do not approve an inch radial offset from the current information. These are proposed engineering targets, not certified limits.

**Axial:** ±5 mm changes L by ±2.9%; ±25.4 mm changes it by ±14.9%. At fixed inertia this changes torque gain correspondingly. In reality moving a battery changes inertia too, so update both. A known axial CG a few centimetres from nominal can be manageable for powered upright control with retuning, but an unmeasured ±25 mm uncertainty should not be accepted. It may also materially change unpowered aerodynamic trim, flip dynamics, rig behavior, and catch loads. Measure axial CG to approximately ±2–5 mm, update the model, then validate the allowable placement range. The final axial tolerance remains unresolved until those checks.

Measure the fully wired vehicle with the actual flight pack. Balance in two orientations to determine lateral CG, and measure axial CG with supports/scales or suspension. Update the tag-to-body and body-to-catch-hardpoint transforms as well. Catch guidance should target the hardpoints, not assume the CG is the capture point.

## Tower sensor and compute stack

Recommended starting architecture for a small indoor capture volume:

| Component | Proposed role and acceptance target |
|---|---|
| Two synchronized global-shutter cameras | Primary position/pose observations; roughly orthogonal views with common coverage of the approach and catch. Aim for 60–120 frames/s; choose resolution/lenses from required tag pixel size at maximum range. A third view improves occlusion tolerance. |
| Rigid multi-face AprilTag bundle on vehicle | Known-size, flat facets with a measured body transform. Multiple faces must remain observable through expected rotation. Active optical markers/motion capture are an alternative if tags fail dynamic visibility tests. |
| Calibration target and rigid camera mounts | Intrinsic/distortion calibration; camera extrinsics measured in the catch frame. Put references on the actual catch structure and account for tower flex. |
| PC or suitable small computer | Timestamp acquisition, detect tags, fuse camera observations, reject outliers, estimate pose/velocity and covariance, and log raw observations. Benchmark full pipeline latency with the actual cameras. |
| Tower XIAO ESP32C6 | USB/serial bridge to existing ESP-NOW vehicle link. Include capture time, sequence number, frame ID, quality/covariance, and explicit data age. Keep only the newest useful measurement. |
| Catch contact/load sensing | Independent confirmation that the vehicle is supported. Add arm encoders and end switches if arms move. These are catch-state sensors, not airborne localization. |

Keep fast attitude/rate stabilization onboard using the raw gyro; tower observations correct position and heading drift. Send measurements with uncertainty and timestamps rather than making the inner stabilization loop depend on radio latency. Use delayed-measurement fusion and propagate the state to the present. Assess whether the MKR Zero has sufficient timing and memory headroom from actual profiling.

For a hypothetical ±20 mm usable capture half-width, begin with an end-to-end error budget: approximately ≤5 mm one-axis RMS dynamic position error at the catch hardpoint, plus ≤5 mm combined systematic bias, leaving roughly 15 mm for 3σ random error. This is only a starting budget, not a guarantee in three dimensions; remaining control error, arm motion, attitude, and pin geometry may require a tighter target. Measure hardpoint tracking errors against independent ground truth. Camera measurement accuracy alone does not prove capture accuracy.

At 3 m/s, 35 ms of uncompensated delay means 105 mm of stale-position error. A 2 ms timing error alone means 6 mm. Exposure timestamps, synchronization, prediction, and latency-tail measurements therefore matter more than a nominal 100 Hz label. Aim for ≤1 ms timing uncertainty and bounded latency, then verify prediction residuals under acceleration. Do not inherit the earlier 100 µs synchronization claim without measurement.

Select optics so tags have comfortably detectable pixel footprints throughout the intended capture region; initially target roughly 50–100 pixels across a tag, then validate detector performance. Wide coverage of a tall approach may require separate approach and terminal views. Ordinary USB webcams are not automatically suitable: synchronization, rolling shutter, exposure blur, and USB buffering all need checks.

Use onboard VL53L0X sensors for near-floor height/rig hover when their field of view is clear, not tower-relative 3D guidance. ST specifies up to 2 m under supported conditions. Catch arms may intercept their beams. Two parallel downward range sensors do not fully determine attitude; rely on the IMU and calibrated geometry.

UWB and RTK are optional approach aids, not necessary purchases for the first small indoor camera-based experiment. Their suitability depends on the measured environment and required capture width. Plain GPS and inertial dead reckoning alone cannot provide a centimetre catch reference.

On tracking loss, use a tested abort state based on vehicle position, velocity, uncertainty, and available space. A universal 0.3 s timeout followed by vertical descent is not justified: 3 m/s travels 0.9 m in 0.3 s. Keep independent operator kill. Validate the pipeline with a hand-moved vehicle first, then with the EDF running to expose vibration, interference, and occlusion effects.

References supporting component choices: [global vs rolling shutter](https://www.baslerweb.com/en/learning/cmos-rolling-shutter-cameras/), [VL53L0X specifications](https://www.st.com/en/imaging-and-photonics-solutions/time-of-flight-sensors/vl53l0x.html), [ESP-NOW delivery behavior and sequencing](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/network/esp_now.html). Numerical design targets above are this assessment's proposals, not vendor guarantees.
