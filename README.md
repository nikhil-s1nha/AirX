# AirX stand-3.0 torque-control release

**Start with [TEST_STAND.md](TEST_STAND.md).** This release adds selectable SI torque control, physics/lookup force inversion, acknowledged tuning controls, gyro zeroing and complete-table staging. Your servo calibration and port map are preserved. **Read [What is actually on the stand](#what-is-actually-on-the-stand) before flashing:** it lists what is missing from the rig and what that means.

The [radio flasher for macOS](downloads/AirX-radio-mac.zip), [firmware binaries](firmware/), [build report](BUILD_REPORT.md), [offline tuning interface](tools/torque_control/) and [simulation results](modeling/) are included.

## What is actually on the stand

As of 23 December 2026. Where another section or file disagrees with this table, this table is right.

| Item | On the rig | What the code does | What that means |
|---|---|---|---|
| Arming switch (A1) | **Not fitted** | Not required by default since stand-3.7.3 (`REQUIRE_ARM_SWITCH 0`) | Nothing physical has to be switched on before a run. Older source and the `mkr-arm` build refuse every run with "arm switch is OFF" |
| Pack voltage divider (A3) | **Not wired** | Ignored by default since stand-3.7.1 | **Nothing watches the battery.** The thrust model assumes 22.4 V. Use a LiPo alarm on every powered run |
| 5 V divider, MKR (A2) | **Not wired** | `5V DIP MKR` messages off by default since stand-3.7.1 | Brown-outs aren't measured. The number in `status` and the logs is meaningless |
| 5 V divider, XIAO (D1) | **Not wired** | `5V DIP XIAO` messages off by default | Same |
| Radio | XIAO **ESP32-C3** | C3 and C6 both supported | Build for `XIAO_ESP32C3`; C6 images won't run on it |
| BNO055 and LSM6DSOX | Fitted, sensor +y toward the nose | Deck angle `syaw` = **-30°** | IMU +x sits 30° from V1 toward V2, seen from above. Measured by hand, so it could be several degrees off |
| LIS3MDL magnetometer | **Not detected** | Optional | No magnetometer data. The stabilizer doesn't use it |
| 2 x VL53L0X (ToF) | Fitted, both working | Supported | Zero them after each restart |
| Load cell (HX711) | Not in use | `USE_HX711 0` | No thrust measurement: thrust figures are modeled |
| Vane servos | V1 D3, V2 D4, V3 D2, V4 D5 | Same, with the calibrated pulses built in | From above, V1 (+x), V2 (+y), V3 (-x), V4 (-y) run counterclockwise |

### Building for this stand

Since stand-3.7.3 a default build is right for this stand (no arming switch):

- **Arduino CLI:** `python3 tools/build_release.py --target mkr-stand`, which writes to `build/mkr-stand/`. For the radio, use `--target xiao-c3`.
- **PlatformIO:** `pio run -t upload` in `mkr_stand/`, which now picks `mkrzero_stand_no_switch`.
- **Arduino IDE:** open `mkr_stand_arduino/mkr_stand_arduino.ino` and upload it as is.

**If you fit an arming switch on A1**, build with `REQUIRE_ARM_SWITCH 1`: `--target mkr-arm` in the build script, `-e mkrzero` in PlatformIO,
or change the `#define` in the sketch for the IDE. The switch must then be seen OFF and then ON before a run.

**Don't flash the prebuilt images in `firmware/`.** They are stand-3.0. They predate the BNO055 startup fix, the false link-timeout fix,
the -30° deck angle and the voltage defaults, so on this rig they give a wrong tilt direction and refuse runs on a floating A3 reading.

### What can stop the fan

There is no arming switch and no low-battery stop. What's left:

- **STOP** in the panel (or Space / Esc), `stop`, or `off`.
- **Closing or reloading the panel tab:** the page sends STOP. **Switching to another tab or window does not stop it** (since stand-3.8.0).
- **Losing the panel** (Wi-Fi drop, laptop asleep): the XIAO sends STOP after 0.8 s without hearing from the page. `override` can't change this.
  Phones suspend a browser you switch away from, so there it stops too.
- **Losing the link:** the MKR stops the motor after 1 s without a line (`fault off link` turns this off). Torque live mode has its own 1 s limit that can't be turned off.

### USB ground station (second XIAO ESP32C3)

```
stand (MKR + XIAO)  ~~ Wi-Fi ~~  ground XIAO  -- USB --  laptop (its own Wi-Fi stays on the internet)
```

The laptop has no wire to the stand, so the stand's 5 V can't flow back into its USB port. **Wire nothing from the ground XIAO to the stand,**
not even GND. The stand's XIAO needs no new firmware.

1. Fit the U.FL antenna to the second XIAO. Flash `xiao_ground/xiao_ground.ino` (board XIAO_ESP32C3, USB CDC On Boot: Enabled).
2. Disconnect phones and laptops from `EDF-STAND`: it takes one device, and that is now the ground XIAO.
3. Run `python3 host/ground_station.py`. The panel opens at http://localhost:8080. `--log run.log` also saves every line.

- **What stops the motor:** closing the panel, ending the program, laptop sleep or pulling USB (STOP after about 1 s), and losing the radio link
  (the MKR's own 1 s timeout). `cfg hb 0` and `fault off link` are refused here.
- **While the link is down** commands are refused, not queued. If one was sent just before the link died, the ground XIAO restarts to discard it.
- **Only this panel can send commands.** Other web pages open on the laptop are refused.
- **Not carried over:** the stand XIAO's own 5 V reading and boot messages.
- **Without the program:** any serial terminal shows the telemetry. Runs need `hb` sent 5 times a second. `gnd` shows the link status.
- If you change the Wi-Fi name or password in `xiao_bridge.ino`, change it in `xiao_ground.ino` too.

### Loop timing (`timing`, stand-3.9.0)

After every run the log shows the longest time between two radio checks, the longest time between two control steps, the slowest part of the
loop, and the slowest sensor read. `timing` prints it at any time, `timing reset` starts over. Aim: control close to 10,000 us, radio well below
that.

- Commands are checked first in every loop pass. Log lines are sent in the background. If the link can't keep up, sensor lines are dropped and
  counted; `#` messages are kept.
- With torque control live, one failed sensor read stops the run. A sensor bus that hangs for good is ended by the watchdog (restart, motor off).
- The watchdog (250 ms) is only fed while commands are being checked and, with the stabilizer on, the control step is running.

### One-time fault override (`override`, stand-3.8.0)

Name the faults to ignore in the panel's Log card, for example `override tilt` or `override lv imu`. The **next run** ignores those and only
those. Typed during a run, it covers that run. A second `override` adds to the first. The panel shows a red banner listing them.

| Name | Fault | With the override |
|---|---|---|
| `lv` | Low pack | The run starts and carries on |
| `arm` | Arming switch | The run starts and carries on |
| `tilt` | Tilt limit | The stabilizer keeps steering |
| `imu` | IMU read failure | The vanes go neutral, the fan keeps running |
| `model` | Torque model out of range | The vanes go neutral, the fan keeps running |
| `late` | Control loop late | Carries on |

- **There is no "everything" override.** Plain `override` and `override all` only list the names.
- **A lost link always stops the motor**, on the Wi-Fi side and on the cable between the boards. So do STOP, OFF and closing the panel.
- **What it can't skip, it says:** the log shows `OVERRIDE can't skip: ...` with the reason. `override link` (or `wifi`, `esc`, `zero`, `thold` ...)
  answers `can't override`. If any name is wrong, nothing is armed.
- **It works once.** It ends with that run, or with STOP, OFF, `override off`, a restart, or 120 s without a run starting.
- **It doesn't skip** the 3 s ESC arming wait, the setup steps for torque live mode (such as the gyro zero), or the height holds' own sensor
  and vibration aborts, because their throttle is computed from those sensors.

### Power cut

All of the stops above depend on software and the ESC signal. **Have a way to cut motor power by hand** before every powered run. Older sections call this
the ARM plug; check that yours is fitted and within reach.

The earlier firmware history and operating reference follow.

# ESC stand test: staircase throttle sweep

Steps the ESC throttle on **A5** from **5 % to 10 % duty** (1000 → 2000 µs at 50 Hz) and holds **1 s at each level**. It's driven from a laptop over the XIAO link (an ESP32-C3 on this stand).

**Status:** written against `firmware_wiring_handoff.md` (6 Dec 2026). It has since been flashed and run on the stand at low throttle. Keep the rig restrained and a hand-operated motor power cut in reach: this stand has no arming switch.

## Files

| Path | What |
|---|---|
| `mkr_stand/` | PlatformIO project for the MKR Zero (`pio run -t upload`) |
| `mkr_stand_arduino/mkr_stand_arduino.ino` | Same MKR firmware as a single Arduino IDE sketch (board: Arduino MKRZERO) |
| `xiao_ground/xiao_ground.ino` | Second XIAO ESP32C3 at the laptop: stand Wi-Fi to USB, see "USB ground station" |
| `host/ground_station.py` | Laptop side of it: the panel and plotter at http://localhost:8080 |
| `xiao_bridge/xiao_bridge.ino` | XIAO ESP32C3 (or C6) sketch: Wi-Fi, wired USB bridge, or ESP-NOW air/ground. On the C3, fit the U.FL antenna and an external status LED on D10 |
| `host/stand_host.py` | Laptop script: heartbeat, CSV log, Ctrl-C = stop |

## Default sweep

| Setting | Default | Change with |
|---|---|---|
| Levels | 5.0, 5.5 … 10.0 % = 1000, 1100 … 2000 µs (11 levels) | `cfg start 5`, `cfg end 10`, `cfg step 0.5` |
| Hold | 1000 ms per level (about 11 s total) | `cfg hold 1000` |
| Step back down | off (returns straight to 1000 µs) | `cfg down 1` |
| ESC frame rate | 50 Hz | `rate 100` (pulse widths are kept, and the true duty is reported) |

For the first spin-up, cap it: `cfg end 7`.

## Connection options

1. **Wi-Fi, one board (default, `ROLE_WIFI`).** The XIAO runs its own network.
   - SSID **`EDF-STAND`**, password **`edfstand1`** (change both in the sketch). 2.4 GHz, channel 6, one laptop at a time.
   - The laptop joins it and connects to **TCP `192.168.4.1:3333`**. No internet on the laptop while it's joined.
   - On Windows, untick "connect automatically" on your normal network so the laptop doesn't hop away mid-test.
   - If the TCP connection drops, the XIAO sends Ctrl-C + `stop` to the MKR at once. The MKR's own 1 s heartbeat timeout backs that up.
2. **Wired via XIAO (`ROLE_WIRED`).** Laptop USB → XIAO → MKR Serial1 (921 600 Bd).
3. **ESP-NOW, two boards (`ROLE_AIR` on the vehicle, `ROLE_GROUND` at the laptop).** No IP; the ground XIAO shows up as a serial port.
4. **Direct.** Laptop USB → MKR USB. The firmware accepts commands on both ports.

> **Power back-feed.** The handoff (§1.5) says USB plus the ESC BEC at the same time is not confirmed safe. In Wi-Fi mode nothing is plugged into the vehicle, so this doesn't arise. With the vehicle XIAO on USB (option 2), J-COM pin 3 (+5 V) ties the laptop's USB 5 V to the BEC bus: lift that pin or use a USB cable with its 5 V wire cut. The same goes for the MKR USB in option 4.
>
> **2.4 GHz.** Wi-Fi shares the band with the ELRS kill link. That's fine on the stand at M4. Before relying on the RC kill (M5, FS-9), test it with the Wi-Fi link active.

## Browser control panel (Wi-Fi mode)

Join **EDF-STAND** and open **http://192.168.4.1**. The panel has:
- live state, throttle (µs and %), step, pack voltage and arming switch (on this stand the voltage tiles read "check off" and the switch always reads OFF);
- a big STOP button (also the **Space** or **Esc** key), plus ON, Start sweep, OFF and Status;
- a slider to hold one level, the sweep settings, a log of every MKR event, and a box for raw commands.

Safety: the page polls the XIAO 5 times a second, and the XIAO turns those polls into heartbeats for the MKR. If the polls stop for 0.8 s (tab closed, laptop asleep, Wi-Fi dropped), the XIAO sends STOP. The page also sends STOP itself when it's closed. In a hidden tab a background worker keeps the polls going, so switching tabs is fine. The browser panel doesn't save a CSV; use `stand_host.py` when you need a log file. The two can't run at once from two devices, because the network takes one device at a time.

## Height hold on the rail (Z-hold, throttle only)

**Read this first.** With only the IMUs on board, height **cannot be observed**: no sensor measures position. The Kalman filter learns the accelerometer bias while the vehicle is known to be still on the rail floor, and it uses the floor as a constraint (height ≥ 0). In flight it is dead reckoning, and any leftover accel error grows with time²:

| leftover error | 2 s | 4 s | 8 s |
|---|---|---|---|
| 1 mg | 2 cm | 8 cm | 31 cm |
| 3 mg | 6 cm | 24 cm | 94 cm |

The biggest unknown is fan vibration that changes the accelerometer reading with throttle. Keep flights short, and use the drift that every flight reports to see how good your estimate really is.

**Sequence** (`zhold`, or **Run Z-hold** on the panel):

| Phase | What happens |
|---|---|
| SPIN | Fan up to about 50 % of the modelled hover throttle |
| CAL | Measures the gravity direction and size, with the fan running |
| PRELOAD | 3 s at about 80 % of hover, still on the floor. Zero-velocity updates learn the accel bias including fan vibration |
| LIFT | Throttle creeps up (0.08/s) until the accelerometer feels liftoff. That throttle becomes the **measured hover point**, friction and thrust-model error included |
| CLIMB → HOLD → DESC | PID on the estimated height, with smooth setpoints: climb at 0.15 m/s to `ztgt` (150 mm), hold `zhold` (2 s), descend |
| SINK | Open loop: thrust 3 % under the learned hover, 3 % less each second, until the landing bump is felt. It comes down whatever the estimate's drift or the rail friction |
| SETTLE | Throttle to 0 |

**Safety limits:**
- **Throttle cap:** `zumax`, default 0.75.
- **Estimated-height ceiling:** `zceil`, default 400 mm on the 500 mm rail. Reaching it forces a descent.
- **Speed limit:** above 1 m/s, the run switches to a blind sink.
- **Flight-time budget:** when it's used up, the vehicle descends.
- **Accelerometer failure:** an open-loop sink.
- **Lifts during PRELOAD:** this means the thrust model is too low. The run aborts and suggests a corrected `ztmax`.

`land` (or **Land**) descends under control. **STOP cuts the fan** and drops it onto the rail.

**After each flight** the log reports:
- the liftoff throttle and the learned hover thrust;
- the learned bias;
- **the drift at touchdown**: the estimate's height at the moment the bump was felt, minus the true height of 0.

**Settings:** `cfg` keys, each lost when the MKR restarts.

| Key | Meaning | Default |
|---|---|---|
| `ztgt` | hold height (m) | 0.15 |
| `zhold` | hold time (s) | 2.0 |
| `zclimb`, `zdesc` | setpoint speeds (m/s) | 0.15 |
| `zceil` | estimated-height ceiling (m) | 0.40 |
| `zmass` | moving mass incl. carriage (kg) | 1.52 |
| `ztmax` | static thrust at full throttle, 22.4 V (kgf) | 2.90 |
| `ztgam` | thrust ∝ throttle^ztgam | 1.0 |
| `zkp`, `zkd`, `zki` | height PID, in (m/s²) per m, per m/s, per m·s | 9, 4.8, 1.0 |
| `zumax` | throttle cap | 0.75 |
| `zqa`, `zqb` | filter: accel noise (m/s²), bias random walk (m/s²/√s) | 0.30, 0.0005 |
| `zpre` | preload (bias learning) time (s) | 3.0 |
| `zbump` | touchdown jolt threshold (m/s²) | 2.0 |
| `zlift` | liftoff accel threshold (m/s²) | 0.30 |
| `zsink` | sink thrust reduction per second | 0.03 |

**Telemetry:** `Z,ms,phase,zsp_mm,z_mm,zfree_mm,v_mm_s,bias_mm_s2,avert_mm_s2,u_x1000,pulse_us,sigma_z_mm` at 50 Hz. It's on the plotter under `zhold/` and in `RUN###.CSV` on the SD card. `sigma_height_m` is the filter's own 1σ height uncertainty, and it grows from liftoff onwards.

**Accelerometer filter:** the LSM6DSOX's internal low-pass filter is now on (about 42 Hz) to keep fan vibration from aliasing into the 200 Hz control loop. That also smooths `lsm6dsox/accel` on the plotter.

**Simulator:** `tools/zhold_sim` runs the same estimator and controller code against a rail model with friction, fan lag, and wrong thrust figures, sensor bias and vibration. Build it with `g++ -O2 -std=c++17 -o sim sim.cpp -lm && ./sim`. Over 200 noisy runs per case it never reached the top stop (worst 346 mm), and the worst landing was 0.54 m/s. Hold accuracy was 30–150 mm, depending on how much the vibration bias shifts with throttle. Put your own numbers into its cases.

**If Z-hold refuses with "hover throttle above the cap":** the thrust model scales with pack voltage as (V/22.4)^1.611. A floating A3 (no divider fitted) often reads 10–14 V, which makes the model think the pack is nearly flat. A3 is therefore ignored by default since stand-3.7.1: the model uses 22.4 V, and the low-voltage check is off. On older firmware send `cfg vsense 0`. Use `cfg vsense 1` once the divider is wired. If the pack really is that low, the refusal is right.

**Vibration and liftoff detection (stand-2.0, after the first hover log):** the first two Z-hold attempts never left the floor. Both aborted at PRELOAD with "lifted during preload", but the vehicle hadn't moved: the **fan's once-per-revolution shake was aliasing** into the accelerometer.
- **The rotor frequency:** the rotor turns at about 140 Hz at 1262 µs, and approaches 200 Hz around 0.33–0.37 throttle. Sampled at 200 Hz (the control loop) or 100 Hz (the plot stream), that folds down to 42 Hz, then to **2–8 Hz**, where it looks exactly like real motion.
- **What the log showed:** vertical accel noise of 0.67 m/s² rms at calibration and 1.6 at preload; gyro 39 °/s rms (1.4 at idle).

What changed:
- **Accelerometer anti-aliasing:** the LSM6DSOX now runs at 3333 Hz with its low-pass at ODR/400 (about 8 Hz), so the rotor shake is filtered inside the sensor, before the loop samples it. `cfg lsmlpf 0..7` changes it live (ODR/4 /10 /20 /45 /100 /200 /400 /800). This also smooths `lsm6dsox/accel` on the plotter. The gyro isn't filtered, so its fan-on readings are still vibration.
- **Filter tuned from the measured vibration:** CAL reports it ("calibrated: vibration X m/s2 rms"), and the filter's accel-noise term is raised to match.
- **Vibration abort:** if the vertical vibration is above `zvib` (0.8 m/s² rms), at calibration or later, it aborts with "balance the fan / soft-mount the IMU". At that level, height can't be estimated from the accelerometer.
- **Liftoff is judged on climb, not on a 50 ms accel average:** a leaky shadow integration must show more than `zliftz` (15 mm) **and** `zliftv` (0.05 m/s) together. Both thresholds scale up with the current vibration above `zvibref` (0.25 m/s²).
- **Hover throttle back-dated:** liftoff is now confirmed a few tenths of a second after it happens, so the hover throttle is taken back to where the climb began. The throttle creep is linear, so the time since liftoff is 3·climb/speed, plus 80 ms of fan lag. In simulation it lands within 0.002 of the true hover throttle.

Checks:
- **Replay of the real log** (`tools/zhold_replay`): the stand-1.9 core false-triggers at the same throttle as the hardware did. The stand-2.0 core doesn't.
- **Simulation:** 200 random runs per case, including the rotor alias at the logged strength (aborts on vibration) and after the filter fix (flies; 62 mm median hold error). No top-stop hits, and the worst height was 416 mm.
- **Replaying your own logs:** `g++ -O2 -std=c++17 -o replay replay.cpp -lm`, then `./replay all_<date>.csv <start_s> <end_s>`, using the panel's **Export all** CSV.

**Before the first flight:**
1. Weigh the moving parts and set `zmass`.
2. Check `ztmax` from your stand data.
3. Start with `zhold 1`.

## IMUs and the live plotter

**What the MKR reads:** all three IMUs on the STEMMA QT chain, by direct register access, so no libraries are needed. It streams `I` lines at 100 Hz (`cfg imuhz 10..200`).
- **BNO055** (0x28): IMUPLUS fusion. Accel, gyro, Euler angles, quaternion, linear accel, temperature and calibration status. It is reset through A6 at boot.
- **LSM6DSOX** (0x6A): 833 Hz, ±16 g, ±2000 °/s. Gyro, accel and temperature.
- **LIS3MDL** (0x1C): 80 Hz, ±4 gauss. Magnetometer.

Values are in each sensor's own axes; the −30° sled rotation isn't applied. Missing sensors are skipped, and a sensor with 20 failed reads in a row is dropped.

**Commands:**
- `imu` shows which sensors are present, read errors and BNO calibration;
- `imu off` and `imu on` stop and restart the stream;
- `imu reinit` rescans the sensors (takes about 0.8 s, not allowed during a run).

**Wiring:** STEMMA QT from the MKR header (SDA D11, SCL D12, 3.3 V, GND) to the BNO055, then on to the #4517 board. Also a single wire from MKR **A6** to the BNO055 **RST** pad.

**Plotter:** open **http://192.168.4.1/plot**, with a link from the control panel. It's PlotJuggler-style:
- **Signals:** every signal in a filterable tree with live values: IMUs, stand telemetry, profile, both 5 V rails.
- **Building plots:** drag signals onto stacked plots, or click a signal to add it to the highlighted plot. Click a legend entry to remove it. Up to 8 curves per plot; use "+ Plot" for more.
- **Navigating:** a crosshair synced across all plots, with values in the legends. P or Pause freezes the view; the mouse wheel zooms time; dragging pans; double-click returns to live. 130 s of history is kept.
- **Saving:** Export CSV saves the plotted signals, or everything if nothing is plotted. The plot layout is remembered by the browser.
- **STOP** (Esc or Space) works from this page too.

**3D pose view:** the "3D pose" button opens a pane beside the plots.
- **Orientation:** the vehicle's orientation from the BNO055 quaternion. If the BNO055 is missing, it uses LSM6DSOX gravity, which gives tilt only and no heading.
- **Readouts:** tilt from vertical, roll, pitch and heading. When Z-hold height is present, the vehicle is drawn at that height beside the 500 mm rail.
- **Follows the crosshair:** pause, hover over any moment in the plots, and the pose shows that moment.
- **Mount settings:** the sensor axis that runs along the vehicle, and the deck's yaw about it. The IMU deck is mounted with **sensor y along the vehicle axis**, with x and z radial, so the default is **y**. On first data, the page picks **+y or −y** from gravity, assuming the vehicle starts upright. Set the deck yaw (default −30°, measured by leaning the nose toward each vane) so that body x points at vane V1. Both settings are remembered by the browser.
- **Body angles to plot** (rocket convention, named by sensor axis; signs are right-handed about the sensor axes):
  - `pose/tilt_about_x_deg` and `pose/tilt_about_z_deg`: tilt about the two radial axes, worked out from the direction of gravity. They're absolute, so they don't drift, and they work from the LSM6DSOX alone. After a roll they are in the rotated body axes, which is the split the vanes would have to correct.
  - `pose/tilt_total_deg`: the angle between the vehicle axis and vertical.
  - `pose/roll_about_y_deg`: rotation about the vehicle axis, from the BNO055 quaternion, relative to the last "Level here" (or to when the page opened).
  - "Level here" zeroes the roll and both tilts, which also absorbs a small mounting misalignment.
  - **Don't use `bno055/euler/*`.** The BNO055 computes its Euler angles assuming sensor z is up, so with y along the vehicle its pitch sits near ±90°, where its roll and heading break down.
- **Level here:** takes the current orientation as upright with heading 0. That's useful on the rail, because IMU-only fusion has no absolute heading.
- **Controls:** drag to orbit the camera, wheel to zoom.
- **Model:** the drawing is schematic. The body axes are drawn on it: +x toward vane V1 (orange), +z along the nose.

**Displacement (dead reckoning) in the 3D view:** the vehicle is drawn at its dead-reckoned position, with a 6 s trail, and the camera follows it. The start point is the grey cross.
- **How it's computed:** the BNO055's gravity-removed acceleration (`bno055/lin_accel`) is rotated into the world frame by its own quaternion. Using the LSM6DSOX accelerometer instead would leak about 0.17 m/s² of gravity per degree of misalignment between the two chips.
- **Filtering:** one Kalman filter per world axis, with position, velocity and accel bias. The input is smoothed (0.1 s), with a **deadband** (default 0.1 m/s²) around the learned bias, so noise and slow bias creep don't integrate.
- **Ground model** (on by default): a two-state flight estimate.

  | State | What happens |
  |---|---|
  | **Grounded** (at start, and after every landing) | Not moving: position held, velocity 0. With the fan off, the accel bias is learned. With the fan on, the bias is frozen, so a real liftoff isn't absorbed into it. |
  | **Grounded → airborne** | Fan on, and real motion felt for 0.1 s (more than 0.3 m/s² up, or 0.5 m/s² sideways, above the bias). The motion since it began is back-integrated, so the climb isn't lost. |
  | **Airborne** | Acceleration integrates freely, **even if the thrust is cut**, so a fall is shown. Height can't go below the floor, and an upward jolt at the floor is touchdown, not acceleration. |
  | **Airborne → grounded** | Still for 0.5 s with the fan off, or 1.5 s with it on. Height snaps to 0, back on the floor it started from. |

  During Z-hold, the MKR's own phase decides the state (CLIMB/HOLD/DESC/SINK/BLIND = airborne). The live state is the `dr/airborne` signal, and transitions appear in the status line.
- **ZUPT** also applies while airborne, if the vehicle is ever detected still.
- **Leash** (default **off**): velocity leaks away with a 10, 4 or 1.5 s time constant. It bounds drift over long airborne periods, but it under-reports climbs and makes stop-start motion drift, so it stays off now that the ground model re-zeroes at every landing.
- **Simulated thrust-cut test,** with these defaults: a 300 mm climb read 264 mm, the hover settled 23 mm low over 2 s, the fall after the cut tracked it to the floor (lagging about 40 ms), and it re-grounded at 0 after landing.
- **Height:** comes from the MKR's Z-hold estimate when that's running.
- **Signals:** `dr/x_m`, `dr/y_m`, `dr/z_m`, `dr/speed_m_s`, `dr/sigma_m` (the filter's own 1σ, which grows between ZUPTs), `dr/still` and `dr/accel_world_*`.
- **Reset position** zeroes it. "Level here" also resets it, because it redefines the world frame.
- **It drifts.** Nothing on board measures position, and the filter can only bound the drift and smooth the noise. In simulation with mild noise and a 0.02 m/s² bias, it stayed within 16–20 mm over 30 cm moves with the leash off, and within 30–36 mm with a 4 s leash. Real fan vibration will be worse.

The data arrives over a Server-Sent Events stream on port 81 (`data: <line>` for every MKR line, plus `X,ms,xiao_5v,min` from the XIAO).

## Simulated drop-and-catch profile

Plays the stand_profile_sim curve (8 Dec) on the ESC. Use the panel's **Run profile** button, or send `profile`.

**The curve:** belly idle, flip, a landing burn at 0.97, braking, a hover near weight, then the cut at 10.6 s. Every point is multiplied by **scale**, which defaults to **0.50**. Raise it one run at a time with `cfg scale 0.6` or the panel's Apply button.

**The thrust model is assumed:** pulse = 1000 + 1000 × fraction µs, so 5 % duty means zero thrust and 10 % means full. Real EDF thrust grows faster than linearly with throttle, so compare the load cell trace against the command to see how far off the assumption is.

**Run sequence:**
1. 3 s countdown at 1000 µs, with beeps if the A0 buzzer is the active type.
2. The command updates at 50 Hz, with a slew limit of 2.0 per second (`cfg slew`).
3. The run ends at 11.1 s and drops back to 1000 µs. STOP or Space aborts at any point.

**Logging:**
- `P` lines go out at 50 Hz: `P,t_ms,target_x1000,cmd_x1000,pulse_us,vpack_mV,v5_mV,thrust_g`. The panel charts them, and **Download profile CSV** saves the run.
- If a microSD card is in the MKR Zero, each run is also saved on the card as `RUN###.CSV`.

**Optional load cell:** an HX711 on D0 (DOUT) and D1 (SCK).
1. Install "HX711 Arduino Library" by Bogdan Necula.
2. Set `#define USE_HX711 1` and re-flash.
3. Send `tare` with the stand still.
4. Set `cfg hxcal <counts per gram>` from a known weight, and `cfg lever 1.43`.

Thrust then appears as a second chart.

**Low-voltage stop:** the original sketch aborted below 3.4 V per cell under load. Here that's the general LV check, which is off by default because no divider is fitted. Once it is, turn it on with `cfg vsense 1` and then `cfg lv 20400`.

## 5 V rail monitor (brown-out hunting)

**Not wired on this stand yet**, so both `5V DIP` messages are off by default and the panel shows "check off".

Each board needs a divider on its 5 V input (both 10 kΩ top, 6.8 kΩ bottom; 5.5 V gives 2.2 V at the pin):

| Board | From | Top | Pin | Bottom |
|---|---|---|---|---|
| MKR | VIN | 10 kΩ | A2 | 6.8 kΩ to GND |
| XIAO | 5V pad | 10 kΩ | D1 | 6.8 kΩ to GND |

A2 is the M5 release-wire input, so it's free for the stand test.

How the readings are reported:
- **Sampling:** the MKR samples every 2 ms and the XIAO every 1 ms. Each keeps the lowest reading since its last report, so short dips show up.
- **Panel:** once the check is ticked in the Log card, shows each board's 5 V as "now (min)", in red when the minimum is under 4.5 V.
- **Log:** with `fault on v5dip` / `fault on xdip`, a `5V DIP` line appears in the log under 4.5 V (at most once a second per board), plus a line whenever either board restarts. The MKR's `BOOT` line and the XIAO's `XIAO BOOT … reset=` line say why: `BOD33`/`POR` on the MKR, `BROWNOUT` on the XIAO.
- **Download CSV** saves everything the panel has seen since the page was opened.
- **Telemetry:** `T` lines now carry two extra fields, `v5_mV` and `v5min_mV`. `stand_host.py` logs them.

The MKR's 5 V reading uses its 3.3 V supply as the ADC reference. If the 3.3 V itself sags (5 V under about 3.6 V), the reading stops being accurate, but by then the MKR will be resetting with `BOD33`.

## Running

```
pip install pyserial
# join Wi-Fi "EDF-STAND" first
python host/stand_host.py socket://192.168.4.1:3333          # interactive
python host/stand_host.py socket://192.168.4.1:3333 --auto   # on → 3.5 s arm → sweep → off
python host/stand_host.py COM7                               # wired options instead
```

Interactive sequence: `status`, `on` (wait about 3 s for the ESC arming beeps), arming switch ON if one is fitted, `sweep`. `stop` or Ctrl-C goes back to 1000 µs, and `off` stops the pulses.

The log is a CSV with one row per line from the MKR:
- `T`: 10 Hz telemetry (state, step, µs, duty, pack mV, arming switch);
- `S`: each step change, timestamped on the MKR;
- `#`: events (start, done, abort, errors).

## Commands (MKR)

`on`, `sweep`, `hold <pct>`, `stop` / `x`, `off`, `status`, `cfg <key> <value>`, `rate <hz>`, `vanes on|off`, `vanehz <hz>`, `override <faults>`, `hb`, `help`. A Ctrl-C (0x03) or ESC (0x1B) byte also stops immediately.

## Safety behaviour

**Defaults in this release** (`SAFETY_CHECKS 1` in the MKR sketch, `STOP_ON_LINK_LOSS 1` in the XIAO sketch):

| Check | Default | On this stand |
|---|---|---|
| Heartbeat timeout, 1 s | on | on |
| STOP when the panel or Wi-Fi goes away | on | on |
| Arming switch | off since stand-3.7.3 | **off**, none fitted |
| Low pack voltage | off since stand-3.7.1 | **off**, no divider fitted |

A sweep ends by itself at 1000 µs. **A Hold runs until you press STOP** or one of the link checks trips.
With `SAFETY_CHECKS 0` and `STOP_ON_LINK_LOSS 0`, as in the original stand-2.18, a Hold also keeps running if the laptop dies.

How it behaves:

- **Boot:** A5 is held low as plain GPIO, with no pulses until `on`. Each boot starts in OFF, whatever the reset cause (the cause is printed).
- **Pulse width:** hard-clamped to 1000–2000 µs whatever the config says. Changes land on a PWM frame boundary through the buffered CCB register.
- **Before a run** (`sweep` or `hold`), all of these must be true:
  - pulses have been on at 1000 µs for at least 3 s;
  - the arming switch (A1) is ON **and** has been seen OFF since boot (only with `REQUIRE_ARM_SWITCH 1`);
  - the pack voltage is not under the LV limit (only with `cfg vsense 1` and `fault on lv`).
- **During a run**, it drops to 1000 µs if:
  - there's no line from the host for 1 s (heartbeat; the script sends `hb` every 200 ms);
  - the arming switch goes OFF (only with `REQUIRE_ARM_SWITCH 1`);
  - the pack stays below 19.8 V for 1 s (only with `cfg vsense 1` and `fault on lv`).
- **`off` while running:** 1000 µs for 0.5 s, then pulses stop.
- **Watchdog:** 250 ms. After a reset, the MKR comes up in OFF with A5 low.
- **No full-throttle-at-boot path:** there's no ESC throttle-range calibration in this firmware.

**Using a plain serial terminal?** Send `cfg hb 0` first, or a run will abort after 1 s with no heartbeat. Only do this on the wired link with a motor power cut in reach.

**No arming switch, as on this stand?** See [Building for this stand](#building-for-this-stand).

## Choices to know about

- **Vanes:** off by default. `vanes on` holds each vane at its calibrated neutral (V1 1320, V2 1409, V3 1589, V4 1699 µs), at **50 Hz** rather than 330 Hz until B3 confirms the DS-239MG.
- **Watchdog:** 250 ms, not the handoff's 50 ms. USB CDC writes can stall briefly on a bench sketch.
- **BOD33:** not configured here. It's left at the board's fuse setting.
- **Buzzer:** A0 is held low, because the buzzer type is still open.
- **SD:** nothing is written to the SD card. The laptop CSV is the record.
- **Timing:** the step timing comes from `millis()` and doesn't drift. Each change takes effect at the next PWM frame (≤ 20 ms at 50 Hz).
- **ESP-NOW:** broadcast with no retries, so a lost command line is possible. Check the echo. A lost heartbeat burst longer than 1 s aborts the run, which is the intended failure direction.

## Untested register details to check on first bring-up

Check these on a scope with the ESC unplugged:
1. A5 is low through reset and in OFF.
2. After `on`, A5 shows 1000 µs at 20 ms period.
3. `hold 7.5` gives 1500 µs.
4. Pulling the USB/link with a `hold` active returns to 1000 µs within about 1 s.
5. `vanes on` gives 1320 µs on D3 (V1), 1409 on D4 (V2), 1589 on D2 (V3) and 1699 on D5 (V4).


## Vane / servo test (stand-2.4, direct drive)

Four vane servos on D4, D5, D2, D3 (V1 +x, V2 +y, V3 −x, V4 −y), TCC0 at 50 Hz (or 330 Hz with `vanehz 330`).
Power the servos from the separate 6 V UBEC, never the MKR 5 V rail.

Horns are direct drive: vane angle = servo angle, a straight line per side.
**Sign:** +δ turns a vane's trailing edge counter-clockwise seen from the nose looking aft (right-handed about
+z_B). The panel drawing shades that side and the 3D model uses the same convention.

### Calibrating (panel: "Calibrate servos (0 / +45 / −45)")

1. Servo power on. Press **Calibrate servos**; all four vanes go to their current zero pulse.
2. **Step 1/3:** with the −10/−1/+1/+10 µs buttons, jog each vane until it is straight. Press **Mark**.
3. **Step 2/3:** every vane jumps to the estimated +45°. Jog each one to exactly +45° (trailing edge CCW from the
   nose; a 45° set square against the duct wall helps). **Mark**.
4. **Step 3/3:** every vane jumps to the mirror image. Jog each one to −45°. **Mark**.
5. The new calibration is used at once (until the MKR resets) and the panel shows a line like
   `VCAL {"ref":45,"z":[1512,1499,1510,1500],"p":[1972,1959,1070,1960],"m":[1052,1039,1950,1040]}`.
   **Copy** it. To make it permanent: `python3 tools/vcal_apply.py '<that line>'` (or send the line over),
   then reflash the MKR.

**Back** returns to the previous step; **Cancel** or STOP restores the old calibration. A mark is refused
if a vane is less than 150 µs from zero, or if −45 is on the same side of zero as +45.
A servo mounted mirrored simply gets its +45 pulse below zero; that's fine.
Each side has its own slope, so a servo whose travel isn't symmetric is still mapped right (the summary warns
if the sides differ by more than 15 %).

Same thing from the command line: `vcal start`, `jog <n|all> <±us>` (or `servo n us`), `vcal mark`,
`vcal back`, `vcal cancel`, `vcal` (prints the calibration in use).

### Thrust point (panel)

Drag the yellow dot inside the duct drawing: it is the side force you want on the vehicle, seen from the nose
(+x right, +y up), its distance from the centre is the vane angle, and the dashed circle is vlim.
The vanes mix it with no roll:

    V1 = −fy,  V3 = +fy,  V2 = +fx,  V4 = −fx      (+ roll trim on all four)

A vane deflected +δ turns the flow toward its trailing-edge side, which pushes the vehicle the other way; the mixer
assumes that. If on the stand the push goes the wrong way, say so and the sign gets flipped.
If max |δ| would pass vlim, the whole command is scaled down together (direction kept).
Works while the motor is running (sweep, hold, profile, Z-hold), as do `vane n deg` and `vaneall`; the
vane tests, wiggle, port changes, calibration and raw `servo`/`jog` pulses stay locked out during a run, and
any raw pulse is cleared when a run starts. STOP centres the vanes.
Double-click the drawing or press Centre to zero it; "spring back" zeroes it when you let go.
Command line: `tv <fx> <fy> [roll]` (degrees). Mode shows `TV`.

### Servo ports

"Servo ports" (fold-out under the vane card) picks which pin drives which vane. Choosing a pin that another
vane uses swaps the two. **Wiggle Vn** moves that vane ±10° three times, so you can check you have the right one.
The calibration stays with the vane (the servo at that position), so swap ports before or after calibrating,
either works. Command line: `vport` (show), `vport <vane> <d2|d3|d4|d5>`, `vwiggle <vane>`.
Changes last until reset; the `VCAL {...}` line includes `"port":[...]`, and `tools/vcal_apply.py` writes both
the calibration and the ports into the firmware.

### Servo setup table (panel)

"Servo setup" (fold-out in the vane card) shows, per vane: its pin, zero / +45° / −45° pulses and direction, with
**Invert** (swaps +45 and −45), zero nudges (−10/−1/+1/+10 µs; they move all three pulses together), editable
±45 boxes, **Test +10** / **0** and **Wiggle**. Also the vane limit and slew. All of it uses `cfg vz/vp/vm<n>`,
`vport`, `cfg vlim/vslew`, applies at once and lasts until reset; **Make calibration line** gives the
`VCAL {...}` line (ports included) for `tools/vcal_apply.py` or to send for a reflash.
Check: **Test +10** on each vane, looking from above: the trailing edge must turn counter-clockwise.

### Commands

| Command | What it does |
|---|---|
| `vanes on` / `vanes off` | start/stop the servo pulses (on = all at neutral) |
| `vanetest sweep` | each vane ±amp sine in turn (3 s each), all together (3 s), V1/V3 opposed, V2/V4 opposed (2 s each) = 19 s |
| `vanetest steps` | per vane 0, +10, −10, +amp, −amp, 0 deg, 1 s each = 24 s |
| `vanetest stop` | end the test, all vanes to neutral |
| `vane n deg` | hold vane n at deg (±vlim) |
| `vaneall d1 d2 d3 d4` | set all four at once |
| `servo n us` / `servo n off` | raw pulse (500–2500 µs), off = back to angle mode |
| `jog <n\|all> <±us>` | nudge the raw pulse |
| `vcal start\|mark\|back\|cancel` | calibration wizard |
| `vcal` / `vanecal` | print the calibration in use (`VCAL-NOW {...}`) |
| `cfg vz<n> / vp<n> / vm<n> us` | set the pulse at 0 / +45 / −45 for one vane by hand (until reset) |
| `cfg vlim deg` | operating limit, default 22, max 45 |
| `cfg vamp deg`, `cfg vslew deg/s` | test amplitude (default 22, ≤ vlim), slew limit (default 500) |

Mapping: δ ≥ 0: us = z + (p − z)·δ/45; δ < 0: us = z + (z − m)·δ/45. Defaults until calibrated:
1500 / 1950 / 1050 µs (10 µs/deg). `stop` also sends the vanes to neutral.

Telemetry: `V,ms,mode,d1..d4 (deg×10),us1..us4,vlim,ports` at 25 Hz (ports = pin digit per vane, e.g. `4523`) while the vanes are on
(mode HOLD, TV, SWEEP, STEPS, WIGGLE, RAW, or CAL0/CAL+/CAL− while calibrating). The plotter lists them under
"vanes" and the 3D model's vanes deflect live.


## Gyro stabilizer (stand-2.8)

`stab on` (panel: **Stabilize**) holds the vehicle upright with the vanes, 100 Hz. Rates come from the
LSM6DSOX gyro (same axes as the BNO055; the BNO's fused gyro measured ~32 ms late on the stand), tilt from the
BNO055 quaternion blended with the LSM gyro (0.5 s complementary filter), so neither term is late.
`cfg sgyro 0` goes back to BNO-only. Needs the vanes calibrated and servo power on.

**Frames.** Sensor y runs along the vehicle; at `stab on` the sign is taken from gravity, so the vehicle must
be standing upright. The deck is turned `syaw` (−30°) about the axis so body +x points at V1, the same
construction as the plotter's mount settings (if V1 in the 3D view matches the real V1, the stabilizer is right).

**Law** (vane degrees, through the thrust mixer):

    fx = +(kp·ty + kd·ωy)     fy = −(kp·tx + kd·ωx)     roll = rkp·roll + rkd·ωz     (+ ki terms under thrust)

tx/ty are rotations about body x/y from upright (absolute, from gravity, minus the `stab level` trim);
roll is integrated from the gyro since `stab on`. The vanes sit behind the CG, so the side-force arrow points
the way the nose leans: that pushes the tail back under the nose.

**Defaults** kp 0.4, kd 0.20, ki 0; roll kp 0.15, kd 0.02, ki 0 (stand, 17 Dec: 1.0/0.15 with the BNO gyro and
50 Hz servos oscillated at 1 Hz on the pivot; the delay chain left no margin). Gains scale with hover thrust /
actual thrust (0.5–1.5×, Z-hold thrust model, `ssched 0` to turn off); neutral beyond 40° tilt; gyro low-pass 25 Hz. Vane slew limit 1000°/s. For less servo delay use `vanehz 330`
(if the servos stay cool and quiet).
A rough model (1.5 kg, ~0.03 kg·m² pitch inertia, vanes 0.2 m behind the CG, vane force guessed from duct
area) with the real delays (BNO 100 Hz + latency, 50 Hz servo frames, 500°/s slew, servo lag) holds tilt
from 0.3× to 3× that guessed authority, and roll (tiny inertia) from 0.3× to 3× at the low roll gains;
roll gains 3× higher oscillate. Treat the defaults as a starting point.

**Bring-up**
1. Motor off, servo power on, vehicle upright: **Stabilize**. Lean it by hand: the green arrow (vane push)
   must follow the yellow dot (nose lean). Twist it counter-clockwise seen from the nose: all vanes go +.
   If the arrow goes the wrong way, the mount/deck yaw is wrong; fix that, don't flip the sign.
2. **Level here** with it truly upright, if the readouts show a few degrees at rest.
3. Tethered, low throttle. Growing wobble → Off, `cfg ssign -1` (the vane force sign the mixer assumes is
   backwards). Fast buzz → halve kp and kd. Slow sloppy lean → raise kp. Steady lean under thrust → small ki.
   Same for roll with `srsign`, `srkp`, `srkd`, `srki` (the fan's torque gives a steady roll offset; rki removes it).

| Command | |
|---|---|
| `stab on` / `stab off` / `stab level` / `stab` | on, off, level trim (within 15°), status |
| `stab test` / `stab test stop` | bank test (below) |
| `cfg stamp deg`, `cfg stroll deg` | bank-test lean (1–15, default 5) and roll (0–90, default 20) |
| `cfg skp skd ski` | tilt gains (vane ° per °, per °/s, per °·s) |
| `cfg srkp srkd srki` | roll gains |
| `cfg ssign ±1`, `cfg srsign ±1` | flip tilt / roll output |
| `cfg syaw deg` | deck yaw about the vehicle axis (default −30: from above, IMU +x sits 30° from V1 toward V2) |
| `cfg stilt deg`, `cfg sglpf Hz`, `cfg simax deg`, `cfg ssched 0\|1` | cut-off tilt, gyro filter, integrator limit, thrust schedule |

Any manual vane command (test, wiggle, vane, servo, jog, calibration), `vanes off` and STOP switch it off;
the thrust point (`tv`) stays and adds as trim. Telemetry `A,ms,mode,tx,ty,roll,wx,wy,wz,fx,fy,r,gain`
(×10, gain ×100) at 25 Hz; the plotter lists it under "stab". Settings last until reset.


## Full log (panel: "Download log (CSV, all data)")

The control panel records every line it receives while it is open: status (T), sweep steps (S), profile (P),
IMUs (I, all three sensors), Z-hold (Z), vanes (V), stabilizer (A), the XIAO's 5 V (X), every event (#) and
every command sent (>). It comes from the live stream; if the stream drops, the status poll fills in.

- **Download log (CSV, all data):** one row per line, decoded into named columns in real units
  (`pc_time, t_s, type, mkr_ms, state, throttle_us, pack_V, mkr_5v_V, …, v1_deg…, stab_tilt_x_deg…, bno_…, lsm_…, text`).
  Columns that don't belong to a row's type are blank; filter on `type` to plot one stream.
- **Raw lines:** the same thing as the exact text the boards sent, each with a timestamp.
- **Clear log:** start a fresh recording (e.g. right before a test).

It keeps the last 250 000 lines: about 25 minutes with the IMU at 100 Hz (`cfg imuhz 50` doubles that).
Keep the panel tab open during the test; the plotter tab can stay open alongside (two stream clients max).


### Bank test (`stab test`, panel: **Bank test**)

With the stabilizer on and the motor at a steady hold, the stabilizer follows scripted targets (34 s):
upright 2 s → lean the nose to V1, V2, V3, V4 (2 s each, upright 2 s in between) → a cone, leaning `stamp` and going
round twice (4 s per turn) → roll to `stroll` and back. Targets move at most 20°/s (lean) and 30°/s (roll).
The panel shows the target as a white ring on the lean indicator; the yellow dot (actual lean) should follow it.
Telemetry: the `A` line gains `target lean x, lean y, roll` (×10); the plotter adds `stab/target_lean_*`,
`stab/lean_x_deg`, `stab/lean_y_deg` so target and actual can be plotted together. Past `stilt`, STOP, Stop test or
stab off end it. Start small (5°) and only on a rig where it can lean that far freely.


## Height sensors: 2 × VL53L0X on the base (stand-2.17)

Two VL53L0X time-of-flight sensors on the base, looking down, on the same I²C bus (STEMMA QT chain).

**Addresses.** The VL53L0X has no stored address and no jumper: every power-up it is at 0x29. So the MKR moves
them at every boot, using the **XSHUT** pins to hold one off while the other is moved:

Current build (22 Dec): **ToF 1 XSHUT on D7, ToF 2 has no XSHUT wire** (`PIN_TOF1_XSHUT 7`, `PIN_TOF2_XSHUT -1`
near the top of the ToF section). Startup, one at a time: hold D7 low (ToF 1 off) → ToF 2 is alone at 0x29 →
start it, move it to 0x32 → release D7 → ToF 1 wakes at 0x29 → start it, move it to 0x30.
D7 is the GPS EXTINT line in the M5 plan; if the GPS goes in, move the wire to D9 or D10 and change the number.

| Sensor | XSHUT | Address |
|---|---|---|
| ToF 1 | **D7** | 0x30 |
| ToF 2 | none | 0x32 |

With both wired (for example D9 and D10, set both numbers) they go to 0x30 and 0x31.

**XSHUT wiring:** one plain wire from the sensor board's **XSHUT** pad to D9 (ToF 1) or D10 (ToF 2); nothing else.
The breakout already pulls XSHUT up (to 2.8 V on most boards, not level-shifted), so the MKR only ever pulls it
**low** or lets go (input); it never drives it high. No resistor needed.

**One XSHUT wire is enough**: the sensor without one is found while the wired one is held off, moved to 0x32 and
takes the remaining slot (an MKR reset without a power cycle is handled too). With no XSHUT wire at all, both answer
at 0x29 and only one can be used: the boot log says so. Boot log: `# TOF1 ok @0x30, TOF2 ok @0x31 ...`.

**Start-up diagnostics (stand-2.17):** the boot log first lists every I²C address that answers with ToF 1 held off
(`# TOF start, ToF1 held off: I2C: 0x28 BNO055 0x29 VL53L0X-or-fin-BNO 0x6A LSM6DSOX ...`), and a sensor that fails says
why (nothing answering, not a VL53L0X, or timed out). `i2c` (or `tof scan`) lists the bus at any time. The start-up
timeout is 500 ms (60 ms was too short for the calibration on some sensors).

**Library:** install **"VL53L0X" by Pololu** from the Arduino Library Manager (start-up calibration only; readings
are taken directly, without waiting). `USE_VL53 0` at the top of the sketch builds without the sensors.

**De-noising.** Height = mean of the sensors' latest valid readings, minus `tofoff`, × cos(tilt) while the
stabilizer is on, then a spike gate (a reading more than `tofgate`, 120 mm, off the prediction is ignored unless 3 in a
row agree) and an alpha-beta tracker (height + speed, a = `tofa`). Simulated with 8 mm noise per sensor: steady error
6 → 4 mm rms, 3 % spikes of +600 mm fully rejected, about 12 mm behind while climbing at 0.3 m/s. `tofmed 1` adds a
median of 3 per sensor (a little smoother, about twice the lag). A longer `tofms` budget also lowers the sensor's own
noise (fewer readings per second).

**Zero per sensor:** with the vehicle on the ground, `tof zero 1`, `tof zero 2` or `tof zero both` (panel: a **Zero**
button on each sensor, **Zero both**, **Clear zeros**). The sensor's reading there, averaged over 15 readings, becomes its
0, so both report height above the ground even when they sit at different heights. `cfg tofz1 / tofz2 mm` set them by
hand. Zeros last until reset.

Telemetry (25 Hz): `L,ms,d1_mm,s1,d2_mm,s2,h_raw_mm,tilt×10,h_filtered_mm,speed_mm_s,zero1_mm,zero2_mm`.
Status s: 0 ok, 1 no target / out of range, 2 error, 3 stale, 9 absent. Heights are −9999 when nothing is valid
(a zeroed height can be slightly negative).

Panel card "Height sensors": both readings with status, the filtered height with raw and speed, a side view, and
Budget / Offset / Smoothing (off, light 0.6, normal 0.35, heavy 0.15). Plotter: `tof/1_mm`, `tof/2_mm`,
`tof/height_mm`, `tof/height_filt_mm`, `tof/speed_mm_s`, `tof/*_status`. Full log: `tof1_mm` … `tof_speed_mm_s`.

| Command | |
|---|---|
| `tof` | status of both, filter settings |
| `tof init` | re-detect and restart both (not during a run) |
| `tof on` / `tof off` | L lines on/off |
| `cfg tofms 20..200` | timing budget per reading (default 33 ms ≈ 30 Hz), applies on `tof init` |
| `cfg tofoff mm` | subtract from the height (sensors to the feet, so the ground reads 0) |
| `cfg tofa 0.05..1` | smoothing (default 0.35; 1 = none) |
| `cfg tofgate mm` | spike gate (default 120) |
| `cfg tofmed 0/1` | median of 3 per sensor (default off) |

Range about 30–1200 mm in this mode; dark or shiny floors and sunlight shorten it. Keep the legs, cables and the
exhaust out of each sensor's ~25° cone.


## Height hold on the ToF sensors (`thold`, panel: "Height hold on the ToF sensors")

Throttle-only height hold using the ToF height. **Zero the sensors on the ground first.**

1. **FIND:** the throttle ramps (fast to `thstart` 1300 µs, then `thfind` 120 µs/s) until the ToF sees lift-off
   (25 mm up and rising). Hover = that throttle minus 0.6 s of ramp (motor lag and detection). `thff` > 0 skips this.
2. **HOLD:** the target moves to the set height at `thrate` (150 mm/s), then
   `throttle = hover + g·(kp·e + ki·∫e − kd·v)`, e = target − height (mm), v = climb speed (mm/s),
   g = (hover − 1000)/500 so the loop stays the same whatever hover turns out to be,
   **clamped to [`thmin`, `thmax`]** (default 1100–1800 µs), slew 1500 µs/s, integrator ±300 µs and frozen while clamped.
3. **LAND** (`land`, or after `thtime` s): target down at 100 mm/s; 0.5 s on the ground → 1000 µs, done.

The loop uses its own lighter tracker on the ToF height (`thfa` 0.6): the display smoothing (0.35) adds enough lag
that a slow fan oscillated in simulation.

Safety: no valid height for 0.3 s → hover − 40 µs (slow sink), 1.5 s → abort to idle. Above `thceil` (800 mm) →
pulled down. No lift-off within 1 s at `thmax` → abort. STOP always works.

Simulated with the firmware code (1.52 kg, thrust 0.75–1.4× the model, linear or ^1.5, fan lag 0.12–0.2 s, two sensors
with 8 mm noise, a 6 mm mounting difference): holds within about ±10 mm, first climb overshoots 20–80 mm, a
1 s sensor dropout and a 2 s dropout (abort) handled.

| Command | |
|---|---|
| `thold [mm]` | start (default `thtgt`, 250 mm) |
| `thtgt mm` | new target while holding |
| `land` | land and stop |
| `cfg thkp thki thkd` | gains (defaults 0.20 µs/mm, 0.10 µs/mm·s, 0.15 µs per mm/s, for a hover 500 µs above idle) |
| `cfg thmin thmax` | throttle clamp (µs) |
| `cfg thtgt thrate thceil thtime` | default target, climb rate, ceiling, time limit |
| `cfg thstart thfind thff thfa` | FIND ramp, fixed hover (0 = find), loop tracker smoothing |

Telemetry 25 Hz: `H,ms,phase,target_mm,height_mm,speed_mm_s,throttle_us,hover_us,p_us,i_us,d_us`. Plotter: `thold/*`.
Full log: `th_*` columns. Run state shows `THOLD`.


## Fin latency test (bench, temporary) — `lat`

Measures command → actual vane movement with a second **BNO055 at 0x29** (ADR pin high) taped to the vane under test,
on the same I²C chain. The firmware finds it at boot (`# FIN IMU (BNO055 @0x29) ok`), or later with `lat init`.

**0x29 clash:** the VL53L0X sensors also start up at 0x29. With the fin IMU fitted, the ToF sensors are skipped for that
boot (`# TOF skipped ...`), and **unplug the ToF sensor without an XSHUT wire** (ToF 2) for the test, since it sits on 0x29 too.
Unplug the fin IMU and reset to get the ToF sensors back.

`lat <vane> [step] [repeats]` (panel: "Fin latency test", Run): steps 0→+s, +s→0, 0→−s, −s→0, 0→+2s, +2s→−2s, −2s→0,
repeated. Per step: 100 ms still (gyro baseline), the new pulse is written straight to the PWM (vane slew limit bypassed),
then the fin gyro (gyro-only, 2000 dps, 523 Hz bandwidth) is read at ~1.3 kHz for 400 ms. The rotation axis is found from
the data, so the IMU can be stuck on at any angle.

Reported per step: **frame wait** (the buffered pulse starts at the next servo frame, measured from the timer), **dead
time** (command → fin moving), **servo dead** (new pulse → moving), t10/t50/t90, settle (within 5 %), peak rate,
**moved vs commanded** (checks the calibration), overshoot, and WRONG DIRECTION if a step turns the fin the other way
from the first one. Then a summary per step size. Trace lines `Q,ms,vane,cmd×10,rate×10,angle×10` (every 4 ms,
0–300 ms) feed the panel's response plot, the plotter (`fin/*`) and the full log (`fin_*`).

Checked on the host against a simulated servo (20 ms frames, 6 ms + pulse dead time, 500 °/s): servo dead time read back
7.6–8.2 ms for 7.5 set, frame waits 3–19 ms, moved = commanded, a reversed step flagged.
At 50 Hz the frame wait alone averages 10 ms (0–20); `vanehz 330` cuts it to ~1.5 ms if the servos take it.


## Fault / warning switches (`fault`, panel: Log card) — stand-2.16

**Voltage checks are off by default** (stand-3.7.1): no pack or 5 V dividers are fitted yet, so nothing watches the battery.
Use a separate LiPo alarm. Once the dividers are wired and checked against a meter: `cfg vsense 1` and `fault on lv` for the
pack, `fault on v5dip` and `fault on xdip` for the two 5 V rails. These reset on restart; change the defaults in the code to keep them.

Untick a category in the Log card (or `fault off <name>`) to stop it. Warnings you switch off are remembered in that
browser and re-sent when the page opens (the boards forget on reset), and they're also hidden from the log view,
including the history the XIAO replays to a new page. The full CSV / raw log still records everything.

| Name | What | Kind |
|---|---|---|
| `v5dip` | "5V DIP MKR" (once a second while the 5 V reading is low or wrong) | message |
| `xdip` | "5V DIP XIAO" (handled by the XIAO) | message |
| `imu` | "IMU lost ..." | message (the IMU is still dropped) |
| `stab` | "STAB past stilt / back in range" | message (the cut-off still works) |
| `thold` | "THOLD above the ceiling" | message (it is still pulled down) |
| `tof` | ToF wiring notes at start-up / `tof init` | message |
| `link` | heartbeat abort: stops the motor if the panel / Wi-Fi is quiet for 1 s (`cfg hb`) | **abort** |
| `lv` | low-pack refusal / abort (`cfg lv`): needs a working pack reading | **abort** |

`fault` lists them; `fault off all` / `fault on all` switch the messages only; link and lv change only when named (the
panel asks before switching them on). On this build `link` is on by default and `lv` is off.
