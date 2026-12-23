# AirX: ready for controlled stand bring-up

1. **Flash the matching MKR build and your XIAO build.** Sources are in `mkr_stand_arduino/` and `xiao_bridge/`; prebuilt images are in `firmware/`. MKR `mkr-arm` requires A1 OFF→ON. `mkr-stand-no-switch` omits A1 only and is for the constrained stand with an independent motor kill. XIAO C6 and C3 images are not interchangeable.
2. With the fan disconnected, open the existing **EDF-STAND** Wi-Fi page at **http://192.168.4.1**. Find **Torque controller · physics / lookup**.
3. **Read settings → Zero gyro (fan OFF) → Preview corrections.** Preview shows the math but leaves vane corrections neutral.
4. Check logical vane identity/neutral with the original manual vane controls. Then perform STOP/link-loss checks with the motor disconnected.
5. For restrained powered testing: **Enable stand output**, use the original **ON** and arming wait, then a low **Hold** setting. The new controller initially limits correction to **10°**. STOP cuts thrust and neutralizes correction.
6. Stop the motor before **Apply values**. Tune/export settings in the panel. Select **Lookup** only after uploading real force data; the synthetic factory example is preview-only.

Your latest calibration is embedded in both MKR source copies and both compiled MKR images:

| Vane | Port | Neutral | +45° | −45° |
|---|---|---:|---:|---:|
| V1 | D3 | 1320 | 1800 | 900 |
| V2 | D4 | 1409 | 1900 | 900 |
| V3 | D2 | 1589 | 2069 | 1100 |
| V4 | D5 | 1699 | 2200 | 1200 |

All pulses are μs. Sensor mount/pin drivers are preserved from AirX. The new physics coefficients and gains still need verification on your stand. This package was compiled and tested in software; it has **not** been flashed or powered on your hardware.

See **TEST_STAND.md** for the full procedure, command list, lookup format and limitations. See **BUILD_REPORT.md** for exact builds and test results.
