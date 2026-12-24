# Build and validation report

Base repository commit: `45832361b6a54f7b6f38895a05a715fa9403e8cc`.

Arduino CLI 0.34.0; Arduino SAMD 1.8.14; ESP32 Arduino 3.3.13; SD 1.2.4; Pololu VL53L0X 1.3.1.

| Target | Flash bytes | RAM bytes | Result |
|---|---:|---:|---|
| mkr-arm (stand-3.4.3-nolv) | 125388 | 13136 | Compiled successfully |
| mkr-stand-no-switch (stand-3.4.3-nolv-extkill) | 125268 | 13136 | Compiled successfully |
| xiao-c6 | 1200643 | 66232 | Compiled successfully |
| xiao-c3 | 1169697 | 60524 | Compiled successfully |

The MKR images were rebuilt without the pack-voltage start refusal, low-voltage abort and leancheck voltage gate, and with the thrust model fixed at 22.4 V by default (`cfg vsense 0`). The XIAO images were not rebuilt: their panel still shows a "low pack" box, which the new MKR firmware rejects as an unknown fault.

Passed:

- Native C++11 torque-adapter tests with address/undefined-behavior sanitizers: axis signs matched to AirX, both force inverse methods, saturation, parameter validation, low-thrust neutral, out-of-range refusal, spool lag, incomplete/stall table refusal.
- Node tuning-panel tests: parameter acknowledgement, rejected-live sequencing, live enable, SI telemetry rendering, table validation, motor-stop gating and cancelled command sequences.
- Embedded panel and plot scripts parsed successfully with Node.
- Both MKR entrypoints and headers synchronized; whitespace/diff checks passed.
- Latest user VCAL compared to source and confirmed as exact binary calibration data in both final MKR images.

Not performed: firmware upload, oscilloscope/PWM checks, live IMU/ToF validation, physical kill/link-loss tests, or powered stand tests. There is no new measured aerodynamic calibration. Lookup live output requires a complete force-table upload. UI behavior was unit-tested with an in-memory DOM and command acknowledgements, not a physical XIAO session.

PlatformIO MKR profiles are provided, but Arduino CLI is the verified release build path.

## Subsequent bench observations

The MKR Zero accepted the A1-interlocked image and its flash checksum was verified. The panel reported gyro zeroing complete. During preview startup the stabilizer reported that a valid BNO055 attitude was unavailable. This remains unresolved. No powered validation is recorded.
