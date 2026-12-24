# Seven-second stand test

This MKR update works with the existing AirX radio panel. On a Mac, unzip the package and open **Install on Mac.command** with the MKR on USB and ESC motor power disconnected. The installer uses Arduino CLI (also bundled with Arduino IDE) and the installed Arduino SAMD board package. The full sketch is included for an IDE upload.

On the restrained 6S stand, use the usual live controller setup and a verified steady Hold. Leave the stand hands-off and send **leancheck** in the panel’s raw command box. It keeps current gains, records the initial lean, requests 2° toward V1 for two seconds, returns the target to upright for four seconds, and stops the motor. STOP works throughout. It does not start the fan.

The panel log shows the active body-Y gains, start angle, peak lean, how far it crossed upright on return, the mean absolute upright error over the last second, and the percentage of samples limited. Compare runs at the same Hold setting. Look for a peak near 2° and a small return error. If the reported start angle is already near or beyond the target, the peak alone is uninformative. Use **Download log (CSV, all data)** for the traces.

The command requires the live stabilizer, A1 interlock, heartbeat and a plausible protected 6S pack reading above the configured cutoff. Resolve the previously reported voltage-sense discrepancy before a powered test. The software timing and summary calculations were tested on the host and the MKR Zero sketch was compiled. Physical response and stop timing still require stand verification.
