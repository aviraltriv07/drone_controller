# ESP32 + MPU9250 orientation and USB serial (Stage 3)

This project uses PlatformIO with **ESP-IDF 6.1.1 and Embedded C**. It retains
the register-level MPU/I2C driver, estimates orientation with a complementary
filter, and now sends CRC-protected attitude packets over the ESP32 USB serial
connection to a separate Python laptop application. It does not use Arduino
or implement a 3D simulator.

## Hardware and Windows setup

The wiring remains unchanged: VCC to 3.3 V, GND to GND, SDA to GPIO 19,
SCL to GPIO 22, ADD/AD0 to GND, and NCS/CS to 3.3 V. INT on GPIO 18 is unused.
Check the breakout's onboard I2C pull-ups before adding external ones; do not
pull ESP32 lines to 5 V.

Build/upload/monitor in VS Code's PowerShell terminal:

```powershell
pio run
pio run -t upload
pio device monitor -b 115200
```

The sample rate and telemetry rate are configured near the top of `src/main.c`:
`IMU_SAMPLE_RATE_HZ` defaults to 100 and `OUTPUT_RATE_HZ` to 10. The app
currently accepts 50 or 100 Hz to match its FreeRTOS periodic timing; the MPU
driver computes `SMPLRT_DIV` from that requested rate. The default 100 Hz
rate matches the MPU9250 with `CONFIG=0x03` and `SMPLRT_DIV=9`. Choose 50 if
timing is too heavy. At the default settings, every tenth sample is sent as a
telemetry frame; orientation estimation still runs at 100 Hz.

## Startup calibration procedure

1. Reset the ESP32 with the IMU resting flat and still, with its sensor +Z
   axis pointing up. Keep it still for the two-second accel/gyro calibration.
   If calibration is rejected, the program says so and idles instead of
   publishing misleading angles; reset and retry on a stable level surface.
2. If the driver detected the AK8963 (`WIA=0x48`), slowly rotate the IMU
   through all orientations for the following 20 seconds. Move it away from
   steel, magnets, speakers, motors, and current-carrying wires. The program
   accepts magnetometer calibration only if all three axes have enough span
   and the estimated field radii look plausible.
3. If the magnetometer is absent or calibration is rejected, accel/gyro
   orientation remains available. Yaw is then gyro-integrated from an
   arbitrary zero and will drift; output explicitly labels that yaw source.

Calibration is calculated in RAM on each boot; it is not saved to NVS. The
accelerometer procedure removes offsets in one known flat pose, not scale,
cross-axis, or nonlinear errors. For better accelerometer accuracy, use a
six-face calibration. Magnetometer calibration uses min/max hard-iron offsets
and per-axis soft-iron scale only; it cannot correct cross-axis distortion.
Its quality depends on complete 3D rotation and a magnetically clean area.

## Code organization and important functions

- `src/imu.c` / `src/imu.h` retain the Stage 1 register driver and sample
  structure. `imu_init()` now accepts a sample rate and calculates
  `SMPLRT_DIV`; it still verifies `WHO_AM_I`, and the AK8963 `WIA` plus fuse
  sensitivity values before setting `mag_supported`. `imu_read_sample()`
  continues to return raw axes and scaled integer readings.
- `src/sensor_calibration.c` / `.h` accumulate stationary samples,
  `sensor_calibration_finish_stationary()` validates stillness and level
  orientation, and computes gyro bias plus one-position accelerometer
  offsets. `sensor_calibration_add_stationary_sample()` adds a sample;
  `sensor_calibration_finish_stationary()` checks the averages and gyro
  variance before setting the valid flag. Magnetometer extrema are collected
  by `sensor_calibration_add_magnetometer_sample()`;
  `sensor_calibration_finish_magnetometer()` rejects insufficient or
  implausible 3D coverage. `sensor_calibration_apply()` subtracts the
  accepted accel/gyro biases and applies accepted magnetic offsets/scales.
- `src/orientation.c` / `.h` implement accelerometer angles and the
  complementary filter. `orientation_init()` sets the smoothing time
  constant and declination. `orientation_update()` takes calibrated samples
  and elapsed seconds, integrates gyro rates, corrects roll/pitch from gravity,
  and corrects yaw from a calibrated, fresh magnetic sample only. Its helpers
  wrap angles and calculate a tilt-compensated compass heading.
- `src/main.c` sequences sensor discovery, calibration, periodic updates, and
  telemetry. It retains reset-cause logging and reports I2C/calibration
  errors rather than silently using invalid calibration.
- `src/telemetry.c` / `.h` format versioned CRC frames and enqueue them to a
  dedicated UART TX task. The sensor task does not wait for USB transmission.
- `src/CMakeLists.txt` registers the C modules with ESP-IDF. The I2C bus,
  scanner, and `platformio.ini` are reused.
- `laptop/serial_protocol.py` validates frames and sequence numbers;
  `laptop/gesture_controller.py` reconnects to the COM port, plots sensor and
  command values, and handles keyboard controls; `laptop/control.py` maps
  attitude into bounded, smoothed virtual commands. Python tests live in
  `laptop/tests/`.

## Equations and conventions

With the configured MPU ranges, convert raw readings first:

```text
accel_g = accel_raw / 16384
gyro_dps = gyro_raw / 131 - calibrated_gyro_bias_dps
```

At rest, the stationary accelerometer calibration expects +Z up and
approximately `[0, 0, +1] g`. It estimates `accel_bias_g` as the average
reading minus that expected vector. Gyroscope bias is the average stationary
rate. Calibration rejects excessive gyro variation/rate and a non-level or
non-1-g accelerometer average.

The accelerometer tilt angles (degrees) are:

```text
roll_acc  = atan2(ay, az)
pitch_acc = atan2(-ax, sqrt(ay*ay + az*az))
```

For each elapsed interval `dt`, gyro prediction is `angle_pred = angle +
gyro_rate * dt`. The complementary correction is:

```text
alpha = tau / (tau + dt)
angle = alpha * angle_pred + (1 - alpha) * angle_acc
```

`tau` defaults to 0.25 seconds in `main.c`. Increasing it trusts the gyro
longer (smoother, slower gravity correction); decreasing it corrects drift
faster but makes angles more sensitive to vibration/linear acceleration.
Accelerometer corrections are skipped when measured acceleration magnitude is
outside 0.75-1.25 g; gyro integration continues. Roll correction uses the
shortest circular angular difference around ±180 degrees.

Yaw is integrated from bias-corrected Z gyro. When the detected AK8963 has
passed runtime calibration and produces fresh, non-overflow data, the code
applies tilt compensation using current roll/pitch, calculates magnetic
heading, and smoothly pulls yaw toward that heading. The default magnetic
declination is 0 degrees; set `MAGNETIC_DECLINATION_DEG` for local true-north
heading if desired. The heading sign assumes the sensor's X/Y/Z axes match
the equations; remap axes if the board is mounted differently.

When magnetic heading is not used, yaw has no absolute reference. Gyro bias
calibration slows drift but cannot eliminate it. Even with the compass,
nearby magnetic interference or poor calibration can make yaw inaccurate.
The min/max calibration is valid only after the startup rotation was broad
enough in all three axes.

The magnetic calibration math is:

```text
hard_iron[i] = (max[i] + min[i]) / 2
radius[i]    = (max[i] - min[i]) / 2
mean_radius  = (radius[x] + radius[y] + radius[z]) / 3
mag_corrected[i] = (mag[i] - hard_iron[i]) * mean_radius / radius[i]
```

For tilt compensation, with the current roll and pitch:

```text
Xh = Mx*cos(pitch) + Mz*sin(pitch)
Yh = Mx*sin(roll)*sin(pitch) + My*cos(roll) - Mz*sin(roll)*cos(pitch)
heading = atan2(-Yh, Xh) + magnetic_declination
```

All trigonometric inputs are radians; displayed angles are degrees. This
assumes the magnetometer and accelerometer axes are aligned with the documented
body frame. A different physical mounting needs an explicit axis/sign remap.

### Why Madgwick can be a later improvement

Madgwick fusion uses a quaternion state and a gradient-descent correction
against gravity and (optionally) the Earth's magnetic field. Compared with
this simple Euler complementary filter, it handles 3D rotations more
consistently and avoids Euler-angle singularities internally; it can also
produce smooth orientation at low computational cost on an ESP32. It still
needs good sensor calibration and a trustworthy magnetometer, and cannot
remove magnetic interference. This stage intentionally keeps the
complementary filter easier to inspect and tune.

## Validation

- **Stationary:** after calibration, leave the IMU still. Roll and pitch
  should settle and remain relatively stable; small noise is normal.
- **Forward/back tilt:** rotate the board around its lateral axis. Pitch
  should change smoothly and return when level.
- **Left/right tilt:** rotate around its longitudinal axis. Roll should
  change smoothly and return when level.
- **Yaw:** with accepted mag calibration, rotate slowly about the vertical
  axis. Yaw should follow heading and wrap at ±180 degrees. Without valid
  mag calibration, yaw follows gyro rate but drifts over time and starts at
  an arbitrary reference. Rotating while tilted tests the tilt-compensated
  compass path.
- The Stage 2 firmware log printed raw values; Stage 3 sends only roll, pitch,
  and yaw over the framed USB protocol. The laptop plots angles at the received
  rate. A `magnetic` flag means a valid compass correction was used for that
  sample; otherwise yaw is gyro-based and relative/drifting.

Magnetometer calibration matters because hard-iron offsets shift the field
center and soft-iron effects distort axis scale. Either error biases compass
heading; ferrous material or powered electronics can distort the field even
after calibration. Recalibrate after changing the mounting or surrounding
hardware.

## Stage 3 — USB Serial and laptop control

### Wire protocol

UART0 is the ESP32 board's USB-UART bridge. Firmware sends 115200 baud, 8-N-1
newline-delimited ASCII frames in this format:

```text
@1,sequence,timestamp_ms,roll_cdeg,pitch_cdeg,yaw_cdeg,flags*CRC16\n
```

- `@` starts a frame; LF (`\n`) terminates it.
- `1` is the protocol version.
- `sequence` is an unsigned 32-bit counter that wraps; gaps indicate dropped
  packets. `timestamp_ms` is the ESP32 monotonic uptime in milliseconds.
- The three angles are signed integer centidegrees: `-1234` means `-12.34°`.
- `flags` is a bit field: bit 0 means a calibrated magnetic heading corrected
  yaw for this sample; bit 1 means firmware has observed a UART/queue error.
- `CRC16` is four uppercase hexadecimal digits. It is CRC-16/CCITT-FALSE
  (polynomial `0x1021`, initial value `0xFFFF`, xorout `0`), over ASCII bytes
  from the version digit through the final flags digit. It excludes `@`, `*`,
  the checksum text, and LF.

The firmware uses a bounded FreeRTOS queue and a separate UART transmit task.
If the queue is full, that frame is dropped rather than delaying IMU sampling;
the sequence gap and sticky transmission-error flag report this. The TX task
checks the UART driver's byte count and drain result. Invalid or corrupted
lines (including startup ESP-IDF log text on UART0) are discarded by the host.

### Laptop install/run (Windows PowerShell)

From the project root, create a Python 3.10+ environment, install dependencies,
list ports, then run with your ESP32 COM port:

```powershell
py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r laptop\requirements.txt
python -m laptop.gesture_controller --list-ports
python -m laptop.gesture_controller --port COM5
```

Omit `--port COM5` to auto-select a unique USB serial port and keep retrying
after a disconnect. If several candidate ports exist, select by number or
provide `--port`. Close PlatformIO Serial Monitor while the Python program is
connected; the COM port is normally exclusive. The application rejects bad
CRC/format/range frames and stale/out-of-order sequence numbers, reports
rejected lines and sequence gaps, and reconnects after serial errors. If the
ESP32 reboots without a COM disconnect, its lower uptime timestamp resets host
sequence tracking.

### Virtual control mapping and safety

The first valid telemetry does not arm control. Press **N** with the hand in a
comfortable neutral pose to capture roll/pitch/yaw offsets. Relative hand
pitch drives virtual pitch, hand roll drives virtual roll, and relative yaw
drives virtual yaw. The controller applies a 3° dead zone, maps a 35° hand
tilt to the ±100 command limit, smooths over 0.12 seconds, and starts with
sensitivity 1.0×. Increase/decrease sensitivity with **+/-**; throttle starts
at zero and changes by 5 with **W/Up** and **S/Down**. Throttle is clamped to
0..100 and is not inferred from orientation.

- If no valid frame arrives for 0.5 seconds, roll, pitch, yaw, and throttle
  commands immediately go to zero and control disarms. After telemetry
  resumes, press **N** with a fresh neutral pose to re-arm.
- **Space** latches emergency stop and zeros outputs. **R** clears the latch
  but disarms and clears neutral; press **N** again to re-arm.
- Until neutral is captured, outputs remain zero. These are virtual command
  values only; there is no real motor or flight-controller output.

The top plot shows roll/pitch/yaw; the lower plot shows mapped commands.
The status text shows connection, failsafe/armed state, yaw source, sensitivity,
and ESP-reported transmission errors. The test suite checks CRC parsing,
sequence rollover, neutral/dead-zone mapping, output bounds, timeout failsafe,
and emergency reset:

```powershell
python -m unittest discover -s laptop\tests -v
```

First verify at rest and through hand tilts/rotation in the plots, then unplug
the ESP32 and confirm the displayed commands return to zero and the app
reconnects after replugging. No simulator or laptop-to-ESP control channel is
implemented in this stage.

## Stage 4 — Three.js virtual drone simulator

Stage 4 adds a browser-based simulator without changing the ESP-IDF firmware or
removing the Stage 3 plotting application. The Python bridge reuses the
existing packet parser and `ControlMapper`; it owns the COM port, neutral
calibration, command limits, and serial-timeout failsafe. The browser receives
read-only attitude/control state and sends only bounded UI actions back to the
bridge. Neither the bridge nor the simulator has a motor/flight-controller
output path.

### Added files

```text
laptop/
  bridge.py                 Serial reader, control state, localhost WebSocket
  control.py                Existing calibration and safe command mapping
  serial_protocol.py        Existing versioned frame and CRC parser
  tests/test_bridge.py      State and local WebSocket integration tests
web/
  index.html                Dashboard and Three.js module import
  styles.css                Responsive simulator dashboard styling
  main.js                   3D drone, landscape, camera, dashboard, WebSocket UI
  physics.js                Bounded virtual movement and altitude dynamics
```

### Install and run on Windows

Use Python 3.10 or later. Close PlatformIO Serial Monitor and the Stage 3
`gesture_controller` first; only one application can own the ESP32 COM port.
Install the Python dependencies if not already installed:

```powershell
.\.venv\Scripts\Activate.ps1
python -m pip install -r laptop\requirements.txt
python -m laptop.bridge --list-ports
```

Open two PowerShell terminals from the project root. Start the bridge in the
first, substituting the ESP32's port:

```powershell
python -m laptop.bridge --serial-port COM8
```

Start the browser's static file server in the second:

```powershell
python -m http.server 8000 --bind 127.0.0.1 --directory web
```

Open `http://localhost:8000` in a browser. The page loads Three.js 0.170.0
from jsDelivr, so an internet connection is needed for the 3D module. The
Python WebSocket server binds only to `127.0.0.1:8765` and accepts the two
localhost origins used by the instructions. Keep both terminals running.

### Data flow and controls

1. ESP32 sends the Stage 3 CRC-16 packet at 115200 baud.
2. `laptop.bridge` validates framing/checksum/sequence and uses the existing
   calibration, sensitivity, dead-zone, smoothing, and control limits.
3. Every 50 ms it publishes the latest fused orientation, neutral-relative
   angles, normalized commands, mapping configuration, serial
   connection/freshness, arm/failsafe status, and link counters over WebSocket.
4. The browser updates the dashboard and 3D simulation at animation-frame
   rate. WebSocket disconnect or 600 ms without a bridge state immediately
   discards sensor-derived commands. The bridge disarms whenever a browser
   WebSocket session connects or disconnects, so a reconnect also requires a new
   neutral capture.

The WebSocket state includes `raw_orientation` (fused ESP32 Euler angles),
`neutral_reference`, `relative_orientation`, and
`commands_normalized.forward_backward`, `.left_right`, `.yaw_rate`, and
`.altitude`. The movement/yaw fields are bounded to -1..1; altitude is 0..1.
The browser validates required fields and ranges and rejects malformed state
instead of silently substituting zeros. The legacy percentage-valued `control`
object remains available, but the simulator consumes the normalized fields.
The browser can request neutral capture, emergency stop/reset, mapping
configuration, and throttle changes; the bridge validates each request and
returns an explicit result. Run the bridge with `--verbose` to log parsed and
mapped serial packets; browser-side accepted-packet diagnostics are in the
developer console.

Press **N** with the hand in a comfortable neutral position to arm. Capture
neutral again after every WebSocket reconnect. Positive normalized pitch
accelerates the virtual drone forward; positive normalized roll accelerates it
right; normalized yaw changes its yaw rate. The sensitivity, deadzone,
full-scale tilt, and smoothing sliders update the Python mapper; the default
deadzone is 3°, full-scale tilt is 35°, and smoothing is 0.12 s. In sensor
control mode, **W/Up** and **S/Down** raise/lower the altitude target.
**Space** latches emergency stop. **R** clears that latch and disarms; press
**N** again to re-arm. A serial timeout zeros controls and disarms; after
telemetry resumes, capture neutral again.

Press **T** or the keyboard-test button to test the simulator without an ESP32:
**Up/Down** move forward/back, **Left/Right** move left/right, **A/D** yaw,
and **W/S** adjust altitude. This explicit local test mode bypasses only the
sensor/serial command path inside the virtual simulator; it does not generate
sensor readings or affect firmware. Emergency stop and reset still work.

The live mapping diagnostics panel separates absolute fused angles, captured
neutral, neutral-relative angles, and normalized commands. The WebSocket and
serial statuses are shown separately so a failure can be localized to the
sensor/serial, Python mapper, or browser connection.

The model uses a damped acceleration/velocity/position update with an 8 m/s
horizontal speed cap, bounded terrain area, smoothed yaw/tilt, and a
gravity-based vertical controller that follows a throttle-derived altitude
target. With invalid controls, horizontal input is removed and the altitude
target returns to ground level. The camera follows behind the drone. The
four guarded rotors animate, and the red nose marker shows forward. The axes
indicator marks world X/Y/Z. If the IMU is mounted so that forward/back or
left/right signs are reversed, invert the `pitchCommand` or `rollCommand`
assignment in `web/physics.js`; hardware mounting signs cannot be inferred
from the software alone.

### Stage 4 validation

Run the host-side parser, control, and bridge/WebSocket tests from the project
root:

```powershell
python -m unittest discover -s laptop\tests -v
```

For physical serial validation, keep the ESP32 connected, run the bridge with
its selected COM port, and confirm the dashboard reports fresh telemetry and
the changing roll/pitch/yaw values. Capture neutral, tilt the hand in each
direction, and verify that the relative angles and corresponding normalized
commands change before checking movement and rotor response. Raise and lower
altitude with the keyboard. Trigger **Space**, then unplug the ESP32:
the dashboard should show emergency/failsafe and the drone should stop
accepting tilt input and settle toward the ground. Reconnect serial, capture
neutral, then verify control resumes. The bridge tests exercise the local
WebSocket contract without a sensor; keyboard-test mode can verify browser
physics without a serial link. Actual sensor orientation, browser GPU rendering,
and physical disconnect timing still require the hardware/browser check above.
