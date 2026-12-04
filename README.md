# MES 301 Wind Tunnel

ESP32-WROOM-32 firmware and a SPIFFS-hosted dashboard for two ESP-10 load
cells. Each load cell uses a separate instrumentation amplifier; the lift
amplifier output is read single-ended on ADS1115 A3 and the drag output on A0.
Both amplifier outputs are referenced to common ground. Verify each installed
amplifier's model, gain, and zero-load output offset against the hardware.

For the circuit overview, development history, setbacks, and verification
status, see [PROJECT_SUMMARY.md](./PROJECT_SUMMARY.md).

> Local edit test: this note was added directly in the VS Code checkout.

## Files and settings

- `src/main.cpp` calls the input, processing, and server modules.
- `src/ESP10_Inputs.cpp` uses Adafruit_ADS1X15 and asynchronous conversion
  polling with a timeout.
- `src/Calculations.cpp` filters each input independently.
- `src/WebServer.cpp` provides the Wi-Fi, SPIFFS, JSON, test-control,
  team/calibration persistence, and CSV endpoints.
- `src/WindTunnelControl.cpp` estimates fan RPM from the supplied speed/RPM
  measurements, fits the speed/voltage data, and controls the DFR0971 GP8403 DAC on its
  separate I2C bus.
- `data/index.html` is the dashboard uploaded to SPIFFS.
- `include/Config.h` holds hardware, sampling, calibration, speed-range, and
  stabilization settings.
- `include/AmplifierCalibration.h` defines amplifier divider and sweep
  settings; measured amplifier curves are stored in SPIFFS.

Create `include/WiFiSecrets.h` locally (it is ignored by Git):

```cpp
#pragma once
#define WIFI_SSID "your-wifi-name"
#define WIFI_PASSWORD "your-wifi-password"
```

Without this local file, the firmware still builds and starts the web server,
but does not connect to Wi-Fi.

The default ADC configuration is address `0x48`, SDA 21, SCL 22, gain
`GAIN_EIGHT` (±0.512 V full-scale setting, 8x gain), single-ended lift input A3, and
single-ended drag input A0. The configured 10 V load-cell excitation is an
external bridge supply; it is not measured by the ADS1115 and must never be
connected to an ADS1115 or ESP32 input. The CSV records this configured
excitation value as setup metadata, not as a measured voltage.

**Check analog voltage compatibility before connecting amplifier outputs.**
Although `GAIN_EIGHT` selects a ±0.512 V conversion range, it does not change
the ADS1115's supply or input-pin limits. The ADS1115 is powered from 3.3 V, so
verify that each amplifier's output stays within both the selected conversion
range and the device input limits; readings above 0.512 V will saturate at
this gain. Confirm output and common-mode voltage with a meter before
connection. The amplifier supply rails, gain, and reference also need to be
verified against the actual hardware.

Create teams in the dashboard; team names and the selected team are saved in
SPIFFS (`/station.json`) and survive restart or power loss. Calibration is
stored independently for each team and test object. The Calibration page
supports two methods:

- **Standard:** Enter the ADS1115 amplifier-output voltage measured at each
  known load. A single curve converts system output voltage directly to force.
  Existing saved calibration data remains in this mode.
- **Load cell + amplifier curves:** Enter the load-cell voltage measured
  before amplification at each known load in millivolts (mV). The saved
  lift/drag amplifier curves map amplifier input voltage to ADC output
  voltage; measurement reverses that mapping first, then applies the
  team/object load-cell curve to calculate force. Pre-amplifier calibration
  values are stored internally as volts; the calibration table and its CSV
  export display them as millivolts.

Select a team and object, then choose **Both lift and drag**, **Lift only**, or
**Drag only**. Enter 2–51 points per selected channel, with varying voltages
and weights that span zero. The channels can use different weights, but share
the object's calibration method. Saving a single channel preserves the other
channel's saved calibration. Objects are independent by default; **Sync Saved
Calibration to Other Object** explicitly copies the current object's saved
calibration to the other object for the same team, replacing the destination.
The firmware fits a separate linear least-squares curve for each sensor. The
load-cell curve is evaluated beyond
its measured voltage points instead of imposing a runtime range cutoff.
Amplifier curves are acquired from the Internal Testing >
Amplifier Calibration tab. With the H-6910 and tunnel hardware disconnected,
the sweep commands 0–10 V from the DAC in 1 V steps, waits two seconds at each
point, then averages two seconds of distinct valid ADS1115 lift/drag readings.
Each point requires at least five valid paired readings. The sweep attempts to
return the DAC to 0 V on completion, cancellation, or error, reports cleanup
failures, and only applies a complete valid sweep. No DAC output calibration
curve is applied: the divider input is calculated from the commanded DAC
voltage using the 266.85 kΩ / 0.9852 kΩ divider, and the averaged ADS1115
voltage is stored as the measured amplifier output. Both channels must produce
a positive linear fit. Calibration is saved
separately in SPIFFS as `/amplifier_calibration.json` and is used by cascaded
force conversion after restart. Filesystem uploads can erase SPIFFS
calibration data, so preserve it before using `uploadfs`. The firmware fits a
line to the amplifier input/output voltage points, then inverts its slope and
offset against the live ADS1115 output to recover the input voltage. After a
valid amplifier sweep, the Amplifier Calibration tab allows a signed
millivolt offset to be saved; it is added to the inferred input voltage for
both channels and to cascaded force calculations. The offset accepts decimal
values without a fixed UI step because it is a software correction, not a DAC
command.
Starting a test requires valid amplifier curves for both channels. If they
are missing or cannot be checked, the dashboard opens Internal Testing >
Amplifier Calibration and blocks the test until calibration is available.
The Real-Time Measurement page can display inferred amplifier input voltage
using the global amplifier calibration, without requiring a team or load-cell
calibration mode. Calibrated force still requires the selected team's
team/object calibration. Both display groups remain fully hidden until
**Additional information** is selected. The line extends beyond measured
amplifier outputs; extrapolated force is less reliable than interpolation, so
validate it with known loads.
Calibration only describes the data supplied by the operator; validate the
sensor, loads, and units physically. Existing team-only calibration records
are preserved under the default object, NACA 4424, and Standard mode because
the older storage format did not record an object association.
Calibration entry rows are added as each weight and both sensor voltages are
filled; weights must remain increasing and include zero. In Standard mode,
select a row and capture a one-second average of distinct live ADS1115 readings
to fill its lift and drag voltages. Cascaded mode uses manually entered
pre-amplifier load-cell voltages in millivolts (mV).
The Calibration page can also download the selected team's current
test-object calibration as a CSV file, or export/import a JSON backup of all
team and amplifier calibration data. The amplifier curves and offset are
stored once in the backup as global calibration, not under any team. Import
replaces matching team names, adds new names, preserves teams absent from the
file, and imports the global amplifier curves and offset.
Uploading a replacement SPIFFS filesystem image can erase locally stored
teams and calibration records; preserve those values before using `uploadfs`.

## Acquisition filtering and steady-state detection

The ADS1115 is configured for 128 conversions/second, and the
firmware no longer inserts a 20 ms pause between channel pairs. Because the
ADS1115 converts one mux input at a time, reading both lift and drag
sequentially shares that conversion budget, allowing about 64 samples/second
per channel before firmware and I2C overhead. Actual throughput should be
measured on the installed hardware.

Each channel uses a sliding 64-sample DFT low-pass reconstruction that keeps
DC and the first non-DC frequency bin, suppressing higher-frequency content
before calibration and test logging. At the nominal per-channel rate, this
bin is about 1 Hz; its effective cutoff depends on actual ADC throughput. The
user-configured test logging rate (up to 50 Hz) is separate from the ADC
conversion rate.

For each test speed, the firmware fills the configured moving-average window
with calibrated force samples. It then compares each sliding sub-window
average with the full-window average and requires every lift and drag
sub-average to remain within the configured absolute force tolerance for the
continuous hold duration. Each sub-window is one second and the full window
must be at least two seconds. The first full window that qualifies counts
toward the hold duration.
The tolerance is entered in the selected display unit (Newtons,
pounds-force, or grams-force) and converted to Newtons for firmware
evaluation. The moving-average window and hold duration are user-configurable.
After each speed change, the tunnel settling delay must expire before
steady-state checking or per-speed advancement can occur. The sweep advances
on steady state or when the configured time limit after settling expires; a
timeout does not claim stability. Select **Never** to disable automatic
timeouts. **Skip Current Increment** remains available in either mode.

The dashboard's **Real-Time Measurement** page streams live ADS1115 data over
a dedicated WebSocket while open and graphs raw lift/drag amplifier-output
voltages over a rolling 30-second window. When **Additional information** is
checked, inferred amplifier input is displayed using the universal amplifier
curves regardless of team selection or load-cell calibration mode. Calibrated
force uses the selected team's calibration for the selected test object and
shows force in grams-force (gf); it is unavailable when team calibration is
missing or the curve calculation is invalid. Both measurement groups are
entirely hidden when the checkbox is off. The Overview card has an independent
force-unit selector for grams-force, newtons, or pounds-force. These display
choices do not change calibration data or test calculations.
**Set Zero** averages five seconds of force calculated from the same filtered,
inferred amplifier-input voltages. It saves the negative average as the
display offset for each selected channel without changing the curves or CSV.
The **Run Test** page shows a trailing one-second average of calibrated force
for each enabled channel, whether or not that channel is currently steady.
Lift and drag steady-state calculations are independent; an unchecked channel
is excluded from force and stability calculations and its sample fields are
blank in the CSV. The steady-state display retains the most recently achieved
value while the channel is waiting to stabilize at a new speed. Run Test also
shows the current windspeed, progress, and the outcome of each finished
increment, with the steady lift and drag values when available.
The test CSV uses one header. Filter `record_type` for **Setup**, **Increment**
(steady, timed out, or skipped), or **Sample**. Test setup and run status
appear once in the Setup row, even if no samples were logged. Sample rows include elapsed
time, commanded speed (not measured airflow), raw and filtered ADC readings,
and calibrated force in newtons. Increment rows contain the steady-state
forces when available. Unavailable values are blank.
The dashboard downloads samples in small batches and assembles one CSV in
the browser, so the ESP32 does not have to send the entire log in one request.
`run_status` distinguishes running, stopped, and completed tests;
`sample_buffer_truncated` flags when data exceeded the in-memory log limit.
The limit depends on available
ESP32 memory; if reached, CSV logging stops but the sweep and live steady-state
measurements continue. Starting another test before
downloading the previous test's CSV prompts for confirmation because starting
the new run replaces its in-memory data.
Test Setup defaults to 21–36 mph in 5 mph steps (21, 26, 31, and 36 mph), a
120-second wait limit per speed, a 5-second tunnel settling delay, a 5-second
moving-average window, and a 10-second steady-state hold. The wait-limit menu
also offers **Never**, which waits for steady state without a time-based
advance. A limit of zero in the exported CSV means Never. The logging
sample-rate input is independent of real-time display polling.

## Wind-tunnel control and DFR0971 DAC

The dashboard accepts non-negative start and end speeds and positive
increments. The test sweep is limited to 40 increments, and every requested
speed must produce a voltage within the DAC's 0–10 V range. The default sweep
remains 21–36 mph. Estimated fan RPM is calculated separately from the
measured airspeed/RPM data and is unavailable outside that data range.
Each speed first waits for the configured tunnel settling delay, then is held
until steady state is reached or its configured wait limit expires. The final
speed is held for the same condition. With a finite limit, the total configured
sweep duration is limited to one hour; selecting Never removes the time-based
advance on timeout and may leave the test waiting indefinitely. Start Test
runs the sweep; Skip Current Increment advances to the next configured
speed (or completes the sweep at the final speed), and End Test stops it.
The firmware checks every requested increment against the DAC output range
before commanding the first speed.
Wind-tunnel hardware control is enabled in `Config.h`. The operator confirmed
the tunnel's 0–10 V command range, 0 V off state, and manual operation up to
9.10 V. Startup and Stop command 0 V; a test start sends the regression voltage
for its first speed, and each increment commands its corresponding voltage.
The DAC output is not measured by the ESP32; use a multimeter to verify the
physical output.
Displayed windspeed is estimated using the tunnel's calibrated
windspeed-to-fan-speed interpolation (reported fit `R² = 1`); it is not a
physical windspeed reading.

The DAC's speed-to-voltage command uses a least-squares line fitted to the
supplied workbook's `Airspeed (mph)` and `Estimated Voltage Control (V)` data
in `include/DacCalibration.h` (slope 0.22738437 V/mph, intercept
-0.00063891 V, `R² = 0.99999981`). The fit is extrapolated, but requests are
rejected if they would require a command outside 0–10 V; boundary rounding is
clamped so the DAC command never exceeds 10 V. The separate RPM measurements
remain available only as an estimate within their measured range. For example,
30 mph calculates to approximately 6.82 V.
No DAC output calibration table is applied; tunnel and bench commands are
sent directly to the DAC in millivolts. The DAC Test field accepts a VOUT0
command in mV. The ESP32 has no analog output readback, so meter verification
is still required.
`TunnelStabilizationPeriodMs` is in `include/Config.h`. The stabilization
timer is not evidence that the tunnel reached the requested speed.

The DAC is the **DFRobot DFR0971 (GP8403)**, a 12-bit, 0–10 V I2C DAC. The
official `DFRobot_GP8403` library is included through PlatformIO and accepts a
custom `TwoWire` pointer. The ADS1115 (`0x48`) and DFR0997 display (`0x2C`)
share the existing `Wire` bus on GPIO21/GPIO22; connect their SDA and SCL
signals in parallel to those pins. The DAC stays on its separate `TwoWire(1)`
bus on GPIO26/GPIO27 (SDA/SCL), address `0x5F`. All three addresses are
distinct. The DFRobot
library defaults to `0x58`, so use `0x5F` only if the module's address has
been configured to match. The driver accepts voltage in millivolts and maps
that to the DAC's 12-bit command; the firmware never calls the library's
nonvolatile `store()` method.

The DFR0997 2-inch IPS display uses DFRobot's official `DFRobot_LcdDisplay`
library on the ADS1115 bus: display D/SDA to GPIO21 and C/SCL to GPIO22,
address `0x2C`. After a 1-second startup delay, the display shows only the
ESP32 IP address and connected Wi-Fi network. The IP uses the library's
largest documented text size (24 px); labels and network name use 12 px.
Before Wi-Fi connects, it shows `0.0.0.0` and `Not connected`.
The firmware rewrites the IP and network labels every five seconds to keep
the display current. The installed display library exposes no explicit
backlight-wake control; periodic redraw is best-effort, so verify that the
physical display remains lit during a long run.
At startup the firmware scans GPIO21/GPIO22, prefers the DFR0997 default
address `0x2C`, and uses another responding address only when it is the sole
non-ADS1115 device found. The serial monitor reports every responding address
and the selected display address.

For the DAC, connect digital `SDA` and `SCL`, `+`/VCC, and `-`/GND to the
GPIO26/GPIO27 bus, a regulated supply supported by the DAC board and ESP32
power budget, and common ground.
The DFRobot example powers it at 3.3 V; confirm the DAC board's power demand
and your ESP32 board's available 3.3 V current first. Never connect VOUT0 or
VOUT1 to an ESP32 GPIO or the ADS1115.

DFRobot's DFR0997 I2C example powers the display `+` pin from 5 V and connects
`-` to common ground. Before wiring either module, confirm its I2C signal
levels are safe for 3.3 V ESP32 GPIOs; use a suitable bidirectional level
shifter if SDA or SCL pull-ups rise to 5 V. Do not connect 5 V to ESP32 GPIOs.
See the [system wiring diagram](./wiring-diagram.svg) for the current pin map,
shared buses, power notes, single-ended sensor inputs, and DAC safety boundary.

The operator reports the DAC-to-tunnel connection and 0 V stop state have been
verified. The DAC's analog VOUT0 controls the H-6910; the ESP32 cannot read
back its voltage. A multimeter is required to verify the physical output.

### Isolated DAC bench test

1. Leave the H-6910 disconnected from both DAC output channels.
2. Verify the ADS1115/display GPIO21/22 bus, DAC GPIO26/27 bus, and their
   power/ground wiring. For isolated bench testing only, disconnect VOUT0 from
   the H-6910.
3. Build and upload the firmware. The DAC bus waits 500 ms before
   initialization to let its external supply stabilize. Startup only
   initializes and configures the DAC; it does not automatically command a
   test voltage.
4. Request `GET /api/i2c/scan` and verify the ADS1115 at `0x48` and DFR0997
   at `0x2C` on GPIO21/22, and the DFR0971 at `0x5F` on GPIO26/27.
5. Send `POST /api/tunnel/bench-output` with a JSON body such as
   `{"voltage":5}`. Measure VOUT0 relative to DAC GND with a multimeter; the
   GP8403 DAC has no analog output readback.
6. Send `POST /api/tunnel/bench-stop` and verify the output is 0 V with the
   meter. Keep the H-6910 disconnected during bench testing.

The dashboard's **Internal Testing** checkbox reveals the **DAC Test** and
**Amplifier Calibration** tabs. DAC commands directly set VOUT0 within its
0–10 V range and are not disabled by the tunnel-control configuration. The
amplifier calibration sweep requires its three wiring-confirmation checkboxes.
ADS1115 real-time readings are read-only and do not inject or override sensor readings.

Team API: `GET /api/teams`, `POST /api/teams` with `{"name":"Team name"}`,
and `POST /api/team/select` with `{"name":"Team name"}`. Calibration status is
available from `GET /api/calibration`; save a calibration with an `object`, a
`mode` (`standard` or `cascaded`), and a `points` array of
`{weightGrams,liftVolts,dragVolts}` values.

Tunnel API: `POST /api/tunnel/set-speed` with
`{"targetSpeedMph":30}`, `POST /api/tunnel/start`, `POST /api/tunnel/stop`,
`GET /api/tunnel/status`, `POST /api/tunnel/bench-output`, and
`POST /api/tunnel/bench-stop`.
`POST /api/tunnel/bench-output` with `{"voltage":5}` (any 0–10 V value) and
`POST /api/tunnel/bench-stop`. Status distinguishes calculated voltage,
commanded voltage, and voltage measurement verification. Commanding the DAC
does not verify its physical output.
The Real-Time Measurement page opens a separate WebSocket at
`/api/inputs/ws` after the page has fully loaded and only while that tab is
active; it streams ADS1115 readings at 10 Hz without HTTP polling. The
`/api/inputs/raw` HTTP endpoint remains available for diagnostics but is not
used by the dashboard. `GET /api/i2c/scan` scans addresses `0x03`–`0x77` on
the ADS1115/display bus and separate DAC bus.

## Build, upload, and run

In the PlatformIO terminal, from this project directory:

```text
pio run
pio run -t upload
pio run -t uploadfs
pio device monitor
```

Upload the filesystem after changing `data/index.html`. The serial monitor
runs at 115200 baud. With Wi-Fi credentials configured, open the printed ESP32
IP address in a browser. Use **Start Test** and **Stop Test** from the shared header on any dashboard
page. Test settings are applied when the test starts. Live measurements are
pushed over a persistent WebSocket connection. The ESP32 batches up to ten
samples or 250 ms of readings into each message, whichever comes first, and
the dashboard redraws the graph once per batch. If a client cannot accept a
batch, it is discarded rather than queued behind stale measurements. The
measurements graph shows calibrated force in the selected display units and stays
visible until another test is started. CSV contains samples collected during
the current or most recently completed test.

API: `GET /`, `GET /api/status`, WebSocket `/api/ws`, `POST /api/start`,
`POST /api/stop`, `GET /api/calibration`, `POST /api/calibration`,
`GET /api/export.csv`, plus the team and tunnel endpoints listed above.

## Software verification

- PlatformIO firmware build: passed.
- PlatformIO SPIFFS filesystem build: passed.
- Workbook speed-to-voltage regression: slope 0.22738437 V/mph,
  intercept -0.00063891 V, `R² = 0.99999981`. Regression outputs are bounded
  to 0–10 V, with out-of-range speeds rejected.
- Firmware and filesystem builds passed. Physical DAC voltage is not readable
  by the ESP32; the operator reports prior tunnel operation through 9.10 V.
  Verify commanded output with a multimeter during testing.
