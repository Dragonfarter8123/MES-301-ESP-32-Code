# MES 301 Wind Tunnel

ESP32-WROOM-32 firmware and a SPIFFS-hosted dashboard for two ESP-10 load
cells. Each load cell uses a separate instrumentation amplifier; the lift
amplifier output is read single-ended on ADS1115 A3 and the drag output on A0.
Both amplifier outputs are referenced to common ground. Verify each installed
amplifier's model, gain, and zero-load output offset against the hardware.

For the circuit overview, development history, setbacks, and verification
status, see [PROJECT_SUMMARY.md](./PROJECT_SUMMARY.md).

## Files and settings

- `src/main.cpp` calls the input, processing, and server modules.
- `src/ESP10_Inputs.cpp` uses Adafruit_ADS1X15 and asynchronous conversion
  polling with a timeout.
- `src/Calculations.cpp` filters each input independently.
- `src/WebServer.cpp` provides the Wi-Fi, SPIFFS, JSON, test-control,
  team/calibration persistence, and CSV endpoints.
- `src/WindTunnelControl.cpp` interpolates the supplied speed/RPM and
  RPM/voltage measurements and controls the DFR0971 GP8403 DAC on its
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

Select a team and object, then enter a known weight range that brackets zero.
Voltages must be strictly monotonic for each sensor. With three or more
load-cell points, the firmware fits a monotonic quadratic least-squares curve;
with two points, or when a quadratic fit would reverse direction, it uses a
linear least-squares fit. It estimates the zero-load voltage and balances the
force output before converting grams to Newtons. The load-cell curve is
evaluated beyond its measured voltage points instead of imposing a runtime
range cutoff. Amplifier curves are acquired from the Internal Testing >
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

The ADS1115 is configured for its 860 samples/second conversion rate, and the
firmware no longer inserts a 20 ms pause between channel pairs. Because the
ADS1115 converts one mux input at a time, reading both lift and drag
sequentially shares that conversion budget (about 430 conversions/second per
channel at the chip's nominal maximum, before firmware and I2C overhead).
Actual throughput should be measured on the installed hardware.

Each channel uses a sliding 64-sample DFT low-pass reconstruction that keeps
DC and the first non-DC frequency bin, suppressing higher-frequency content
before calibration and test logging. With two channels this bin is about
6.7 Hz at the nominal per-channel rate; its effective cutoff depends on
actual ADC throughput. The user-configured test logging rate (up to 50 Hz)
is separate from the ADC conversion rate.

For each test speed, the firmware fills the configured moving-average window
with calibrated force samples. It then compares each sliding sub-window
average with the full-window average and requires every lift and drag
sub-average to remain within the configured absolute force tolerance for the
continuous hold duration. The sub-window defaults to one second; if the full
window is one second or less, the sub-window is one-fifth of the full window.
The tolerance is entered in the selected display unit (Newtons,
pounds-force, or grams-force) and converted to Newtons for firmware
evaluation. The moving-average window and hold duration are user-configurable.
After each speed change, the tunnel settling delay must expire before
steady-state checking or per-speed advancement can occur. The sweep advances
on steady state or when the configured time limit at that speed expires; a
timeout does not claim stability. Select **Never** to wait indefinitely at a
speed until the steady-state condition is met.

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
The **Run Test** page shows calibrated force on each live sample, regardless
of whether the test is currently steady. It replaces the filtered ADC counts
and amplifier-output display with inferred amplifier-input voltage and charts
that inferred voltage over time. The separate steady-state value is populated
only after the stability condition is met. Run Test also shows the current
windspeed and increment progress, with a control to skip the current speed
increment.
Test CSV downloads use one header and one row per sample. Each row repeats
test setup values—including the selected calibration mode—and includes raw
and filtered ADC counts, raw and filtered amplifier-output voltages,
calibrated lift/drag force in Newtons (blank when calibration is unavailable),
display units, configured excitation, channels, and commanded speed setpoint.
The CSV has columns, not multiple worksheets, and does not claim a measured
airflow speed.
`run_complete` and `sample_buffer_truncated` flag an in-progress export or
data exceeding the in-memory sample limit. Starting another test before
downloading the previous test's CSV prompts for confirmation because starting
the new run replaces its in-memory data.
Test Setup defaults to 21–36 mph in 5 mph steps (21, 26, 31, and 36 mph), a
120-second wait limit per speed, a 5-second tunnel settling delay, a 5-second
moving-average window, and a 10-second steady-state hold. The wait-limit menu
also offers **Never**, which waits for steady state without a time-based
advance. A limit of zero in the exported CSV means Never. The logging
sample-rate input is independent of real-time display polling.

## Wind-tunnel control and DFR0971 DAC

The dashboard accepts typed start speeds from 4–40 mph, end speeds from
20–40 mph, and an increment in 0.5 mph steps. Start speeds below the first
workbook airspeed point use linear extrapolation from the first two
speed-to-voltage pairs, down to 4 mph. Estimated fan RPM is calculated
separately from the airspeed/RPM data.
Each speed first waits for the configured tunnel settling delay, then is held
until steady state is reached or its configured wait limit expires. The final
speed is held for the same condition. With a finite limit, the total configured
sweep duration is limited to one hour; selecting Never removes the time-based
advance and may leave the test waiting indefinitely. Start Test runs the
sweep; Skip Current Increment advances to the next configured speed, and Stop
Test stops it.
Wind-tunnel hardware control is
disabled by default:
`TunnelHardwareControlEnabled`, `TunnelSafetyPrerequisitesVerified`, and
`TunnelSafeStopVerified` are false. On the `dac-bench-test` branch,
`DacBenchTestEnabled` is true to expose the isolated bench controls. Startup
only initializes the DAC; a voltage is sent only after an explicit dashboard
command. Physical wind-tunnel control remains unavailable.
Displayed windspeed is estimated using the tunnel's calibrated
windspeed-to-fan-speed interpolation (reported fit `R² = 1`). In simulation
mode this is the requested calibrated setpoint, not a physical output reading.

The DAC's speed-to-voltage interpolation uses the supplied workbook's
`Airspeed (mph)` and `Estimated Voltage Control (V)` data, stored in
`include/DacCalibration.h`. The separate RPM-to-voltage measurements are also
kept there; estimated fan RPM continues to use the airspeed/RPM data. Speeds
below the first workbook point are extrapolated from its first two
speed-to-voltage points down to the configured 4 mph minimum. The last
workbook point is 39.98 mph, so 40 mph remains unavailable pending additional
measurements. For example, 30 mph calculates to approximately 6.82 V.
No DAC output calibration table is applied; tunnel and bench commands are
sent directly to the DAC in millivolts. The DAC Test field accepts a VOUT0
command in mV. The ESP32 has no analog output readback, so meter verification
is still required.
`MinTunnelSpeedMph`, `MinTunnelEndSpeedMph`, `MaxTunnelSpeedMph`,
`TunnelSpeedStepMph`, and
`TunnelStabilizationPeriodMs` are in `include/Config.h`. The stabilization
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

Keep the DAC's analog VOUT0 disconnected from the H-6910 until the tunnel's
analog input range, polarity, common reference, enable circuit, and safe-stop
behavior have been confirmed from its documentation and independently
tested. A 0 V DAC command is **not** treated as a verified fan stop. Physical
control is blocked unless the hardware enable, safety prerequisites, and
verified safe-stop configuration are all explicitly enabled in `Config.h`.
The hardware emergency stop must remain independent of the ESP32.

### Isolated DAC bench test

1. Leave the H-6910 disconnected from both DAC output channels.
2. Verify the ADS1115/display GPIO21/22 bus, DAC GPIO26/27 bus, and their
   power/ground wiring. On the
   `dac-bench-test` branch,
   `DacBenchTestEnabled` is already `true`; keep
   `TunnelHardwareControlEnabled = false`.
3. Build and upload the firmware. The DAC bus waits 500 ms before
   initialization to let its external supply stabilize. Startup only
   initializes and configures the DAC; it does not automatically command a
   test voltage.
4. Request `GET /api/i2c/scan` and verify the ADS1115 at `0x48` and DFR0997
   at `0x2C` on GPIO21/22, and the DFR0971 at `0x5F` on GPIO26/27.
5. With bench mode enabled, send `POST /api/tunnel/bench-output` with a JSON
   body such as `{"voltage":5}`. Measure VOUT0 relative to DAC GND with a
   multimeter; the GP8403 DAC has no analog output readback.
6. Send `POST /api/tunnel/bench-stop` and verify the output is 0 V with the
   meter. Keep the H-6910 disconnected; this is not a certified safe-stop.
7. Set `DacBenchTestEnabled = false` after bench testing.

The dashboard's **Internal Testing** checkbox in the header reveals a
**DAC Test** tab when selected. It supports explicit 0–10 V VOUT0 commands and
a return-to-zero/stop action. DAC bench API routes remain gated by
configuration.
ADS1115 real-time readings are read-only and do not inject or override sensor readings.
Bench controls are available only when `DacBenchTestEnabled` is true and
`TunnelHardwareControlEnabled` is false. Bench commands cannot be used
concurrently with hardware tunnel mode, and a normal tunnel test is blocked
until bench mode is returned to 0 V and stopped.

Team API: `GET /api/teams`, `POST /api/teams` with `{"name":"Team name"}`,
and `POST /api/team/select` with `{"name":"Team name"}`. Calibration status is
available from `GET /api/calibration`; save a calibration with an `object`, a
`mode` (`standard` or `cascaded`), and a `points` array of
`{weightGrams,liftVolts,dragVolts}` values.

Tunnel API: `POST /api/tunnel/set-speed` with
`{"targetSpeedMph":30}`, `POST /api/tunnel/start`, `POST /api/tunnel/stop`,
`GET /api/tunnel/status`, and the config-gated bench routes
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
measurements graph shows filtered output voltage in millivolts and stays
visible until another test is started. CSV contains samples collected during
the current or most recently completed test.

API: `GET /`, `GET /api/status`, WebSocket `/api/ws`, `POST /api/start`,
`POST /api/stop`, `GET /api/calibration`, `POST /api/calibration`,
`GET /api/export.csv`, plus the team and tunnel endpoints listed above.

## Software verification

- PlatformIO firmware build: passed.
- PlatformIO SPIFFS filesystem build: passed.
- Workbook speed-to-voltage interpolation: 25, 30, and 35 mph are within the
  supplied measurements; 20 mph uses a small low-end extrapolation. The
  workbook ends at 39.98 mph, so 40 mph remains unavailable.
- DFR0971 output voltage, DAC wiring, H-6910 operation, and steady-state
  behavior require physical hardware verification; none were tested.
  Wind-tunnel hardware control remains disabled; isolated DAC bench mode is
  enabled but requires an explicit dashboard command.
