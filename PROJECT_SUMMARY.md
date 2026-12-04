# MES 301 Circuit and Development Summary

## Short project summary

The MES 301 wind-tunnel station uses an ESP32 to read two ESP-10 load cells
through separate instrumentation amplifiers and an ADS1115 analog-to-digital
converter. The lift amplifier output is read single-ended on ADS1115 A3 and
the drag amplifier output on A0, both relative to shared ground. The ESP32
hosts a browser dashboard for live readings, load-cell calibration, test
sweeps, and CSV export. A DFRobot DFR0971 DAC commands the tunnel controller
from the fitted speed-to-voltage curve; physical voltage is monitored externally.

## Circuit overview

- **Load cells:** Each bridge is excited by the configured external 10 V
  supply. This is bridge excitation only; it is not measured by the ADS1115
  and must never be connected to an ESP32 or ADS1115 input.
- **Amplifiers:** Each load cell feeds its own instrumentation amplifier.
  The project wiring drawing labels AD623 amplifiers; the operator later
  reported using an AD620 module with adjustable offset on drag. Confirm the
  actual model and settings on each installed board.
- **ADS1115:** Address `0x48`, powered from ESP32 3.3 V, I2C SDA on GPIO21 and
  SCL on GPIO22. Lift amplifier output goes to A3; drag amplifier output goes
  to A0. A1 and A2 are unused. The firmware reads these as separate
  single-ended channels relative to common ground.
- **Shared I2C bus:** The DFR0997 display (address `0x2C`) shares GPIO21/22
  with the ADS1115. Confirm that I2C pull-ups are safe for the ESP32's 3.3 V
  GPIOs.
- **DAC:** The DFR0971 GP8403 DAC uses a separate I2C bus, SDA GPIO26 and SCL
  GPIO27, at configured address `0x5F`, output channel 0. Its analog output
  is not measured by the ESP32.
- **Ground and safety:** ESP32, ADS1115, display, amplifier, and DAC grounds
  must be connected as required by their modules and share the signal
  reference. Check all actual module pin labels and voltage limits before
  wiring. The ADS1115 uses its ±0.512 V full-scale range (8x gain); readings
  above this range saturate, and input pins must remain within device limits.

See the [system wiring diagram](./wiring-diagram.svg) for the visual pin map
and safety notes.

## What the software does

The ESP32 reads the ADS1115 channels sequentially, converts counts to volts,
and filters each channel before test logging. The dashboard can show live
amplifier-output voltage and ADC counts over a WebSocket, plot a rolling
30-second trace, and show trailing five-second averages for inferred
amplifier-input voltage and calibrated force.

Operators can create teams and calibrate lift and drag against known weights
for either test object. Calibration is stored on the ESP32 in SPIFFS. During a
test, the dashboard records readings and calibrated force where available,
then exports CSV data including raw and filtered counts, amplifier output
voltages, test settings, and force values. Calibration can be exported to or
imported from a client-side JSON backup. Import overwrites matching team names
while retaining teams absent from the file.

The calibration table begins with one entry and adds the next after its weight
and both voltage values are filled. In Standard mode, an operator can select an
entry and populate its voltages with a one-second average of distinct live
ADS1115 readings. Cascaded mode continues to accept the load-cell input
voltages measured before amplification in millivolts (mV) in the dashboard.
The firmware/API still store those values internally as volts.

Calibration now has two selectable methods per team and test object. Standard
mode uses one combined curve from ADS1115 amplifier-output voltage directly
to force. Cascaded mode stores the load-cell force-to-pre-amplifier-voltage
curve per team/object and uses the lift and drag amplifier calibration points
captured by the Internal Testing amplifier-calibration sweep. The sweep
commands 0–10 V from the DAC in 1 V steps through a 266.85 kΩ / 0.9852 kΩ
divider, waits 2 seconds to settle, and records a 2-second ADS1115 average for
each amplifier output. It stores the calculated divider input and measured
ADS1115 output in `/amplifier_calibration.json`; both channels are fit with
positive-slope linear least squares and reloaded at startup. At measurement
time, the firmware inverts those fits to recover the pre-amplifier load-cell
voltage before applying the team/object load-cell curve. Both curves
extrapolate beyond measured outputs; extrapolated readings are less reliable
and should be checked against known loads.

The default sweep is 21, 26, 31, and 36 mph. Each step waits for the configured
tunnel settling time, then advances when calibrated readings meet the
steady-state criteria or when the per-speed time limit expires. The limit can
be set to Never, which waits for steady state indefinitely. A calibration is
needed for force-based steady-state detection.

## Current software configuration and recent progress

The current working branch is `FINAL-CODE-ESP32` at V23 (commit
`377729a`). The dashboard and firmware continue to use per-team, per-object
calibration while preserving the original Standard calibration path.

- **Acquisition:** ADS1115 address `0x48` reads lift single-ended on A3 and
  drag single-ended on A0, using `GAIN_EIGHT` (±0.512 V conversion range) and
  a 128 SPS converter setting, allowing about 64 samples/second per channel
  before firmware and I2C overhead. Inputs are filtered with a 64-sample DFT
  retaining DC and the first frequency bin. Test logging is configurable up
  to 50 Hz.
- **Calibration:** Standard mode maps measured amplifier-output voltage to
  force. Cascaded mode first reverses the saved linear amplifier curve to
  infer the load-cell voltage, then applies the selected team's linear
  least-squares calibration. Load-cell calibration weights can be entered in
  any order; each sensor's fitted voltage-versus-weight line is inverted to
  estimate force, and calibration weights must span zero.
  Real-time force and inferred amplifier-input readings each use trailing
  five-second averages. Both groups are fully hidden until **Additional
  information** is selected. Inferred input uses global amplifier calibration
  and does not depend on team selection or load-cell calibration mode.
- **Amplifier calibration:** The Internal Testing tab requests explicit
  confirmation that tunnel hardware is disconnected, then commands DAC values
  from 0 to 10 V in 1 V steps. It settles for two seconds and averages
  distinct ADS1115 samples for two seconds at each point. Divider input and
  measured output points are saved to SPIFFS and fit as linear curves. A
  signed offset entered in millivolts is saved with the curves and applied
  after inverse conversion for both channels and cascaded force calculations.
  Test startup checks for both amplifier curves and opens the Internal Testing
  amplifier-calibration page if either is missing.
- **Calibration backup:** Operators can download all team and amplifier
  calibration data as a client-side JSON file and import it later. Import
  validates the file, replaces teams with matching names, adds new teams,
  preserves teams not present in the file, and imports the global amplifier
  curves and offset separately from teams. Older files may omit the schema
  version, either object calibration, or either amplifier channel; missing
  calibration data is left blank. The version-1 backup schema supports up to
  20 teams and 51 points per object calibration. Import requests
  are buffered across HTTP body chunks and limited to 256 KiB. Back up
  calibration before uploading a new SPIFFS filesystem image, since that
  upload can erase the stored records.
- **DAC and tunnel safety:** The DAC test accepts direct millivolt commands;
  its range is 0–10,000 mV with 1 mV command steps. No DAC output calibration
  table or hardcoded amplifier curve is applied, and the ESP32 cannot read
  back the physical DAC output. Tunnel hardware control and its configuration
  flags are enabled. Startup and Stop command 0 V; test starts and increments
  command the fitted voltage for the requested speed. The operator reports
  the 0–10 V range and operation through 9.10 V have been verified. Commands
  use a least-squares fit to the existing workbook points (R² = 0.99999981)
  and are restricted to 0–10 V.
- **Test and export:** The default sweep is 21–36 mph in 5 mph steps, with a
  120-second per-speed limit, five-second tunnel settling delay, five-second
  moving-average window, and ten-second steady-state hold. CSV export contains
  32 columns for setup, ADC, amplifier-output, force, and completion data.
  The per-speed wait can instead be set to Never, which waits for steady state
  indefinitely; Run Test displays current windspeed and increment progress
  and can skip the current increment.
  Optional amplifier-correction settings and derived correction columns have
  been removed. Steady state compares every sliding force-average sub-window
  against the full moving average. The sub-window defaults to one second; for
  a full window of one second or less, it is one-fifth of that duration. The
  Run Test page continues to show live force before steady state and charts
  calibrated force (in the shared Overview/Test Setup unit selection) instead
  of ADC counts or inferred input voltage.

## Version history and branch decision

- **V12 — `Final-Code`:** The dashboard and firmware baseline used at the
  start of this review. The goal was to preserve its existing test and
  calibration behavior while checking its UI against the DAC-test work.
- **V13 — `dac-bench-test` upstream:** Added/contained the DAC bench-test
  work. The separate local `dac-bench-test` branch is at V14 and has diverged
  from that upstream V13 branch.
- **V14 — DAC-test development:** Compared with the V12 baseline, the local
  V14 branch changed the suggested/default sweep to 20–40 mph. Those endpoints
  are just outside the supplied measured airspeed points (20.54–39.98 mph),
  so the V12 21–36 mph sweep was retained as the safer default.
- **Current `FINAL-CODE-ESP32` — V23:** The current branch has advanced beyond
  V12 through later UI, calibration, acquisition, and DAC work. At the time
  this summary was updated, HEAD was `377729a`. V12 and the separate DAC V14
  branch remain available; the current branch is not a destructive rewrite of
  them.

The initial V12/V14 comparison found that the core firmware implementation
was already aligned; the differences being considered were mainly UI,
defaults, and documentation. Later work on the current branch made the
specific corrections and dashboard improvements described below.

## Setbacks and fixes

### ADS1115 A0/A3 readings appeared identical

The code printed the intended channel labels, but originally selected a
single-ended mux by adding the channel number to the A0 mux constant. ADS1115
mux values are separated by `0x1000`, so that arithmetic did not select A3;
both conversions effectively used A0. The fix uses the ADS1X15 library's
`MUX_BY_CHANNEL` mapping and checks that configured channel numbers are valid.
This fix is in the current branch.

An unplugged ADC input is floating and can show unstable or similar readings;
it is not expected to read a reliable zero. Verify channels with known,
safe signals and meter-check amplifier outputs before reconnecting hardware.

### Start Test appeared to do nothing

Start errors were written to a message located on the Test Setup page. When
Start Test was clicked from another page, errors such as a missing team or an
unavailable ADS1115 were therefore easy to miss. The UI now takes the operator
to Test Setup, displays the error, and focuses the invalid setting. Advanced
timing controls are collapsed to make the normal setup shorter.

### Calibration measurements come from different stages

A load cell may already have a force-to-voltage curve measured before its
amplifier, while this station's ADC sees the amplifier output. Calibration
now supports keeping those measurements separate from the amplifier transfer
curve, while retaining the original one-curve method for a calibration
performed on the complete system. The first implementation left cascaded
force output unavailable because amplifier data had not yet been supplied.
The former hardcoded amplifier points have been replaced with the divider-based
Internal Testing sweep documented above; it saves measured calibration data
separately from team/load-cell calibration.

## Current limits and verification status

- Tunnel hardware control is enabled. The ESP32 cannot verify physical DAC
voltage or actual windspeed; the operator reports 0 V is off and the tunnel
has been manually operated through 9.10 V. Use a multimeter to monitor DAC
output during a test.
- Firmware (`platformio run`) and SPIFFS (`platformio run -t buildfs`) builds
  pass. `git diff --check` passes. Browser checks with mocked API responses
  verified that real-time boxes are fully hidden until enabled, inferred
  voltage works without a selected team, and backups include universal
  amplifier curves and offset. The Never timeout submits zero, and skipping an
  increment updates speed/progress. CSV header and calibrated/uncalibrated
  row widths were checked at 32 columns each.
- Browser/API mocks do not validate ESP32 persistence, actual request behavior
  on the device, DAC voltage accuracy, ADS1115 readings, or load-cell force
  accuracy. Physical calibration and safety verification remain outstanding.
- These software checks do not replace physical verification. Confirm the
  installed amplifier models, gain and zero-load offsets; check ADS1115 input
  voltages and A0/A3 channel behavior with a meter; calibrate using known
  weights; and verify the assembled system before relying on test results.

Current configuration and implementation details are in
[README.md](./README.md) and [Config.h](./include/Config.h).
