# MES 301 Circuit and Development Summary

## Short project summary

The MES 301 wind-tunnel station uses an ESP32 to read two ESP-10 load cells
through separate instrumentation amplifiers and an ADS1115 analog-to-digital
converter. The lift amplifier output is read single-ended on ADS1115 A3 and
the drag amplifier output on A0, both relative to shared ground. The ESP32
hosts a browser dashboard for live readings, load-cell calibration, test
sweeps, and CSV export. A separate DFRobot DFR0971 DAC can be bench-tested,
but the tunnel controller is intentionally disconnected and automatic fan
control is disabled.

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
  wiring. The ADS1115's selected ±4.096 V conversion range does not make its
  input pins safe above their supply rails.

See the [system wiring diagram](./wiring-diagram.svg) for the visual pin map
and safety notes.

## What the software does

The ESP32 reads the ADS1115 channels sequentially, converts counts to volts,
and filters each channel before test logging. The dashboard can show live
amplifier-output voltage and ADC counts over a WebSocket, plot a rolling
30-second trace, and show trailing five-second averages for inferred
amplifier-input voltage and calibrated force. Operators can capture a
ten-second average from distinct valid paired readings, including amplifier
output voltage, ADC counts, inferred amplifier-input voltage, and calibrated
force.

Operators can create teams and calibrate lift and drag against known weights
for either test object. Calibration is stored on the ESP32 in SPIFFS. During a
test, the dashboard records readings and calibrated force where available,
then exports CSV data including raw and filtered counts, amplifier output
voltages, test settings, and force values. Optional amplifier gain and
zero-load output offset settings add calculated load-cell differential input
voltage relative to zero load:

`(amplifier output voltage - zero-load output offset) / amplifier gain`

The calculation is left blank if either setting is unknown. It represents the
bridge signal change from its zero-load baseline, not an absolute voltage
from either bridge leg.

The calibration table begins with one entry and adds the next after its weight
and both voltage values are filled. In Standard mode, an operator can select an
entry and populate its voltages with a one-second average of distinct live
ADS1115 readings. Cascaded mode continues to accept the load-cell input
voltages measured before amplification.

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
steady-state criteria or when the per-speed timeout expires. A calibration is
needed for force-based steady-state detection.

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
- **Current `FINAL-CODE-ESP32` — V15:** The current branch has advanced beyond
  V12 through commits titled “V13 Fixed ads1115 bug,” “V14 updated UI and
  Fixed test issues,” and “V15 Works?”. V12 and the separate DAC V14 branch
  remain available; the current branch is not a destructive rewrite of them.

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
timing and optional amplifier-correction controls are collapsed to make the
normal setup shorter.

### Optional CSV input-delta settings remain separate

The CSV already recorded ADS1115 and amplifier-output values, but calculating
the load-cell signal delta before amplification with the optional CSV columns
requires each channel's scalar gain and zero-load output offset. These are
separate from the hardcoded curve calibration. Test Setup accepts the optional
settings rather than assuming them. The lift offset is prefilled at 1.0 V
based on the operator's report and should be verified with no load; drag gain
and offset must be measured/configured before those optional CSV values can be
calculated.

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

- Test sweeps are in **simulation mode**. `TunnelHardwareControlEnabled` is
  false, safety prerequisites are not marked verified, and the H-6910 must
  remain disconnected until its input range, polarity, common reference, and
  safe-stop behavior have been independently confirmed.
- Firmware and SPIFFS builds have succeeded. Browser checks exercised the new
  calibration tab, a simulated 11-point sweep and save, and cancellation with
  DAC-zero cleanup. Earlier checks also covered setup errors and live
  averaging with simulated readings.
- These software checks do not replace physical verification. Confirm the
  installed amplifier models, gain and zero-load offsets; check ADS1115 input
  voltages and A0/A3 channel behavior with a meter; calibrate using known
  weights; and verify the assembled system before relying on test results.

Current configuration and implementation details are in
[README.md](./README.md) and [Config.h](./include/Config.h).
