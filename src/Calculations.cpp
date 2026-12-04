#include "Calculations.h"

#include <Arduino.h>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

#include "Config.h"

namespace {
constexpr float Pi = 3.14159265358979323846f;
constexpr uint8_t DftBinCount = Config::DftRetainedFrequencyBins + 1;
float dftCosines[DftBinCount] = {};
float dftSines[DftBinCount] = {};

struct DftLowPass {
  float values[Config::DftWindowSamples] = {};
  float real[DftBinCount] = {};
  float imaginary[DftBinCount] = {};
  uint8_t next = 0;
  uint8_t count = 0;
  float sum = 0.0f;

  float add(float value) {
    const float oldest = count == Config::DftWindowSamples ? values[next] : 0.0f;
    if (count < Config::DftWindowSamples) {
      ++count;
    } else {
      sum -= oldest;
    }
    values[next] = value;
    sum += value;
    next = (next + 1) % Config::DftWindowSamples;

    const float difference = value - oldest;
    for (uint8_t bin = 0; bin < DftBinCount; ++bin) {
      const float previousReal = real[bin];
      real[bin] = previousReal * dftCosines[bin] +
                  imaginary[bin] * dftSines[bin] + difference;
      imaginary[bin] = imaginary[bin] * dftCosines[bin] -
                       previousReal * dftSines[bin];
    }

    if (count < Config::DftWindowSamples) return sum / count;
    float filtered = real[0];
    for (uint8_t bin = 1; bin < DftBinCount; ++bin) {
      filtered += 2.0f * real[bin];
    }
    return filtered / Config::DftWindowSamples;
  }
};

DftLowPass liftRawFilter;
DftLowPass dragRawFilter;
DftLowPass liftVoltsFilter;
DftLowPass dragVoltsFilter;
MeasurementValues measurements = {};
portMUX_TYPE measurementMux = portMUX_INITIALIZER_UNLOCKED;
bool calibrationLoaded = false;
uint32_t lastInputSequence = 0;
}  // namespace

void initializeMeasurements() {
  for (uint8_t bin = 0; bin < DftBinCount; ++bin) {
    const float angle =
        2.0f * Pi * bin / Config::DftWindowSamples;
    dftCosines[bin] = cosf(angle);
    dftSines[bin] = sinf(angle);
  }

  calibrationLoaded =
      Config::CalibrationConfigured &&
      isfinite(Config::LiftTareCounts) && isfinite(Config::DragTareCounts) &&
      isfinite(Config::LiftNewtonsPerCount) &&
      isfinite(Config::DragNewtonsPerCount) &&
      Config::LiftNewtonsPerCount != 0.0f &&
      Config::DragNewtonsPerCount != 0.0f;

  measurements.calibrationLoaded = calibrationLoaded;
  if (Config::CalibrationConfigured && !calibrationLoaded) {
    Serial.println("Calibration configuration is invalid; force is unavailable.");
  }
}

void updateMeasurements() {
  if (!isAdsConnected()) {
    liftRawFilter = DftLowPass{};
    dragRawFilter = DftLowPass{};
    liftVoltsFilter = DftLowPass{};
    dragVoltsFilter = DftLowPass{};
    portENTER_CRITICAL(&measurementMux);
    measurements.hasSample = false;
    portEXIT_CRITICAL(&measurementMux);
    return;
  }

  const LoadCellReadings input = getLoadCellReadings();
  if (input.sequence == lastInputSequence || !input.lift.valid ||
      !input.drag.valid) {
    return;
  }
  lastInputSequence = input.sequence;

  MeasurementValues next = {};
  next.liftAdcRaw = input.lift.raw;
  next.dragAdcRaw = input.drag.raw;
  next.liftAdcVolts = input.lift.volts;
  next.dragAdcVolts = input.drag.volts;
  next.liftRaw = liftRawFilter.add(input.lift.raw);
  next.dragRaw = dragRawFilter.add(input.drag.raw);
  next.liftVolts = liftVoltsFilter.add(input.lift.volts);
  next.dragVolts = dragVoltsFilter.add(input.drag.volts);
  next.hasSample = true;
  next.sequence = input.sequence;
  next.sampledAtMs = millis();
  next.calibrationLoaded = calibrationLoaded;
  if (calibrationLoaded) {
    next.liftNewtons =
        (next.liftRaw - Config::LiftTareCounts) * Config::LiftNewtonsPerCount;
    next.dragNewtons =
        (next.dragRaw - Config::DragTareCounts) * Config::DragNewtonsPerCount;
  }

  portENTER_CRITICAL(&measurementMux);
  measurements = next;
  portEXIT_CRITICAL(&measurementMux);
}

MeasurementValues getMeasurementValues() {
  MeasurementValues copy;
  portENTER_CRITICAL(&measurementMux);
  copy = measurements;
  portEXIT_CRITICAL(&measurementMux);
  return copy;
}

bool isCalibrationLoaded() { return calibrationLoaded; }
