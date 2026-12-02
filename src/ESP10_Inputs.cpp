#include "ESP10_Inputs.h"

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

#include "Config.h"

namespace {
Adafruit_ADS1115 ads;
LoadCellReadings readings = {{0, 0.0f, false}, {0, 0.0f, false}, 0};
bool adsConnected = false;
char adsError[96] = "ADS1115 has not been initialized";
portMUX_TYPE inputStatusMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE readingsMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t conversionStartedAt = 0;
uint32_t lastPairCompletedAt = 0;
uint32_t lastBeginAttemptAt = 0;
enum class ConversionState { WaitingToStart, WaitingForLift, WaitingForDrag };
ConversionState conversionState = ConversionState::WaitingToStart;

static_assert(Config::LiftSingleEndedChannel < 4,
              "Lift ADS1115 channel must be between A0 and A3");
static_assert(Config::DragSingleEndedChannel < 4,
              "Drag ADS1115 channel must be between A0 and A3");

void setAdsError(const char *message) {
  portENTER_CRITICAL(&inputStatusMux);
  strncpy(adsError, message, sizeof(adsError) - 1);
  adsError[sizeof(adsError) - 1] = '\0';
  portEXIT_CRITICAL(&inputStatusMux);
}

void setAdsConnected(bool connected) {
  portENTER_CRITICAL(&inputStatusMux);
  adsConnected = connected;
  portEXIT_CRITICAL(&inputStatusMux);
}

uint16_t liftMux() {
  return Config::UseSingleEndedInputs
             ? MUX_BY_CHANNEL[Config::LiftSingleEndedChannel]
             : ADS1X15_REG_CONFIG_MUX_DIFF_0_1;
}

uint16_t dragMux() {
  return Config::UseSingleEndedInputs
             ? MUX_BY_CHANNEL[Config::DragSingleEndedChannel]
             : ADS1X15_REG_CONFIG_MUX_DIFF_2_3;
}

void startConversion(uint16_t mux, ConversionState state) {
  ads.startADCReading(mux, false);
  conversionStartedAt = millis();
  conversionState = state;
}

void conversionTimedOut() {
  setAdsConnected(false);
  setAdsError("ADS1115 conversion timed out");
  portENTER_CRITICAL(&readingsMux);
  readings.lift.valid = false;
  readings.drag.valid = false;
  portEXIT_CRITICAL(&readingsMux);
  conversionState = ConversionState::WaitingToStart;
}
}  // namespace

bool initializeLoadCellInputs() {
  Wire.begin(Config::I2cSdaPin, Config::I2cSclPin);
  Wire.setClock(400000);
  lastBeginAttemptAt = millis();
  if (!ads.begin(Config::AdsAddress, &Wire)) {
    setAdsConnected(false);
    setAdsError("ADS1115 not detected at I2C address 0x48");
    Serial.println(getAdsError());
    return false;
  }

  ads.setGain(Config::AdsGain);
  ads.setDataRate(Config::AdsDataRate);
  setAdsConnected(true);
  setAdsError("");
  Serial.println("ADS1115 detected; gain full-scale setting is +/- 4.096 V.");
  if (Config::UseSingleEndedInputs) {
    Serial.printf("ADC inputs: single-ended lift A%u, drag A%u.\n",
                  static_cast<unsigned>(Config::LiftSingleEndedChannel),
                  static_cast<unsigned>(Config::DragSingleEndedChannel));
  } else {
    Serial.println("ADC inputs: differential lift A0-A1, drag A2-A3");
  }
  return true;
}

void updateLoadCellInputs() {
  if (!isAdsConnected()) {
    if (millis() - lastBeginAttemptAt >= 5000U) {
      initializeLoadCellInputs();
    }
    return;
  }

  const uint32_t now = millis();
  if (conversionState == ConversionState::WaitingToStart) {
    if (Config::InputSamplingIntervalMs == 0 ||
        now - lastPairCompletedAt >= Config::InputSamplingIntervalMs) {
      startConversion(liftMux(), ConversionState::WaitingForLift);
    }
    return;
  }

  if (ads.conversionComplete()) {
    const int16_t raw = ads.getLastConversionResults();
    if (conversionState == ConversionState::WaitingForLift) {
      portENTER_CRITICAL(&readingsMux);
      readings.lift = {raw, ads.computeVolts(raw), true};
      portEXIT_CRITICAL(&readingsMux);
      startConversion(dragMux(), ConversionState::WaitingForDrag);
    } else {
      portENTER_CRITICAL(&readingsMux);
      readings.drag = {raw, ads.computeVolts(raw), true};
      ++readings.sequence;
      portEXIT_CRITICAL(&readingsMux);
      lastPairCompletedAt = now;
      conversionState = ConversionState::WaitingToStart;
      setAdsConnected(true);
      setAdsError("");
    }
    return;
  }

  if (now - conversionStartedAt >= Config::ConversionTimeoutMs) {
    conversionTimedOut();
  }
}

bool isAdsConnected() {
  portENTER_CRITICAL(&inputStatusMux);
  const bool connected = adsConnected;
  portEXIT_CRITICAL(&inputStatusMux);
  return connected;
}

String getAdsError() {
  char copy[sizeof(adsError)];
  portENTER_CRITICAL(&inputStatusMux);
  memcpy(copy, adsError, sizeof(copy));
  portEXIT_CRITICAL(&inputStatusMux);
  copy[sizeof(copy) - 1] = '\0';
  return String(copy);
}

LoadCellReadings getLoadCellReadings() {
  portENTER_CRITICAL(&readingsMux);
  const LoadCellReadings snapshot = readings;
  portEXIT_CRITICAL(&readingsMux);
  return snapshot;
}

SensorReading readLiftSensor() { return getLoadCellReadings().lift; }

SensorReading readDragSensor() { return getLoadCellReadings().drag; }
