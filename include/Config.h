#pragma once

#include <Adafruit_ADS1X15.h>

#if __has_include("WiFiSecrets.h")
#include "WiFiSecrets.h"
#else
#define WIFI_SSID ""
#define WIFI_PASSWORD ""
#endif

namespace Config {
constexpr uint8_t AdsAddress = 0x48;
constexpr int I2cSdaPin = 21;
constexpr int I2cSclPin = 22;
constexpr adsGain_t AdsGain = GAIN_EIGHT;  // +/- 0.512 V full scale, 8x gain.
constexpr uint16_t AdsDataRate = RATE_ADS1115_128SPS;
constexpr uint32_t InputSamplingIntervalMs = 0;
constexpr uint32_t ConversionTimeoutMs = 40;
constexpr uint16_t MaxLoggingSampleRateHz = 50;
constexpr uint8_t DftWindowSamples = 64;
constexpr uint8_t DftRetainedFrequencyBins = 1;

// Separate amplifier outputs are measured against their shared ground.
constexpr bool UseSingleEndedInputs = true;
constexpr uint8_t LiftSingleEndedChannel = 3;
constexpr uint8_t DragSingleEndedChannel = 0;
constexpr float ConfiguredLoadCellExcitationVolts = 10.0f;

// Legacy direct-count conversion; the dashboard uses per-team SPIFFS curves.
constexpr bool CalibrationConfigured = false;
constexpr float LiftTareCounts = 0.0f;
constexpr float DragTareCounts = 0.0f;
constexpr float LiftNewtonsPerCount = 0.0f;
constexpr float DragNewtonsPerCount = 0.0f;

constexpr uint32_t MaxTestDurationSeconds = 3600;
constexpr uint16_t MaxCsvSamples = 3000;

constexpr float MinTunnelSpeedMph = 4.0f;
constexpr float MinTunnelEndSpeedMph = 20.0f;
constexpr float MaxTunnelSpeedMph = 40.0f;
constexpr float TunnelSpeedStepMph = 0.5f;
constexpr uint32_t TunnelStabilizationPeriodMs = 8200;

constexpr float DefaultTestStartSpeedMph = 21.0f;
constexpr float DefaultTestEndSpeedMph = 36.0f;
constexpr float DefaultTestSpeedIncrementMph = 5.0f;
constexpr uint32_t DefaultTestMaxSpeedSeconds = 120;
constexpr uint32_t DefaultTunnelSettleSeconds = 5;
constexpr uint16_t DefaultMovingAverageWindowMs = 5000;
constexpr uint16_t DefaultSteadyStateSubWindowMs = 1000;
constexpr uint32_t DefaultSteadyStateHoldSeconds = 10;

constexpr int DacI2cSdaPin = 26;
constexpr int DacI2cSclPin = 27;
constexpr uint8_t DacI2cAddress = 0x5F;
constexpr uint8_t DacOutputChannel = 0;
constexpr float DacOutputRangeVolts = 10.0f;
constexpr uint32_t DacStartupDelayMs = 500;

constexpr int DisplayI2cSdaPin = I2cSdaPin;
constexpr int DisplayI2cSclPin = I2cSclPin;
constexpr uint8_t DisplayI2cAddress = 0x2C;
constexpr uint32_t DisplayStartupDelayMs = 1000;

// Tunnel hardware control stays disabled; this branch enables isolated DAC tests.
constexpr bool TunnelHardwareControlEnabled = false;
constexpr bool TunnelSafetyPrerequisitesVerified = false;
constexpr bool TunnelSafeStopVerified = false;
constexpr float TunnelSafeStopVoltage = 0.0f;
constexpr bool DacBenchTestEnabled = true;
}  // namespace Config
