#pragma once

namespace AmplifierCalibration {
struct Point {
  float inputVolts;
  float adcOutputVolts;
};

constexpr float DividerSourceResistanceOhms = 266850.0f;
constexpr float DividerGroundResistanceOhms = 985.2f;
constexpr float DividerRatio =
    DividerGroundResistanceOhms /
    (DividerSourceResistanceOhms + DividerGroundResistanceOhms);
constexpr float DacCalibrationVoltageStep = 1.0f;
constexpr unsigned DacCalibrationPointCount = 11;
constexpr unsigned AmplifierSettleDurationMs = 2000;
constexpr unsigned AmplifierAverageDurationMs = 2000;
constexpr unsigned MinimumAverageSamples = 5;
}  // namespace AmplifierCalibration
