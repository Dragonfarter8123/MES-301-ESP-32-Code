#pragma once

#include <cstddef>

namespace AmplifierCalibration {
struct Point {
  float inputVolts;
  float adcOutputVolts;
};

// Replace each placeholder with at least two measured pairs in ascending
// input-voltage order. ADC output values must be strictly monotonic in either
// direction. Placeholder curves are invalid, so cascaded force stays disabled.
constexpr Point LiftCurve[] = {{0.0f, 0.0f}};
constexpr size_t LiftPointCount = sizeof(LiftCurve) / sizeof(LiftCurve[0]);

constexpr Point DragCurve[] = {{0.0f, 0.0f}};
constexpr size_t DragPointCount = sizeof(DragCurve) / sizeof(DragCurve[0]);
}  // namespace AmplifierCalibration
