#pragma once

#include <cstddef>

namespace AmplifierCalibration {
struct Point {
  float inputVolts;
  float adcOutputVolts;
};

// Measured input/output voltage pairs, converted from mV to V. Keep inputs
// ascending and outputs strictly monotonic; firmware fits a line and inverts
// its slope and offset to recover the amplifier input from the ADC output.
constexpr Point LiftCurve[] = {
    {0.000429f, 1.002806f}, {0.001561f, 1.117617f},
    {0.002306f, 1.195543f}, {0.003419f, 1.308401f},
    {0.004542f, 1.423612f}, {0.005289f, 1.499967f},
    {0.006408f, 1.612819f}, {0.007529f, 1.728031f},
    {0.008656f, 1.843541f}, {0.009404f, 1.922533f},
};
constexpr size_t LiftPointCount = sizeof(LiftCurve) / sizeof(LiftCurve[0]);

constexpr Point DragCurve[] = {
    {0.000429f, 0.986564f}, {0.001561f, 1.099360f},
    {0.002306f, 1.175579f}, {0.003419f, 1.285454f},
    {0.004542f, 1.398577f}, {0.005289f, 1.473110f},
    {0.006408f, 1.584120f}, {0.007529f, 1.696360f},
    {0.008656f, 1.809513f}, {0.009404f, 1.887472f},
};
constexpr size_t DragPointCount = sizeof(DragCurve) / sizeof(DragCurve[0]);
}  // namespace AmplifierCalibration
