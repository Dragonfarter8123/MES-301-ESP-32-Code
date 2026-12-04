#include "WebServer.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <AsyncJson.h>
#include <ESPAsyncWebServer.h>
#include <SPIFFS.h>
#include <WiFi.h>
#include <Wire.h>
#include <cstdlib>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <memory>
#include <new>
#include <vector>

#include "Calculations.h"
#include "Config.h"
#include "DacCalibration.h"
#include "Display.h"
#include "ESP10_Inputs.h"
#include "AmplifierCalibration.h"
#include "WindTunnelControl.h"

namespace {
struct ForceDisplayOffsets {
  float lift = 0.0f;
  float drag = 0.0f;
};

struct TestSettings {
  float startSpeedMph = Config::DefaultTestStartSpeedMph;
  float endSpeedMph = Config::DefaultTestEndSpeedMph;
  float speedIncrementMph = Config::DefaultTestSpeedIncrementMph;
  float setpointMph = Config::DefaultTestStartSpeedMph;
  uint32_t stepIndex = 1;
  uint32_t stabilizationSeconds = Config::DefaultTestMaxSpeedSeconds;
  uint32_t tunnelSettleSeconds = Config::DefaultTunnelSettleSeconds;
  float steadyStateErrorNewtons = 0.05f;
  uint16_t movingAverageWindowMs = Config::DefaultMovingAverageWindowMs;
  uint32_t steadyStateHoldSeconds = Config::DefaultSteadyStateHoldSeconds;
  uint16_t sampleRateHz = 20;
  bool showLift = true;
  bool showDrag = true;
  String team;
  String airfoil = "NACA 4424";
  String calibrationMode = "standard";
  String units = "g";
  ForceDisplayOffsets displayOffsets;
};

struct CalibrationPoint {
  float weightGrams;
  float liftVolts;
  float dragVolts;
};

struct CalibrationLine {
  double slope = 0.0;
  double intercept = 0.0;
};

constexpr uint32_t ZeroCaptureDurationMs = 5000;
struct ZeroCapture {
  uint32_t id = 0;
  uint32_t startedAt = 0;
  uint32_t lastSampleAt = 0;
  uint32_t lastSequence = 0;
  uint32_t count = 0;
  double liftForceSum = 0.0;
  double dragForceSum = 0.0;
  bool interrupted = false;
  String team;
  String object;
  String channels;
};
ZeroCapture zeroCapture;
uint32_t nextZeroCaptureId = 0;

struct TeamRecord {
  String name;
  std::vector<CalibrationPoint> calibration4424;
  std::vector<CalibrationPoint> calibration6412;
  String calibrationMode4424;
  String calibrationMode6412;
  ForceDisplayOffsets displayOffsets4424;
  ForceDisplayOffsets displayOffsets6412;
};

struct TestSample {
  uint32_t elapsedMs;
  float setpointMph;
  float liftAdcRaw;
  float dragAdcRaw;
  float liftAdcVolts;
  float dragAdcVolts;
  float liftFilteredCounts;
  float dragFilteredCounts;
  float liftFilteredVolts;
  float dragFilteredVolts;
  float liftNewtons;
  float dragNewtons;
  bool liftEnabled;
  bool dragEnabled;
  bool liftCalibrated;
  bool dragCalibrated;
};



constexpr size_t MaxStartRequestBytes = 1024;

struct StartRequestBody {
  size_t total;
  size_t received;
  uint8_t data[MaxStartRequestBytes];
};

constexpr size_t MaxTeams = 20;
constexpr size_t MaxTeamNameLength = 32;
constexpr size_t MaxCalibrationPoints = 51;
constexpr size_t MaxObjectCalibrationRows = 2 * MaxCalibrationPoints;
constexpr size_t MaxMovingAverageSamples = 500;
constexpr size_t MaxOneSecondSamples = Config::MaxLoggingSampleRateHz;
constexpr size_t MaxCalibrationBackupBytes = 262144;

struct CalibrationImportRequestBody {
  size_t total;
  size_t received;
  uint8_t *data;
};

constexpr char StationDataPath[] = "/station.json";
constexpr char AmplifierCalibrationPath[] = "/amplifier_calibration.json";
constexpr uint32_t DisplayRefreshIntervalMs = 5000U;

AsyncWebServer server(80);
AsyncWebSocket measurementSocket("/api/ws");
AsyncWebSocket realtimeInputSocket("/api/inputs/ws");
constexpr uint32_t RealtimeInputSendIntervalMs = 100U;
SemaphoreHandle_t stateMutex = nullptr;
TestSettings settings;
std::vector<TeamRecord> teams;
std::vector<AmplifierCalibration::Point> liftAmplifierCalibration;
std::vector<AmplifierCalibration::Point> dragAmplifierCalibration;
float amplifierInputOffsetVolts = 0.0f;
String currentTeam;
std::shared_ptr<TestSample> testSamples;
size_t testSampleCapacity = 0;
size_t testSampleCount = 0;
bool testSamplesTruncated = false;
bool testRunning = false;
uint32_t testStartedAt = 0;
uint32_t speedStepStartedAt = 0;
uint32_t lastSampleAt = 0;
uint32_t lastLoggedSequence = 0;
uint32_t testStartSequence = 0;
uint32_t lastWifiAttemptAt = 0;
uint32_t lastRealtimeInputSentAt = 0;
uint32_t lastDisplayRefreshAt = 0;
String realtimeCalibrationTeam;
String realtimeCalibrationObject = "NACA 4424";
bool realtimeSelectionReceived = false;
bool realtimeForceEnabled = false;
bool wifiAddressPrinted = false;
bool spiffsMounted = false;
String pendingMeasurementBatch;
uint8_t pendingMeasurementCount = 0;
uint32_t measurementBatchStartedAt = 0;
uint32_t lastMeasurementHeartbeatAt = 0;
String testControlError;
bool steadyStateAchieved = false;
bool measurementStreamStale = false;
bool testCompleted = false;
constexpr uint32_t MaxSpeedIncrements = 40;
constexpr uint32_t DacRetryIntervalMs = 500;
enum class IncrementOutcome { Steady, TimedOut, Skipped };
struct IncrementResult {
  float speed;
  float lift;
  float drag;
  IncrementOutcome outcome;
};
const char *incrementOutcomeLabel(IncrementOutcome outcome) {
  switch (outcome) {
    case IncrementOutcome::Steady: return "Steady";
    case IncrementOutcome::TimedOut: return "Timed out";
    case IncrementOutcome::Skipped: return "Skipped";
  }
  return "";
}

struct CsvStreamState {
  std::shared_ptr<const TestSample> samples;
  size_t sampleCount = 0;
  IncrementResult increments[MaxSpeedIncrements + 1];
  size_t incrementCount = 0;
  size_t nextIncrement = 0;
  size_t nextSample = 0;
  bool setupWritten = false;
  String setup;
  String pending;
};

constexpr size_t CsvSetupColumnCount = 21;

IncrementResult incrementResults[MaxSpeedIncrements + 1];
uint32_t incrementResultCount = 0;
uint32_t lastAdvanceAttemptAt = 0;
constexpr uint8_t MaxMeasurementBatchSize = 10;
constexpr uint32_t MeasurementBatchIntervalMs = 250;
constexpr uint32_t MeasurementHeartbeatIntervalMs = 500;

struct ChannelSteadyState {
  float stabilityValues[MaxMovingAverageSamples] = {};
  size_t stabilityNext = 0;
  size_t stabilityCount = 0;
  double stabilitySum = 0.0;
  uint32_t stableStartedAt = 0;
  bool stableTimerRunning = false;
  bool stable = false;
  float lastSteadyValue = NAN;
  bool hasLastSteadyValue = false;
  float displayValues[MaxOneSecondSamples] = {};
  size_t displayNext = 0;
  size_t displayCount = 0;
  double displaySum = 0.0;
  float oneSecondAverage = NAN;
};

ChannelSteadyState liftSteadyState;
ChannelSteadyState dragSteadyState;

void resetSteadyStateWindow(ChannelSteadyState &channel) {
  memset(channel.stabilityValues, 0, sizeof(channel.stabilityValues));
  channel.stabilityNext = 0;
  channel.stabilityCount = 0;
  channel.stabilitySum = 0.0;
  channel.stableStartedAt = 0;
  channel.stableTimerRunning = false;
  channel.stable = false;
}

void resetChannelDisplayAverage(ChannelSteadyState &channel) {
  memset(channel.displayValues, 0, sizeof(channel.displayValues));
  channel.displayNext = 0;
  channel.displayCount = 0;
  channel.displaySum = 0.0;
  channel.oneSecondAverage = NAN;
}

void resetSteadyStateTracking(bool clearLastAchieved = false,
                              bool resetDisplayAverages = true) {
  measurementStreamStale = false;
  resetSteadyStateWindow(liftSteadyState);
  resetSteadyStateWindow(dragSteadyState);
  if (resetDisplayAverages) {
    resetChannelDisplayAverage(liftSteadyState);
    resetChannelDisplayAverage(dragSteadyState);
  }
  if (clearLastAchieved) {
    liftSteadyState.lastSteadyValue = NAN;
    liftSteadyState.hasLastSteadyValue = false;
    dragSteadyState.lastSteadyValue = NAN;
    dragSteadyState.hasLastSteadyValue = false;
  }
  steadyStateAchieved = false;
}

float updateOneSecondAverage(ChannelSteadyState &channel, float value,
                             uint16_t sampleRateHz) {
  if (!isfinite(value) || sampleRateHz == 0) {
    resetChannelDisplayAverage(channel);
    return NAN;
  }
  const size_t windowSamples =
      min(MaxOneSecondSamples, static_cast<size_t>(sampleRateHz));
  if (channel.displayCount == windowSamples) {
    channel.displaySum -= channel.displayValues[channel.displayNext];
  } else {
    ++channel.displayCount;
  }
  channel.displayValues[channel.displayNext] = value;
  channel.displaySum += value;
  channel.displayNext = (channel.displayNext + 1) % windowSamples;
  channel.oneSecondAverage =
      static_cast<float>(channel.displaySum / channel.displayCount);
  return channel.oneSecondAverage;
}

void updateSteadyStateChannel(ChannelSteadyState &channel, float value,
                              const TestSettings &current, uint32_t now) {
  const size_t windowSamples = min(
      MaxMovingAverageSamples,
      max(static_cast<size_t>(1),
          (static_cast<size_t>(current.movingAverageWindowMs) *
               current.sampleRateHz +
           999) /
              1000));
  if (channel.stabilityCount == windowSamples) {
    channel.stabilitySum -= channel.stabilityValues[channel.stabilityNext];
  } else {
    ++channel.stabilityCount;
  }
  channel.stabilityValues[channel.stabilityNext] = value;
  channel.stabilitySum += value;
  channel.stabilityNext = (channel.stabilityNext + 1) % windowSamples;

  if (channel.stabilityCount < windowSamples) {
    channel.stableTimerRunning = false;
    channel.stableStartedAt = 0;
    channel.stable = false;
    return;
  }
  const double movingAverage = channel.stabilitySum / channel.stabilityCount;
  const size_t subWindowSamples = current.sampleRateHz;
  double subWindowSum = 0.0;
  for (size_t i = 0; i < subWindowSamples; ++i) {
    const size_t sampleIndex = (channel.stabilityNext + i) % windowSamples;
    subWindowSum += channel.stabilityValues[sampleIndex];
  }
  bool withinError = true;
  const size_t subWindowCount = windowSamples - subWindowSamples + 1;
  for (size_t offset = 0; offset < subWindowCount; ++offset) {
    if (fabs(subWindowSum / subWindowSamples - movingAverage) >
        current.steadyStateErrorNewtons) {
      withinError = false;
      break;
    }
    if (offset + 1 < subWindowCount) {
      const size_t outgoingIndex =
          (channel.stabilityNext + offset) % windowSamples;
      const size_t incomingIndex =
          (channel.stabilityNext + offset + subWindowSamples) %
          windowSamples;
      subWindowSum += channel.stabilityValues[incomingIndex] -
                      channel.stabilityValues[outgoingIndex];
    }
  }
  if (!withinError) {
    channel.stableTimerRunning = false;
    channel.stableStartedAt = 0;
    channel.stable = false;
    return;
  }
  if (!channel.stableTimerRunning) {
    channel.stableTimerRunning = true;
    channel.stableStartedAt = now;
  }
  // The first qualifying window already contains stable measurements.
  channel.stable = now - channel.stableStartedAt +
                       current.movingAverageWindowMs >=
                   current.steadyStateHoldSeconds * 1000U;
}

void updateOverallSteadyState(const TestSettings &current) {
  steadyStateAchieved =
      (current.showLift || current.showDrag) &&
      (!current.showLift || liftSteadyState.stable) &&
      (!current.showDrag || dragSteadyState.stable);
}

void queueMeasurement(JsonDocument &measurement) {
  if (pendingMeasurementCount >= MaxMeasurementBatchSize) return;
  if (pendingMeasurementCount == 0) {
    pendingMeasurementBatch = "";
    measurementBatchStartedAt = millis();
  } else {
    pendingMeasurementBatch += ',';
  }
  serializeJson(measurement, pendingMeasurementBatch);
  ++pendingMeasurementCount;
}

uint32_t totalTestSteps(const TestSettings &current) {
  if (current.speedIncrementMph <= 0.0f) return 0;
  return static_cast<uint32_t>(
             roundf(fabsf(current.endSpeedMph - current.startSpeedMph) /
                    current.speedIncrementMph)) +
         1U;
}

float testStepSpeed(const TestSettings &current, uint32_t stepIndex) {
  if (stepIndex == totalTestSteps(current)) return current.endSpeedMph;
  const float increment = copysignf(current.speedIncrementMph,
                                    current.endSpeedMph - current.startSpeedMph);
  return current.startSpeedMph + (stepIndex - 1) * increment;
}

void addTestProgress(JsonDocument &response, const TestSettings &current,
                     bool running, bool hasData, bool completed) {
  response["running"] = running;
  response["setpoint"] = current.setpointMph;
  const float targetRpm = mphToRPM(current.setpointMph);
  if (isfinite(targetRpm)) {
    response["testTargetRpm"] = targetRpm;
  } else {
    response["testTargetRpm"] = nullptr;
  }
  response["startSpeed"] = current.startSpeedMph;
  response["endSpeed"] = current.endSpeedMph;
  response["speedIncrement"] = current.speedIncrementMph;
  response["testStepIndex"] = current.stepIndex;
  response["totalTestSteps"] = totalTestSteps(current);
  response["testHasData"] = hasData || running;
  response["testCompleted"] = completed;
}

void recordIncrementResult(IncrementOutcome outcome) {
  if (incrementResultCount == settings.stepIndex) return;
  const bool steady = outcome == IncrementOutcome::Steady;
  IncrementResult result = {settings.setpointMph, NAN, NAN, outcome};
  if (steady && settings.showLift) {
    result.lift = liftSteadyState.stabilitySum / liftSteadyState.stabilityCount;
    liftSteadyState.lastSteadyValue = result.lift;
    liftSteadyState.hasLastSteadyValue = true;
  }
  if (steady && settings.showDrag) {
    result.drag = dragSteadyState.stabilitySum / dragSteadyState.stabilityCount;
    dragSteadyState.lastSteadyValue = result.drag;
    dragSteadyState.hasLastSteadyValue = true;
  }
  incrementResults[incrementResultCount++] = result;
  lastAdvanceAttemptAt = millis() - DacRetryIntervalMs;
}

void advanceTestSpeed() {
  if (millis() - lastAdvanceAttemptAt < DacRetryIntervalMs) return;
  lastAdvanceAttemptAt = millis();
  const char *error = nullptr;
  testControlError = "";
  if (settings.stepIndex == totalTestSteps(settings)) {
    testRunning = false;
    testCompleted = true;
    if (!stopWindTunnelControl(&error)) {
      testControlError = error != nullptr ? error : "Tunnel safe-stop failed.";
    }
    return;
  }

  const float nextSpeed = testStepSpeed(settings, settings.stepIndex + 1);
  if (!updateWindTunnelTargetSpeedDuringTest(nextSpeed, &error)) {
    testControlError =
        error != nullptr ? error : "DAC speed command failed; retrying.";
    return;
  }
  ++settings.stepIndex;
  settings.setpointMph = nextSpeed;
  speedStepStartedAt = millis();
  lastLoggedSequence = getMeasurementValues().sequence;
  resetSteadyStateTracking();
}

TeamRecord *findTeam(const String &name) {
  for (TeamRecord &team : teams) {
    if (team.name == name) return &team;
  }
  return nullptr;
}

bool validCalibrationObject(const String &object) {
  return object == "NACA 4424" || object == "NACA 6412";
}

ForceDisplayOffsets &displayOffsetsForObject(TeamRecord &team,
                                             const String &object) {
  return object == "NACA 4424" ? team.displayOffsets4424
                               : team.displayOffsets6412;
}

ForceDisplayOffsets displayOffsetsForObject(const TeamRecord *team,
                                            const String &object) {
  if (team == nullptr || !validCalibrationObject(object)) return {};
  return object == "NACA 4424" ? team->displayOffsets4424
                               : team->displayOffsets6412;
}

void writeDisplayOffsets(JsonObject target, ForceDisplayOffsets offsets) {
  JsonObject values = target["displayOffsets"].to<JsonObject>();
  values["lift"] = offsets.lift;
  values["drag"] = offsets.drag;
}

ForceDisplayOffsets readDisplayOffsets(JsonVariantConst values) {
  ForceDisplayOffsets offsets;
  const float lift = values["lift"] | 0.0f;
  const float drag = values["drag"] | 0.0f;
  if (isfinite(lift)) offsets.lift = lift;
  if (isfinite(drag)) offsets.drag = drag;
  return offsets;
}

std::vector<CalibrationPoint> *calibrationForObject(TeamRecord &team,
                                                    const String &object) {
  if (object == "NACA 4424") return &team.calibration4424;
  if (object == "NACA 6412") return &team.calibration6412;
  return nullptr;
}

const std::vector<CalibrationPoint> *
calibrationForObject(const TeamRecord &team, const String &object) {
  if (object == "NACA 4424") return &team.calibration4424;
  if (object == "NACA 6412") return &team.calibration6412;
  return nullptr;
}

String calibrationModeForObject(const TeamRecord &team,
                                const String &object) {
  const String mode = object == "NACA 4424" ? team.calibrationMode4424
                                            : team.calibrationMode6412;
  return mode.isEmpty() ? "standard" : mode;
}

void setCalibrationModeForObject(TeamRecord &team, const String &object,
                                 const String &mode) {
  if (object == "NACA 4424") {
    team.calibrationMode4424 = mode;
  } else if (object == "NACA 6412") {
    team.calibrationMode6412 = mode;
  }
}

bool validCalibrationMode(const String &mode) {
  return mode == "standard" || mode == "cascaded";
}

bool hasCalibrationChannel(const std::vector<CalibrationPoint> &points,
                           bool lift) {
  for (const CalibrationPoint &point : points) {
    if (!isnan(lift ? point.liftVolts : point.dragVolts)) return true;
  }
  return false;
}

bool fitCalibrationLine(const std::vector<CalibrationPoint> &points, bool lift,
                        CalibrationLine &line) {
  size_t count = 0;
  float minWeight = INFINITY;
  float maxWeight = -INFINITY;

  double meanWeight = 0.0;
  double meanVoltage = 0.0;
  for (const CalibrationPoint &point : points) {
    const double voltage = lift ? point.liftVolts : point.dragVolts;
    if (isnan(voltage)) continue;
    if (!isfinite(point.weightGrams) || !isfinite(voltage) ||
        fabs(voltage) > 10.0) return false;
    ++count;
    minWeight = fminf(minWeight, point.weightGrams);
    maxWeight = fmaxf(maxWeight, point.weightGrams);
    meanWeight += point.weightGrams;
    meanVoltage += voltage;
  }
  if (count < 2 || count > MaxCalibrationPoints ||
      minWeight > 0.0f || maxWeight < 0.0f) return false;
  meanWeight /= count;
  meanVoltage /= count;

  double weightVariance = 0.0;
  double weightVoltageCovariance = 0.0;
  for (const CalibrationPoint &point : points) {
    const double weightDelta = point.weightGrams - meanWeight;
    const double voltage = lift ? point.liftVolts : point.dragVolts;
    if (isnan(voltage)) continue;
    weightVariance += weightDelta * weightDelta;
    weightVoltageCovariance +=
        weightDelta * (voltage - meanVoltage);
  }
  if (!isfinite(weightVariance) || weightVariance < 1e-12) return false;

  line.slope = weightVoltageCovariance / weightVariance;
  line.intercept = meanVoltage - line.slope * meanWeight;
  return isfinite(line.slope) && fabs(line.slope) > 1e-12 &&
         isfinite(line.intercept);
}

bool validCalibration(const std::vector<CalibrationPoint> &points) {
  if (points.empty() || points.size() > MaxObjectCalibrationRows) return false;
  for (const CalibrationPoint &point : points) {
    if (isnan(point.liftVolts) && isnan(point.dragVolts)) return false;
  }
  CalibrationLine line;
  return (!hasCalibrationChannel(points, true) ||
          fitCalibrationLine(points, true, line)) &&
         (!hasCalibrationChannel(points, false) ||
          fitCalibrationLine(points, false, line));
}

bool validAmplifierCalibration(const AmplifierCalibration::Point *points,
                               size_t count) {
  if (points == nullptr || count < 2 || count > 32) return false;
  for (size_t i = 0; i < count; ++i) {
    if (!isfinite(points[i].inputVolts) ||
        !isfinite(points[i].adcOutputVolts) ||
        fabsf(points[i].inputVolts) > 10.0f ||
        fabsf(points[i].adcOutputVolts) > 10.0f) {
      return false;
    }
    if (i > 0 &&
        points[i].inputVolts <= points[i - 1].inputVolts) {
      return false;
    }
  }
  return true;
}

const AmplifierCalibration::Point *amplifierCalibrationPoints(
    bool lift, size_t &count) {
  const std::vector<AmplifierCalibration::Point> &points =
      lift ? liftAmplifierCalibration : dragAmplifierCalibration;
  count = points.size();
  return points.empty() ? nullptr : points.data();
}

bool amplifierCalibrationLoaded(bool lift);

bool forceCalibrationReady(const TeamRecord *team, const String &object) {
  if (team == nullptr) return false;
  const std::vector<CalibrationPoint> *points =
      calibrationForObject(*team, object);
  if (points == nullptr || !validCalibration(*points)) return false;
  const String mode = calibrationModeForObject(*team, object);
  return mode == "standard" ||
         (mode == "cascaded" &&
          ((hasCalibrationChannel(*points, true) && amplifierCalibrationLoaded(true)) ||
           (hasCalibrationChannel(*points, false) && amplifierCalibrationLoaded(false))));
}

bool writeStationData(const std::vector<TeamRecord> &records,
                      const String &selectedTeam) {
  JsonDocument document;
  document["currentTeam"] = selectedTeam;
  JsonArray teamArray = document["teams"].to<JsonArray>();
  for (const TeamRecord &team : records) {
    JsonObject item = teamArray.add<JsonObject>();
    item["name"] = team.name;
    JsonArray calibrations = item["calibrations"].to<JsonArray>();
    const char *objects[] = {"NACA 4424", "NACA 6412"};
    const std::vector<CalibrationPoint> *objectPoints[] = {
        &team.calibration4424, &team.calibration6412};
    for (size_t objectIndex = 0; objectIndex < 2; ++objectIndex) {
      JsonObject calibration = calibrations.add<JsonObject>();
      calibration["object"] = objects[objectIndex];
      calibration["mode"] =
          calibrationModeForObject(team, objects[objectIndex]);
      writeDisplayOffsets(calibration,
                          displayOffsetsForObject(&team, objects[objectIndex]));
      JsonArray points = calibration["points"].to<JsonArray>();
      for (const CalibrationPoint &point : *objectPoints[objectIndex]) {
        JsonObject entry = points.add<JsonObject>();
        entry["weightGrams"] = point.weightGrams;
        entry["liftVolts"] = point.liftVolts;
        entry["dragVolts"] = point.dragVolts;
      }
    }
  }

  File file = SPIFFS.open("/station.tmp", FILE_WRITE);
  if (!file) return false;
  const size_t expected = measureJson(document);
  const size_t written = serializeJson(document, file);
  file.close();
  if (written != expected) {
    SPIFFS.remove("/station.tmp");
    return false;
  }
  const bool hadPrevious = SPIFFS.exists(StationDataPath);
  if (SPIFFS.exists("/station.bak")) {
    SPIFFS.remove("/station.bak");
  }
  if (hadPrevious && !SPIFFS.rename(StationDataPath, "/station.bak")) {
    SPIFFS.remove("/station.tmp");
    return false;
  }
  if (!SPIFFS.rename("/station.tmp", StationDataPath)) {
    if (hadPrevious) SPIFFS.rename("/station.bak", StationDataPath);
    SPIFFS.remove("/station.tmp");
    return false;
  }
  if (SPIFFS.exists("/station.bak")) {
    SPIFFS.remove("/station.bak");
  }
  return true;
}

void loadStationData() {
  if (!SPIFFS.exists(StationDataPath) && SPIFFS.exists("/station.bak")) {
    SPIFFS.rename("/station.bak", StationDataPath);
  }
  if (!SPIFFS.exists(StationDataPath)) return;
  File file = SPIFFS.open(StationDataPath, FILE_READ);
  if (!file) {
    Serial.println("ERROR: Could not read team/calibration data from SPIFFS.");
    return;
  }
  JsonDocument document;
  const DeserializationError error = deserializeJson(document, file);
  file.close();
  if (error || !document["teams"].is<JsonArray>()) {
    Serial.println("ERROR: Team/calibration data is invalid; ignoring it.");
    return;
  }

  std::vector<TeamRecord> loaded;
  for (JsonObjectConst item : document["teams"].as<JsonArrayConst>()) {
    const char *name = item["name"] | "";
    if (name[0] == '\0' || strlen(name) > MaxTeamNameLength ||
        loaded.size() >= MaxTeams) {
      continue;
    }
    TeamRecord team;
    team.name = name;
    JsonArrayConst calibrations = item["calibrations"].as<JsonArrayConst>();
    if (!calibrations.isNull()) {
      for (JsonObjectConst calibration : calibrations) {
        const String object = calibration["object"] | "";
        std::vector<CalibrationPoint> *points =
            calibrationForObject(team, object);
        if (points == nullptr) continue;
        const String mode = calibration["mode"] | "standard";
        if (!validCalibrationMode(mode)) {
          Serial.println("ERROR: Invalid saved calibration mode ignored.");
          continue;
        }
        setCalibrationModeForObject(team, object, mode);
        displayOffsetsForObject(team, object) =
            readDisplayOffsets(calibration["displayOffsets"]);
        for (JsonObjectConst point :
             calibration["points"].as<JsonArrayConst>()) {
          points->push_back({point["weightGrams"] | NAN,
                             point["liftVolts"] | NAN,
                             point["dragVolts"] | NAN});
        }
      }
    } else {
      for (JsonObjectConst point : item["calibration"].as<JsonArrayConst>()) {
        team.calibration4424.push_back(
            {point["weightGrams"] | NAN, point["liftVolts"] | NAN,
             point["dragVolts"] | NAN});
      }
    }
    for (const String object : {String("NACA 4424"), String("NACA 6412")}) {
      std::vector<CalibrationPoint> *points =
          calibrationForObject(team, object);
      if (!points->empty() && !validCalibration(*points)) {
        points->clear();
        Serial.println("ERROR: Invalid saved object calibration ignored.");
      }
    }
    loaded.push_back(team);
  }
  teams = loaded;
  const char *selected = document["currentTeam"] | "";
  if (findTeam(String(selected)) != nullptr) currentTeam = selected;
}

bool writeAmplifierCalibration(
    const std::vector<AmplifierCalibration::Point> &liftPoints,
    const std::vector<AmplifierCalibration::Point> &dragPoints,
    float inputOffsetVolts) {
  JsonDocument document;
  document["inputOffsetVolts"] = inputOffsetVolts;
  JsonArray lift = document["lift"].to<JsonArray>();
  JsonArray drag = document["drag"].to<JsonArray>();
  for (const AmplifierCalibration::Point &point : liftPoints) {
    JsonObject item = lift.add<JsonObject>();
    item["inputVolts"] = point.inputVolts;
    item["adcOutputVolts"] = point.adcOutputVolts;
  }
  for (const AmplifierCalibration::Point &point : dragPoints) {
    JsonObject item = drag.add<JsonObject>();
    item["inputVolts"] = point.inputVolts;
    item["adcOutputVolts"] = point.adcOutputVolts;
  }

  File file = SPIFFS.open("/amplifier_calibration.tmp", FILE_WRITE);
  if (!file) return false;
  const size_t expected = measureJson(document);
  const size_t written = serializeJson(document, file);
  file.close();
  if (written != expected) {
    SPIFFS.remove("/amplifier_calibration.tmp");
    return false;
  }
  const bool hadPrevious = SPIFFS.exists(AmplifierCalibrationPath);
  if (SPIFFS.exists("/amplifier_calibration.bak")) {
    SPIFFS.remove("/amplifier_calibration.bak");
  }
  if (hadPrevious &&
      !SPIFFS.rename(AmplifierCalibrationPath, "/amplifier_calibration.bak")) {
    SPIFFS.remove("/amplifier_calibration.tmp");
    return false;
  }
  if (!SPIFFS.rename("/amplifier_calibration.tmp",
                     AmplifierCalibrationPath)) {
    if (hadPrevious) {
      SPIFFS.rename("/amplifier_calibration.bak", AmplifierCalibrationPath);
    }
    SPIFFS.remove("/amplifier_calibration.tmp");
    return false;
  }
  if (SPIFFS.exists("/amplifier_calibration.bak")) {
    SPIFFS.remove("/amplifier_calibration.bak");
  }
  return true;
}

void loadAmplifierCalibration() {
  if (!SPIFFS.exists(AmplifierCalibrationPath) &&
      SPIFFS.exists("/amplifier_calibration.bak")) {
    SPIFFS.rename("/amplifier_calibration.bak", AmplifierCalibrationPath);
  }
  if (!SPIFFS.exists(AmplifierCalibrationPath)) return;

  File file = SPIFFS.open(AmplifierCalibrationPath, FILE_READ);
  if (!file) {
    Serial.println("ERROR: Could not read amplifier calibration from SPIFFS.");
    return;
  }
  JsonDocument document;
  const DeserializationError error = deserializeJson(document, file);
  file.close();
  if (error || !document["lift"].is<JsonArray>() ||
      !document["drag"].is<JsonArray>()) {
    Serial.println("ERROR: Saved amplifier calibration is invalid.");
    return;
  }

  std::vector<AmplifierCalibration::Point> liftPoints;
  std::vector<AmplifierCalibration::Point> dragPoints;
  const float inputOffsetVolts =
      document["inputOffsetVolts"] | 0.0f;
  for (JsonObjectConst item : document["lift"].as<JsonArrayConst>()) {
    liftPoints.push_back({item["inputVolts"] | NAN,
                          item["adcOutputVolts"] | NAN});
  }
  for (JsonObjectConst item : document["drag"].as<JsonArrayConst>()) {
    dragPoints.push_back({item["inputVolts"] | NAN,
                          item["adcOutputVolts"] | NAN});
  }
  const bool validLiftCalibration =
      liftPoints.empty() ||
      (liftPoints.size() == AmplifierCalibration::DacCalibrationPointCount &&
       validAmplifierCalibration(liftPoints.data(), liftPoints.size()));
  const bool validDragCalibration =
      dragPoints.empty() ||
      (dragPoints.size() == AmplifierCalibration::DacCalibrationPointCount &&
       validAmplifierCalibration(dragPoints.data(), dragPoints.size()));
  if (!validLiftCalibration || !validDragCalibration ||
      !isfinite(inputOffsetVolts) || fabsf(inputOffsetVolts) > 10.0f) {
    Serial.println("ERROR: Saved amplifier calibration points failed validation.");
    return;
  }
  liftAmplifierCalibration = liftPoints;
  dragAmplifierCalibration = dragPoints;
  amplifierInputOffsetVolts = inputOffsetVolts;
}

struct CalibrationPolynomial {
  double coefficients[3] = {};
  double center = 0.0;
  double scale = 1.0;
};

bool fitAmplifierLine(const AmplifierCalibration::Point *points,
                      size_t count, CalibrationPolynomial &polynomial) {
  if (!validAmplifierCalibration(points, count)) return false;
  const double minimumInput = points[0].inputVolts;
  const double maximumInput = points[count - 1].inputVolts;
  if (maximumInput <= minimumInput) return false;

  polynomial.center = (minimumInput + maximumInput) * 0.5;
  polynomial.scale = (maximumInput - minimumInput) * 0.5;
  double sumX = 0.0;
  double sumY = 0.0;
  double sumXX = 0.0;
  double sumXY = 0.0;
  for (size_t i = 0; i < count; ++i) {
    const double x =
        (points[i].inputVolts - polynomial.center) / polynomial.scale;
    const double y = points[i].adcOutputVolts;
    sumX += x;
    sumY += y;
    sumXX += x * x;
    sumXY += x * y;
  }

  const double divisor = count * sumXX - sumX * sumX;
  if (fabs(divisor) < 1e-12) return false;
  polynomial.coefficients[1] =
      (count * sumXY - sumX * sumY) / divisor;
  polynomial.coefficients[0] =
      (sumY - polynomial.coefficients[1] * sumX) / count;
  polynomial.coefficients[2] = 0.0;

  const double slope = polynomial.coefficients[1] / polynomial.scale;
  return isfinite(slope) && slope > 1e-9;
}

bool amplifierCalibrationLoaded(bool lift) {
  size_t count = 0;
  const AmplifierCalibration::Point *points =
      amplifierCalibrationPoints(lift, count);
  CalibrationPolynomial polynomial;
  return fitAmplifierLine(points, count, polynomial);
}

struct ForceVoltage {
  float adcVolts;
  double inferredVolts = NAN;
  double inputPerOutput = NAN;
  double inputAtZeroOutput = NAN;

  explicit ForceVoltage(float adcVolts) : adcVolts(adcVolts) {}
};

ForceVoltage inferForceVoltage(float adcVolts, bool lift) {
  ForceVoltage voltage(adcVolts);
  if (!isfinite(adcVolts)) return voltage;
  size_t count = 0;
  const AmplifierCalibration::Point *points =
      amplifierCalibrationPoints(lift, count);
  CalibrationPolynomial polynomial;
  if (!fitAmplifierLine(points, count, polynomial)) return voltage;

  const double slope =
      polynomial.coefficients[1] / polynomial.scale;
  const double offset =
      polynomial.coefficients[0] - slope * polynomial.center;
  if (!isfinite(slope) || fabs(slope) < 1e-12 || !isfinite(offset)) {
    return voltage;
  }
  voltage.inputPerOutput = 1.0 / slope;
  voltage.inputAtZeroOutput = amplifierInputOffsetVolts - offset / slope;
  voltage.inferredVolts = adcVolts * voltage.inputPerOutput + voltage.inputAtZeroOutput;
  return voltage;
}

float calibratedForceNewtons(const TeamRecord *team, const String &object,
                             const ForceVoltage &voltage, bool lift) {
  if (team == nullptr) return NAN;
  const std::vector<CalibrationPoint> *points =
      calibrationForObject(*team, object);
  CalibrationLine line;
  if (points == nullptr || !fitCalibrationLine(*points, lift, line)) return NAN;

  const String mode = calibrationModeForObject(*team, object);
  if (mode != "standard" && mode != "cascaded") return NAN;
  double forceVoltage = voltage.inferredVolts;
  if (mode == "standard") {
    if (isfinite(forceVoltage)) {
      // Standard calibration records ADC output. Put its line on the same
      // inferred input scale before evaluating it against the live voltage.
      line.slope *= voltage.inputPerOutput;
      line.intercept = line.intercept * voltage.inputPerOutput + voltage.inputAtZeroOutput;
    } else {
      forceVoltage = voltage.adcVolts;
    }
  }
  const double grams = (forceVoltage - line.intercept) / line.slope;
  return isfinite(grams) ? static_cast<float>(grams * 0.00980665) : NAN;
}

float zeroCaptureForceNewtons(const TeamRecord *team, const String &object,
                              float adcVolts, bool lift) {
  const ForceVoltage voltage = inferForceVoltage(adcVolts, lift);
  if (!isfinite(voltage.inferredVolts)) return NAN;
  return calibratedForceNewtons(team, object, voltage, lift);
}
bool lockState() {
  return stateMutex != nullptr &&
         xSemaphoreTake(stateMutex, portMAX_DELAY) == pdTRUE;
}

void unlockState() { xSemaphoreGive(stateMutex); }

void handleRealtimeInputSocketEvent(AsyncWebSocket *,
                                    AsyncWebSocketClient *client,
                                    AwsEventType type, void *arg,
                                    uint8_t *data, size_t length) {
  if (type == WS_EVT_DISCONNECT) {
    return;
  }
  if (type != WS_EVT_DATA || client == nullptr || arg == nullptr) return;

  const auto *frame = static_cast<AwsFrameInfo *>(arg);
  if (frame->message_opcode != WS_TEXT || !frame->final ||
      frame->index != 0 || frame->len != length || length > 128) {
    client->text("{\"error\":\"Invalid real-time calibration setting\"}");
    return;
  }

  JsonDocument document;
  if (deserializeJson(document, data, length)) {
    client->text("{\"error\":\"Invalid real-time calibration setting\"}");
    return;
  }
  const char *teamName = document["team"] | "";
  const char *object = document["object"] | "";
  const bool showCalibratedForce =
      document["showCalibratedForce"] | false;
  if (strlen(teamName) > MaxTeamNameLength ||
      !validCalibrationObject(String(object))) {
    client->text("{\"error\":\"Select a valid team and supported test object\"}");
    return;
  }
  if (!lockState()) {
    client->text("{\"error\":\"Calibration state is unavailable\"}");
    return;
  }
  if (teamName[0] != '\0' && findTeam(String(teamName)) == nullptr) {
    unlockState();
    client->text("{\"error\":\"The selected team does not exist on the ESP32\"}");
    return;
  }
  realtimeCalibrationTeam = teamName;
  realtimeCalibrationObject = object;
  realtimeSelectionReceived = true;
  realtimeForceEnabled = showCalibratedForce;
  unlockState();
}

void handleMeasurementSocketEvent(AsyncWebSocket *,
                                  AsyncWebSocketClient *,
                                  AwsEventType type, void *arg,
                                  uint8_t *data, size_t length) {
  if (type != WS_EVT_DATA || arg == nullptr || length > 128) return;
  const auto *frame = static_cast<AwsFrameInfo *>(arg);
  if (frame->message_opcode != WS_TEXT || !frame->final ||
      frame->index != 0 || frame->len != length) {
    return;
  }
  JsonDocument document;
  if (deserializeJson(document, data, length) ||
      !document["showLift"].is<bool>() ||
      !document["showDrag"].is<bool>()) {
    return;
  }
  if (!lockState()) return;
  if (testRunning) {
    const bool showLift = document["showLift"].as<bool>();
    const bool showDrag = document["showDrag"].as<bool>();
    if (showLift != settings.showLift) {
      settings.showLift = showLift;
      resetSteadyStateWindow(liftSteadyState);
      resetChannelDisplayAverage(liftSteadyState);
      if (!showLift) {
        liftSteadyState.lastSteadyValue = NAN;
        liftSteadyState.hasLastSteadyValue = false;
      }
    }
    if (showDrag != settings.showDrag) {
      settings.showDrag = showDrag;
      resetSteadyStateWindow(dragSteadyState);
      resetChannelDisplayAverage(dragSteadyState);
      if (!showDrag) {
        dragSteadyState.lastSteadyValue = NAN;
        dragSteadyState.hasLastSteadyValue = false;
      }
    }
    updateOverallSteadyState(settings);
  }
  unlockState();
}

void sendJson(AsyncWebServerRequest *request, int status,
              JsonDocument &document) {
  String body;
  serializeJson(document, body);
  request->send(status, "application/json", body);
}

void sendError(AsyncWebServerRequest *request, int status,
               const char *message) {
  JsonDocument response;
  response["error"] = message;
  sendJson(request, status, response);
}

I2cBusScanResult scanI2cBus(TwoWire &bus) {
  I2cBusScanResult result{};
  result.busReady = bus.begin();
  if (!result.busReady) {
    return result;
  }

  for (uint8_t address = 0x03; address <= 0x77; ++address) {
    bus.beginTransmission(address);
    const uint8_t error = bus.endTransmission();
    if (error == 0) {
      if (result.deviceCount < sizeof(result.deviceAddresses)) {
        result.deviceAddresses[result.deviceCount++] = address;
      } else {
        result.overflow = true;
      }
    } else if (error != 2) {
      result.scanError = true;
    }
  }
  return result;
}

bool scanContainsAddress(const I2cBusScanResult &scan, uint8_t address) {
  for (uint8_t i = 0; i < scan.deviceCount; ++i) {
    if (scan.deviceAddresses[i] == address) {
      return true;
    }
  }
  return false;
}

void addI2cScanResult(JsonObject busDocument,
                      const I2cBusScanResult &scan, int sdaPin, int sclPin) {
  busDocument["ready"] = scan.busReady;
  busDocument["sdaPin"] = sdaPin;
  busDocument["sclPin"] = sclPin;
  busDocument["scanError"] = scan.scanError;
  busDocument["overflow"] = scan.overflow;
  JsonArray devices = busDocument["devices"].to<JsonArray>();
  for (uint8_t i = 0; i < scan.deviceCount; ++i) {
    char address[7];
    snprintf(address, sizeof(address), "0x%02X",
             scan.deviceAddresses[i]);
    devices.add(address);
  }
}

void addTunnelStatus(JsonDocument &response) {
  const WindTunnelControlStatus status = getWindTunnelControlStatus();
  char dacAddress[7];
  snprintf(dacAddress, sizeof(dacAddress), "0x%02X",
           Config::DacI2cAddress);
  response["dacType"] = "DFRobot DFR0971";
  response["dacAddress"] = dacAddress;
  response["dacChannel"] = Config::DacOutputChannel;
  response["targetSpeedMph"] = status.targetSpeedMph;
  response["calibratedSpeedMph"] = status.targetSpeedMph;
  if (status.calculationAvailable) {
    if (isfinite(status.estimatedFanRpm)) {
      response["estimatedFanRPM"] = status.estimatedFanRpm;
    } else {
      response["estimatedFanRPM"] = nullptr;
    }
    if (isfinite(status.calculatedVoltage)) {
      response["calculatedVoltage"] = status.calculatedVoltage;
    } else {
      response["calculatedVoltage"] = nullptr;
    }
  } else {
    response["estimatedFanRPM"] = nullptr;
    response["calculatedVoltage"] = nullptr;
  }
  response["outputEnabled"] = status.outputEnabled;
  response["dacConnected"] = status.dacConnected;
  if (isfinite(status.commandedDacVoltage)) {
    response["commandedVoltage"] = status.commandedDacVoltage;
  } else {
    response["commandedVoltage"] = nullptr;
  }
  response["commandAccepted"] = status.commandAccepted;
  response["outputVoltageVerified"] = status.outputVoltageVerified;
  response["benchTestActive"] = status.benchTestActive;
  response["running"] = status.running;
  response["tunnelRunning"] = status.running;
  response["stabilizationElapsedMs"] = status.stabilizationElapsedMs;
  response["stabilizationPeriodMs"] = Config::TunnelStabilizationPeriodMs;
  response["stabilizationTimerComplete"] =
      status.stabilizationTimerComplete;
  response["steadyStateVerified"] = status.steadyStateVerified;
  response["physicalControlReady"] =
      Config::TunnelHardwareControlEnabled &&
      Config::TunnelSafetyPrerequisitesVerified &&
      Config::TunnelSafeStopVerified;
  response["message"] = status.outputEnabled
                            ? "DAC command issued; physical output voltage has not been measured."
                            : (Config::TunnelHardwareControlEnabled &&
                                       Config::TunnelSafetyPrerequisitesVerified &&
                                       Config::TunnelSafeStopVerified
                                   ? "No DAC command is active; windspeed is a calibrated estimate."
                                   : "Physical wind-tunnel testing is locked until hardware safety prerequisites are verified.");
}

bool validStartSettings(JsonDocument &document, TestSettings &result) {
  const char *team = document["team"] | "";
  const char *airfoil = document["object"] | "";
  const char *units = document["units"] | "g";
  const float startSpeed = document["startSpeed"] | -1.0f;
  const float endSpeed = document["endSpeed"] | -1.0f;
  const float speedIncrement = document["speedIncrement"] | -1.0f;
  const float stabilizationInput = document["stabilizationSeconds"] | 0.0f;
  const float tunnelSettleInput = document["tunnelSettleSeconds"] | -1.0f;
  const float steadyErrorInput = document["steadyStateErrorNewtons"] | NAN;
  const float movingAverageWindowInput =
      document["movingAverageWindowMs"] | NAN;
  const float steadyStateHoldInput =
      document["steadyStateHoldSeconds"] | NAN;
  const float sampleRateInput = document["sampleRate"] | 0.0f;
  if (team[0] == '\0' || strlen(team) > MaxTeamNameLength ||
      !isfinite(startSpeed) || !isfinite(endSpeed) ||
      !isfinite(speedIncrement) || startSpeed < 0.0f || endSpeed < 0.0f ||
      speedIncrement <= 0.0f) {
    return false;
  }
  const float span = fabsf(endSpeed - startSpeed);
  const float stepCount = span / speedIncrement;
  if (stepCount > MaxSpeedIncrements ||
      (span > 0.0f && stepCount < 0.5f) ||
      fabsf(stepCount - roundf(stepCount)) > 0.001f) {
    return false;
  }
  if (strcmp(airfoil, "NACA 4424") != 0 &&
      strcmp(airfoil, "NACA 6412") != 0) {
    return false;
  }
  if (strcmp(units, "N") != 0 && strcmp(units, "lbf") != 0 &&
      strcmp(units, "g") != 0) {
    return false;
  }
  if (!isfinite(stabilizationInput) || stabilizationInput < 0.0f ||
      stabilizationInput > Config::MaxTestDurationSeconds ||
      floorf(stabilizationInput) != stabilizationInput ||
      !isfinite(tunnelSettleInput) || tunnelSettleInput < 0.0f ||
      tunnelSettleInput > Config::MaxTestDurationSeconds ||
      floorf(tunnelSettleInput) != tunnelSettleInput ||
      (stabilizationInput > 0.0f &&
       (roundf(stepCount) + 1.0f) *
               (stabilizationInput + tunnelSettleInput) >
           Config::MaxTestDurationSeconds)) {
    return false;
  }
  if (!isfinite(steadyErrorInput) || steadyErrorInput <= 0.0f ||
      steadyErrorInput > 100.0f ||
      !isfinite(movingAverageWindowInput) ||
      movingAverageWindowInput < 2000.0f ||
      movingAverageWindowInput > 10000.0f ||
      floorf(movingAverageWindowInput) != movingAverageWindowInput ||
      !isfinite(steadyStateHoldInput) || steadyStateHoldInput < 1.0f ||
      steadyStateHoldInput > Config::MaxTestDurationSeconds ||
      floorf(steadyStateHoldInput) != steadyStateHoldInput) {
    return false;
  }
  if (!isfinite(sampleRateInput) || sampleRateInput < 1.0f ||
      sampleRateInput > Config::MaxLoggingSampleRateHz ||
      floorf(sampleRateInput) != sampleRateInput) {
    return false;
  }
  result.startSpeedMph = startSpeed;
  result.endSpeedMph = endSpeed;
  result.speedIncrementMph = speedIncrement;
  result.setpointMph = startSpeed;
  result.stabilizationSeconds = static_cast<uint32_t>(stabilizationInput);
  result.tunnelSettleSeconds = static_cast<uint32_t>(tunnelSettleInput);
  result.steadyStateErrorNewtons = steadyErrorInput;
  result.movingAverageWindowMs =
      static_cast<uint16_t>(movingAverageWindowInput);
  result.steadyStateHoldSeconds =
      static_cast<uint32_t>(steadyStateHoldInput);
  result.sampleRateHz = static_cast<uint16_t>(sampleRateInput);
  result.showLift = document["showLift"] | true;
  result.showDrag = document["showDrag"] | true;
  result.team = team;
  result.airfoil = airfoil;
  result.units = units;
  return true;
}

void handleStartBody(AsyncWebServerRequest *request, uint8_t *body,
                     size_t length) {
  JsonDocument document;
  if (deserializeJson(document, body, length)) {
    sendError(request, 400, "Request body must be valid JSON");
    return;
  }

  TestSettings requested;
  if (!validStartSettings(document, requested)) {
    sendError(request, 400, "Invalid test settings");
    return;
  }
  for (uint32_t step = 1; step <= totalTestSteps(requested); ++step) {
    const float speed = testStepSpeed(requested, step);
    if (!isfinite(mphToVoltage(speed))) {
      const String message =
          "The requested " + String(speed, 3) +
          " mph is outside the DAC's 0-10 V output range. "
          "Adjust the sweep speeds before starting.";
      sendError(request, 400, message.c_str());
      return;
    }
  }
  if (!isAdsConnected()) {
    sendError(request, 503, "ADS1115 is not available");
    return;
  }
  if (!lockState()) {
    sendError(request, 503, "Test state is unavailable");
    return;
  }
  if (testRunning) {
    unlockState();
    sendError(request, 409, "A test is already running");
    return;
  }
  if (findTeam(requested.team) == nullptr || currentTeam != requested.team) {
    unlockState();
    sendError(request, 400, "Select an existing team before starting a test");
    return;
  }
  requested.calibrationMode =
      calibrationModeForObject(*findTeam(requested.team), requested.airfoil);
  if (!amplifierCalibrationLoaded(true) ||
      !amplifierCalibrationLoaded(false)) {
    unlockState();
    sendError(
        request, 409,
        "Amplifier calibration is required before starting a test. Enable Internal Testing and complete the amplifier calibration sweep.");
    return;
  }
  if (!Config::TunnelHardwareControlEnabled ||
      !Config::TunnelSafetyPrerequisitesVerified ||
      !Config::TunnelSafeStopVerified) {
    unlockState();
    sendError(
        request, 503,
        "Real wind-tunnel testing is locked until hardware control and safe-stop prerequisites are verified in Config.h.");
    return;
  }

  const char *controlError = nullptr;
  if (!setWindTunnelTargetSpeed(requested.setpointMph, &controlError) ||
      !startWindTunnelControl(&controlError)) {
    unlockState();
    sendError(request, 400,
              controlError != nullptr ? controlError
                                      : "Wind tunnel control could not start.");
    return;
  }

  requested.displayOffsets =
      displayOffsetsForObject(findTeam(requested.team), requested.airfoil);
  settings = requested;
  // Allocate once rather than growing a vector mid-test. Keep heap available
  // for Wi-Fi and WebSocket traffic, and do not overwrite an active CSV export.
  if (!testSamples.unique()) {
    testSamples.reset();
    constexpr uint32_t HeapReserveBytes = 48U * 1024U;
    const uint32_t freeHeap = ESP.getFreeHeap();
    const size_t availableBytes = min(
        ESP.getMaxAllocHeap(),
        freeHeap > HeapReserveBytes ? freeHeap - HeapReserveBytes : 0U);
    testSampleCapacity = min(static_cast<size_t>(Config::MaxCsvSamples),
                             availableBytes / sizeof(TestSample));
    if (testSampleCapacity > 0) {
      auto *buffer = new (std::nothrow) TestSample[testSampleCapacity];
      if (buffer != nullptr) {
        testSamples.reset(buffer, std::default_delete<TestSample[]>());
      } else {
        testSampleCapacity = 0;
      }
    }
  }
  testSampleCount = 0;
  testSamplesTruncated = false;
  incrementResultCount = 0;
  resetSteadyStateTracking(true);
  testControlError = "";
  lastMeasurementHeartbeatAt = 0;
  testRunning = true;
  testCompleted = false;
  testStartedAt = millis();
  speedStepStartedAt = testStartedAt;
  lastSampleAt = testStartedAt - (1000U / settings.sampleRateHz);
  testStartSequence = getMeasurementValues().sequence;
  lastLoggedSequence = testStartSequence;
  unlockState();

  JsonDocument response;
  addTestProgress(response, requested, true, true, false);
  response["stabilizationSeconds"] = requested.stabilizationSeconds;
  response["tunnelSettleSeconds"] = requested.tunnelSettleSeconds;
  response["setpoint"] = requested.setpointMph;
  response["controlError"] = "";
  addTunnelStatus(response);
  sendJson(request, 200, response);
}

void handleStart(AsyncWebServerRequest *request, uint8_t *body, size_t length,
                 size_t index, size_t total) {
  if (total > MaxStartRequestBytes) {
    sendError(request, 400, "Invalid or oversized request body");
    return;
  }

  auto *buffer = static_cast<StartRequestBody *>(request->_tempObject);
  if (index == 0) {
    free(buffer);
    request->_tempObject = nullptr;
    buffer = static_cast<StartRequestBody *>(
        calloc(1, sizeof(StartRequestBody)));
    if (buffer == nullptr) {
      request->_tempObject = nullptr;
      sendError(request, 503, "Could not buffer the start request");
      return;
    }
    buffer->total = total;
    request->_tempObject = buffer;
  }
  if (buffer == nullptr || total != buffer->total ||
      index != buffer->received || length > total - buffer->received) {
    free(buffer);
    request->_tempObject = nullptr;
    sendError(request, 400, "Invalid or incomplete request body");
    return;
  }

  memcpy(buffer->data + index, body, length);
  buffer->received += length;
  if (buffer->received < buffer->total) {
    return;
  }

  request->_tempObject = nullptr;
  handleStartBody(request, buffer->data, buffer->received);
  free(buffer);
}

void handleStop(AsyncWebServerRequest *request) {
  if (!lockState()) {
    sendError(request, 503, "Test state is unavailable");
    return;
  }
  testRunning = false;
  testCompleted = false;
  testControlError = "";
  const TestSettings current = settings;
  const bool hasData = testSampleCount > 0;
  const char *error = nullptr;
  const bool stopped = stopWindTunnelControl(&error);
  unlockState();

  JsonDocument response;
  addTestProgress(response, current, false, hasData, false);
  addTunnelStatus(response);
  if (!stopped) {
    response["error"] = error != nullptr ? error : "Tunnel safe-stop failed.";
  }
  sendJson(request, stopped ? 200 : 503, response);
}

void handleSkipIncrement(AsyncWebServerRequest *request) {
  if (!lockState()) {
    sendError(request, 503, "Test state is unavailable");
    return;
  }
  const auto *step = request->getParam("step");
  if (!testRunning ||
      (step != nullptr && step->value() != String(settings.stepIndex))) {
    unlockState();
    sendError(request, 409, "The selected increment is no longer active");
    return;
  }

  recordIncrementResult(IncrementOutcome::Skipped);
  advanceTestSpeed();

  JsonDocument response;
  addTestProgress(response, settings, testRunning, testSampleCount > 0,
                  testCompleted);
  response["controlError"] = testControlError;
  unlockState();
  sendJson(request, 200, response);
}

void handleTunnelSetSpeed(AsyncWebServerRequest *request, uint8_t *body,
                          size_t length, size_t index, size_t total) {
  if (index != 0 || length != total || total > 1024) {
    sendError(request, 400, "Invalid or oversized request body");
    return;
  }

  JsonDocument document;
  if (deserializeJson(document, body, length)) {
    sendError(request, 400, "Request body must be valid JSON");
    return;
  }

  const float mph = document["targetSpeedMph"] | -1.0f;
  const char *error = nullptr;
  if (!setWindTunnelTargetSpeed(mph, &error)) {
    sendError(request, 400, error != nullptr ? error : "Invalid target speed.");
    return;
  }

  JsonDocument response;
  addTunnelStatus(response);
  sendJson(request, 200, response);
}

void handleTunnelStart(AsyncWebServerRequest *request) {
  const char *error = nullptr;
  if (!startWindTunnelControl(&error)) {
    sendError(request, 409,
              error != nullptr ? error : "Wind tunnel control could not start.");
    return;
  }

  JsonDocument response;
  addTunnelStatus(response);
  sendJson(request, 200, response);
}

void handleTunnelStop(AsyncWebServerRequest *request) {
  if (!lockState()) {
    sendError(request, 503, "Test state is unavailable");
    return;
  }
  if (testRunning) {
    unlockState();
    sendError(request, 409, "Use End Test to stop an active speed sweep.");
    return;
  }
  const char *error = nullptr;
  const bool stopped = stopWindTunnelControl(&error);
  unlockState();

  JsonDocument response;
  addTunnelStatus(response);
  if (!stopped) {
    response["error"] = error != nullptr ? error : "Tunnel safe-stop failed.";
  }
  sendJson(request, stopped ? 200 : 503, response);
}

void handleDacBenchOutput(AsyncWebServerRequest *request, uint8_t *body,
                          size_t length, size_t index, size_t total) {
  if (index != 0 || length != total || total > 1024) {
    sendError(request, 400, "Invalid or oversized request body");
    return;
  }

  JsonDocument document;
  if (deserializeJson(document, body, length)) {
    sendError(request, 400, "Request body must be valid JSON");
    return;
  }

  const float voltage = document["voltage"] | -1.0f;
  const char *error = nullptr;
  if (!setDACBenchTestVoltage(voltage, &error)) {
    sendError(request, 409,
              error != nullptr ? error : "DAC bench command was rejected.");
    return;
  }
  JsonDocument response;
  addTunnelStatus(response);
  sendJson(request, 200, response);
}

void handleDacBenchStop(AsyncWebServerRequest *request) {
  const char *error = nullptr;
  if (!stopDACBenchTest(&error)) {
    sendError(request, 409,
              error != nullptr ? error : "DAC bench stop command failed.");
    return;
  }
  JsonDocument response;
  addTunnelStatus(response);
  sendJson(request, 200, response);
}

void handleAmplifierCalibration(AsyncWebServerRequest *request) {
  if (!lockState()) {
    sendError(request, 503, "Amplifier calibration state is unavailable");
    return;
  }
  JsonDocument response;
  response["calibrationLoaded"] =
      amplifierCalibrationLoaded(true) && amplifierCalibrationLoaded(false);
  response["inputOffsetMillivolts"] =
      amplifierInputOffsetVolts * 1000.0f;
  response["dividerRatio"] = AmplifierCalibration::DividerRatio;
  response["pointCount"] = AmplifierCalibration::DacCalibrationPointCount;
  response["dacVoltageStep"] =
      AmplifierCalibration::DacCalibrationVoltageStep;
  response["settleDurationMs"] =
      AmplifierCalibration::AmplifierSettleDurationMs;
  response["averageDurationMs"] =
      AmplifierCalibration::AmplifierAverageDurationMs;
  response["minimumAverageSamples"] =
      AmplifierCalibration::MinimumAverageSamples;
  JsonArray lift = response["lift"].to<JsonArray>();
  JsonArray drag = response["drag"].to<JsonArray>();
  for (const AmplifierCalibration::Point &point : liftAmplifierCalibration) {
    JsonObject item = lift.add<JsonObject>();
    item["inputVolts"] = point.inputVolts;
    item["adcOutputVolts"] = point.adcOutputVolts;
  }
  for (const AmplifierCalibration::Point &point : dragAmplifierCalibration) {
    JsonObject item = drag.add<JsonObject>();
    item["inputVolts"] = point.inputVolts;
    item["adcOutputVolts"] = point.adcOutputVolts;
  }
  unlockState();
  sendJson(request, 200, response);
}

void handleSaveAmplifierInputOffset(AsyncWebServerRequest *request,
                                   uint8_t *body, size_t length,
                                   size_t index, size_t total) {
  if (index != 0 || length != total || total > 1024) {
    sendError(request, 400, "Invalid or oversized request body");
    return;
  }
  JsonDocument document;
  if (deserializeJson(document, body, length)) {
    sendError(request, 400, "Request body must be valid JSON");
    return;
  }
  const float offsetMillivolts =
      document["inputOffsetMillivolts"] | NAN;
  if (!isfinite(offsetMillivolts) || fabsf(offsetMillivolts) > 10000.0f) {
    sendError(request, 400,
              "Amplifier input offset must be between -10000 and 10000 mV.");
    return;
  }
  if (!lockState()) {
    sendError(request, 503, "Amplifier calibration state is unavailable");
    return;
  }
  if (testRunning || getWindTunnelControlStatus().running) {
    unlockState();
    sendError(request, 409,
              "Stop the active test before changing amplifier calibration.");
    return;
  }
  if (!amplifierCalibrationLoaded(true) ||
      !amplifierCalibrationLoaded(false)) {
    unlockState();
    sendError(request, 409,
              "Complete amplifier calibration before setting its input offset.");
    return;
  }
  const float offsetVolts = offsetMillivolts / 1000.0f;
  if (!writeAmplifierCalibration(liftAmplifierCalibration,
                                 dragAmplifierCalibration, offsetVolts)) {
    unlockState();
    sendError(request, 500,
              "Could not save amplifier input offset to SPIFFS.");
    return;
  }
  amplifierInputOffsetVolts = offsetVolts;
  zeroCapture.interrupted = true;
  unlockState();

  JsonDocument response;
  response["inputOffsetMillivolts"] = offsetMillivolts;
  sendJson(request, 200, response);
}

void handleSaveAmplifierCalibration(AsyncWebServerRequest *request,
                                    uint8_t *body, size_t length,
                                    size_t index, size_t total) {
  if (index != 0 || length != total || total > 8192) {
    sendError(request, 400, "Invalid or oversized request body");
    return;
  }
  JsonDocument document;
  if (deserializeJson(document, body, length)) {
    sendError(request, 400, "Request body must be valid JSON");
    return;
  }
  if (!document["inputOffsetMillivolts"].isNull() &&
      !document["points"].is<JsonArray>()) {
    // Older dashboards may submit offset-only payloads to this endpoint.
    handleSaveAmplifierInputOffset(request, body, length, 0, length);
    return;
  }
  JsonArrayConst entries = document["points"].as<JsonArrayConst>();
  if (entries.isNull() ||
      entries.size() != AmplifierCalibration::DacCalibrationPointCount) {
    sendError(request, 400,
              "Provide exactly 11 amplifier calibration measurements.");
    return;
  }

  std::vector<AmplifierCalibration::Point> liftPoints;
  std::vector<AmplifierCalibration::Point> dragPoints;
  liftPoints.reserve(entries.size());
  dragPoints.reserve(entries.size());
  size_t pointIndex = 0;
  for (JsonObjectConst item : entries) {
    const float expectedDacVoltage =
        static_cast<float>(pointIndex) *
        AmplifierCalibration::DacCalibrationVoltageStep;
    const float dacVoltage = item["dacVoltage"] | NAN;
    const float liftOutput = item["liftAdcOutputVolts"] | NAN;
    const float dragOutput = item["dragAdcOutputVolts"] | NAN;
    const int sampleCount = item["sampleCount"] | 0;
    if (!isfinite(dacVoltage) ||
        fabsf(dacVoltage - expectedDacVoltage) > 0.001f ||
        !isfinite(liftOutput) || !isfinite(dragOutput) ||
        sampleCount < AmplifierCalibration::MinimumAverageSamples) {
      sendError(request, 400,
                "Each point must contain at least five valid ADS1115 pairs across the 0–10 V, 1 V-step sweep.");
      return;
    }
    const float calculatedInput =
        dacVoltage * AmplifierCalibration::DividerRatio;
    liftPoints.push_back({calculatedInput, liftOutput});
    dragPoints.push_back({calculatedInput, dragOutput});
    ++pointIndex;
  }
  CalibrationPolynomial liftFit;
  CalibrationPolynomial dragFit;
  if (!validAmplifierCalibration(liftPoints.data(), liftPoints.size()) ||
      !validAmplifierCalibration(dragPoints.data(), dragPoints.size()) ||
      !fitAmplifierLine(liftPoints.data(), liftPoints.size(), liftFit) ||
      !fitAmplifierLine(dragPoints.data(), dragPoints.size(), dragFit)) {
    sendError(request, 400,
              "Amplifier measurements must produce a positive linear response.");
    return;
  }

  if (!lockState()) {
    sendError(request, 503, "Amplifier calibration state is unavailable");
    return;
  }
  if (!writeAmplifierCalibration(liftPoints, dragPoints,
                                 amplifierInputOffsetVolts)) {
    unlockState();
    sendError(request, 500, "Could not persist amplifier calibration to SPIFFS.");
    return;
  }
  liftAmplifierCalibration = liftPoints;
  dragAmplifierCalibration = dragPoints;
  zeroCapture.interrupted = true;
  unlockState();

  JsonDocument response;
  response["calibrationLoaded"] = true;
  response["pointCount"] = liftPoints.size();
  sendJson(request, 200, response);
}

void handleTunnelStatus(AsyncWebServerRequest *request) {
  JsonDocument response;
  addTunnelStatus(response);
  sendJson(request, 200, response);
}

void handleRawInputs(AsyncWebServerRequest *request) {
  const LoadCellReadings readings = getLoadCellReadings();
  JsonDocument response;
  response["adsAvailable"] = isAdsConnected();
  response["adsError"] = getAdsError();
  response["sequence"] = readings.sequence;
  response["liftValid"] = readings.lift.valid;
  response["liftRaw"] = readings.lift.raw;
  response["liftVolts"] = readings.lift.volts;
  response["dragValid"] = readings.drag.valid;
  response["dragRaw"] = readings.drag.raw;
  response["dragVolts"] = readings.drag.volts;
  sendJson(request, 200, response);
}

void broadcastRealtimeInputs() {
  if (realtimeInputSocket.count() == 0) return;

  const uint32_t now = millis();
  if (now - lastRealtimeInputSentAt < RealtimeInputSendIntervalMs) return;
  lastRealtimeInputSentAt = now;
  if (!realtimeInputSocket.availableForWriteAll()) return;

  const LoadCellReadings readings = getLoadCellReadings();
  const bool adsAvailable = isAdsConnected();
  JsonDocument response;
  response["adsAvailable"] = adsAvailable;
  response["adsError"] = getAdsError();
  response["sequence"] = readings.sequence;
  response["liftValid"] = readings.lift.valid;
  response["liftRaw"] = readings.lift.raw;
  response["liftVolts"] = readings.lift.volts;
  response["dragValid"] = readings.drag.valid;
  response["dragRaw"] = readings.drag.raw;
  response["dragVolts"] = readings.drag.volts;
  String calibrationTeam;
  String calibrationObject;
  bool forceCalibrationReadyForRealtime = false;
  bool forceDisplayRequested = false;
  bool calculateCalibratedForce = false;
  float liftForceNewtons = NAN;
  float dragForceNewtons = NAN;
  double liftAmplifierInputVolts = NAN;
  double dragAmplifierInputVolts = NAN;
  ForceDisplayOffsets offsets;
  if (lockState()) {
    calibrationTeam =
        realtimeSelectionReceived ? realtimeCalibrationTeam : currentTeam;
    calibrationObject = realtimeCalibrationObject;
    const TeamRecord *team = findTeam(calibrationTeam);
    forceCalibrationReadyForRealtime =
        forceCalibrationReady(team, calibrationObject);
    forceDisplayRequested = realtimeForceEnabled;
    const MeasurementValues values = getMeasurementValues();
    const bool fresh = adsAvailable && values.hasSample &&
        millis() - values.sampledAtMs <= 1000U;
    const ForceVoltage liftVoltage = inferForceVoltage(fresh ? values.liftVolts : NAN, true);
    const ForceVoltage dragVoltage = inferForceVoltage(fresh ? values.dragVolts : NAN, false);
    liftAmplifierInputVolts = liftVoltage.inferredVolts;
    dragAmplifierInputVolts = dragVoltage.inferredVolts;
    calculateCalibratedForce = realtimeForceEnabled &&
        forceCalibrationReadyForRealtime && fresh;
    if (calculateCalibratedForce) {
      offsets = displayOffsetsForObject(team, calibrationObject);
      liftForceNewtons = calibratedForceNewtons(
          team, calibrationObject, liftVoltage, true) + offsets.lift;
      dragForceNewtons = calibratedForceNewtons(
          team, calibrationObject, dragVoltage, false) + offsets.drag;
    }
    unlockState();
  }
  response["calibrationTeam"] = calibrationTeam;
  response["calibrationObject"] = calibrationObject;
  response["forceCalibrationReady"] = forceCalibrationReadyForRealtime;
  response["calibratedForceRequested"] = forceDisplayRequested;
  response["liftForceOffsetNewtons"] = offsets.lift;
  response["dragForceOffsetNewtons"] = offsets.drag;
  if (isfinite(liftAmplifierInputVolts)) {
    response["liftAmplifierInputVolts"] = liftAmplifierInputVolts;
  } else {
    response["liftAmplifierInputVolts"] = nullptr;
  }
  if (isfinite(dragAmplifierInputVolts)) {
    response["dragAmplifierInputVolts"] = dragAmplifierInputVolts;
  } else {
    response["dragAmplifierInputVolts"] = nullptr;
  }
  if (calculateCalibratedForce) {
    if (isfinite(liftForceNewtons)) {
      response["liftForceNewtons"] = liftForceNewtons;
    } else {
      response["liftForceNewtons"] = nullptr;
    }
    if (isfinite(dragForceNewtons)) {
      response["dragForceNewtons"] = dragForceNewtons;
    } else {
      response["dragForceNewtons"] = nullptr;
    }
  }

  String message;
  serializeJson(response, message);
  realtimeInputSocket.textAll(message);
}

void handleI2cScan(AsyncWebServerRequest *request) {
  const bool dacInitialized = initializeDAC();
  const I2cBusScanResult adsDisplayScan = scanI2cBus(Wire);
  I2cBusScanResult dacScan{};
  const bool dacBusReady = scanDACI2cBus(dacScan);
  const uint8_t displayAddress =
      getIpDisplayI2cAddress() == 0 ? Config::DisplayI2cAddress
                                    : getIpDisplayI2cAddress();

  JsonDocument response;
  response["scanRange"] = "0x03-0x77";
  response["adsExpectedAddress"] = Config::AdsAddress;
  response["adsExpectedFound"] =
      scanContainsAddress(adsDisplayScan, Config::AdsAddress);
  response["dacExpectedAddress"] = Config::DacI2cAddress;
  response["dacExpectedFound"] =
      scanContainsAddress(dacScan, Config::DacI2cAddress);
  response["displayAddress"] = displayAddress;
  response["displayAddressFound"] =
      scanContainsAddress(adsDisplayScan, displayAddress);
  response["dacInitialized"] = dacInitialized;
  response["displayInitialized"] = isIpDisplayInitialized();
  response["dacOutputReadbackAvailable"] = false;
  JsonObject adsDisplayBus = response["adsDisplayBus"].to<JsonObject>();
  addI2cScanResult(adsDisplayBus, adsDisplayScan, Config::I2cSdaPin,
                   Config::I2cSclPin);
  JsonObject dacBus = response["dacBus"].to<JsonObject>();
  addI2cScanResult(dacBus, dacScan, Config::DacI2cSdaPin,
                   Config::DacI2cSclPin);
  if (!dacBusReady) {
    response["dacBus"]["ready"] = false;
  }
  sendJson(request, 200, response);
}

void handleCalibration(AsyncWebServerRequest *request) {
  const String object = request->hasParam("object")
                            ? request->getParam("object")->value()
                            : "NACA 4424";
  if (!validCalibrationObject(object)) {
    sendError(request, 400, "Select a supported test object");
    return;
  }
  if (!lockState()) {
    sendError(request, 503, "Calibration state is unavailable");
    return;
  }
  const TeamRecord *team = findTeam(currentTeam);
  const std::vector<CalibrationPoint> *points =
      team != nullptr ? calibrationForObject(*team, object) : nullptr;
  const String mode =
      team != nullptr ? calibrationModeForObject(*team, object) : "standard";
  JsonDocument response;
  response["team"] = currentTeam;
  response["object"] = object;
  response["mode"] = mode;
  writeDisplayOffsets(response.as<JsonObject>(), displayOffsetsForObject(team, object));
  response["calibrationLoaded"] =
      points != nullptr && validCalibration(*points);
  response["forceCalibrationReady"] = forceCalibrationReady(team, object);
  response["liftCalibrationLoaded"] = points && hasCalibrationChannel(*points, true);
  response["dragCalibrationLoaded"] = points && hasCalibrationChannel(*points, false);
  response["liftAmplifierCalibrationLoaded"] =
      amplifierCalibrationLoaded(true);
  response["dragAmplifierCalibrationLoaded"] =
      amplifierCalibrationLoaded(false);
  if (points != nullptr) {
    JsonArray pointArray = response["points"].to<JsonArray>();
    for (const CalibrationPoint &point : *points) {
      JsonObject item = pointArray.add<JsonObject>();
      item["weightGrams"] = point.weightGrams;
      item["liftVolts"] = point.liftVolts;
      item["dragVolts"] = point.dragVolts;
    }
  }
  unlockState();
  sendJson(request, 200, response);
}

void handleSaveCalibration(AsyncWebServerRequest *request, JsonVariant &document) {
  const String object = document["object"] | "";
  const String mode = document["mode"] | "standard";
  const String channels = document["channels"] | "both";
  const String expectedTeam = document["team"] | "";
  const bool copySaved = document["copySavedToOtherObject"] | false;
  const bool zeroOffsets = document["zeroDisplayOffsets"] | false;
  const uint32_t captureId = document["zeroCaptureId"] | 0U;
  const bool manualOffsets = document["displayOffsets"].is<JsonObject>();
  const bool saveOffsets = zeroOffsets || manualOffsets;
  const float liftOffset = document["displayOffsets"]["lift"] | NAN;
  const float dragOffset = document["displayOffsets"]["drag"] | NAN;
  const bool saveLift = channels == "lift" || channels == "both";
  const bool saveDrag = channels == "drag" || channels == "both";
  if (!validCalibrationObject(object) ||
      (!copySaved && !saveOffsets &&
       (!validCalibrationMode(mode) || (!saveLift && !saveDrag)))) {
    sendError(request, 400, "Select a valid object, calibration method and channel");
    return;
  }
  if (zeroOffsets && (copySaved || manualOffsets || (!saveLift && !saveDrag))) {
    sendError(request, 400, "Select Lift, Drag, or Both to set zero.");
    return;
  }
  if (manualOffsets && (copySaved || !isfinite(liftOffset) || !isfinite(dragOffset))) {
    sendError(request, 400, "Enter a finite display offset in newtons for each channel.");
    return;
  }

  std::vector<CalibrationPoint> points;
  if (!copySaved && !saveOffsets) {
    JsonArrayConst entries = document["points"].as<JsonArrayConst>();
    if (entries.size() < 2 || entries.size() > MaxObjectCalibrationRows) {
      sendError(request, 400, "Enter between 2 and 51 points per selected channel");
      return;
    }
    points.reserve(entries.size());
    for (JsonObjectConst entry : entries) {
      points.push_back({entry["weightGrams"] | NAN,
                        saveLift ? (entry["liftVolts"] | NAN) : NAN,
                        saveDrag ? (entry["dragVolts"] | NAN) : NAN});
    }
    CalibrationLine line;
    if (!validCalibration(points) ||
        (saveLift && !fitCalibrationLine(points, true, line)) ||
        (saveDrag && !fitCalibrationLine(points, false, line))) {
      sendError(request, 400,
                "Each selected channel needs 2 to 51 varying voltage readings within range, with weights spanning zero.");
      return;
    }
  }

  if (!lockState()) {
    sendError(request, 503, "Calibration state is unavailable");
    return;
  }
  if (testRunning || (!expectedTeam.isEmpty() && expectedTeam != currentTeam)) {
    unlockState();
    sendError(request, 409, "End any active test and verify the selected team before changing calibration.");
    return;
  }
  if (zeroOffsets && captureId == 0) {
    if (currentTeam.isEmpty()) {
      unlockState();
      sendError(request, 409, "Select a team before setting zero.");
      return;
    }
    const MeasurementValues values = getMeasurementValues();
    if (!isAdsConnected() || !values.hasSample ||
        millis() - values.sampledAtMs > 1000U) {
      unlockState();
      sendError(request, 503, "Wait for fresh load-cell readings before setting zero.");
      return;
    }
    const TeamRecord *team = findTeam(currentTeam);
    if ((saveLift && !isfinite(zeroCaptureForceNewtons(team, object, values.liftVolts, true))) ||
        (saveDrag && !isfinite(zeroCaptureForceNewtons(team, object, values.dragVolts, false)))) {
      unlockState();
      sendError(request, 409, "The selected channels need valid amplifier and force calibration before setting zero.");
      return;
    }
    zeroCapture = ZeroCapture{};
    if (++nextZeroCaptureId == 0) ++nextZeroCaptureId;
    zeroCapture.id = nextZeroCaptureId;
    zeroCapture.startedAt = millis();
    zeroCapture.lastSampleAt = zeroCapture.startedAt;
    zeroCapture.lastSequence = values.sequence;
    zeroCapture.team = currentTeam;
    zeroCapture.object = object;
    zeroCapture.channels = channels;
    JsonDocument response;
    response["zeroCaptureId"] = zeroCapture.id;
    response["captureDurationMs"] = ZeroCaptureDurationMs;
    unlockState();
    sendJson(request, 200, response);
    return;
  }
  std::vector<TeamRecord> updatedTeams = teams;
  TeamRecord *updated = nullptr;
  for (TeamRecord &team : updatedTeams) {
    if (team.name == currentTeam) {
      updated = &team;
      break;
    }
  }
  if (updated == nullptr) {
    unlockState();
    sendError(request, 409, "Create or select a team before calibrating");
    return;
  }

  const String destination = !copySaved ? object
      : object == "NACA 4424" ? "NACA 6412" : "NACA 4424";
  const String savedMode = calibrationModeForObject(*updated, object);
  auto &objectPoints = *calibrationForObject(*updated, object);
  auto &destinationPoints = *calibrationForObject(*updated, destination);
  if (zeroOffsets) {
    const uint32_t elapsed = millis() - zeroCapture.startedAt;
    if (captureId != zeroCapture.id || zeroCapture.team != currentTeam ||
        zeroCapture.object != object || zeroCapture.channels != channels ||
        elapsed < ZeroCaptureDurationMs || elapsed > ZeroCaptureDurationMs + 15000U) {
      unlockState();
      sendError(request, 409, "Zero capture is not ready or has expired. Try Set Zero again.");
      return;
    }
    if (zeroCapture.interrupted || zeroCapture.count < 20 ||
        zeroCapture.lastSampleAt - zeroCapture.startedAt < ZeroCaptureDurationMs - 1000U) {
      unlockState();
      sendError(request, 503, "Zero capture was interrupted or did not receive enough readings. Try again.");
      return;
    }
    ForceDisplayOffsets &offsets = displayOffsetsForObject(*updated, object);
    if (saveLift) offsets.lift = -zeroCapture.liftForceSum / zeroCapture.count;
    if (saveDrag) offsets.drag = -zeroCapture.dragForceSum / zeroCapture.count;
  } else if (manualOffsets) {
    ForceDisplayOffsets &offsets = displayOffsetsForObject(*updated, object);
    offsets.lift = liftOffset;
    offsets.drag = dragOffset;
  } else if (copySaved) {
    if (objectPoints.empty()) {
      unlockState();
      sendError(request, 409, "Save calibration for this object before syncing.");
      return;
    }
    destinationPoints = objectPoints;
    displayOffsetsForObject(*updated, destination) =
        displayOffsetsForObject(*updated, object);
  } else {
    const bool keepOther = (!saveLift && hasCalibrationChannel(objectPoints, true)) ||
                           (!saveDrag && hasCalibrationChannel(objectPoints, false));
    if (keepOther && savedMode != mode) {
      unlockState();
      sendError(request, 409,
                "Both channels on an object share a calibration method. Select Both to change the method.");
      return;
    }
    if (keepOther) {
      for (const CalibrationPoint &old : objectPoints) {
        const float voltage = saveLift ? old.dragVolts : old.liftVolts;
        if (isnan(voltage)) continue;
        bool merged = false;
        for (CalibrationPoint &point : points) {
          float &other = saveLift ? point.dragVolts : point.liftVolts;
          if (point.weightGrams == old.weightGrams && isnan(other)) {
            other = voltage;
            merged = true;
            break;
          }
        }
        if (!merged) points.push_back({old.weightGrams,
                                       saveLift ? NAN : voltage,
                                       saveDrag ? NAN : voltage});
      }
    }
    destinationPoints = std::move(points);
  }
  if (!saveOffsets) {
    setCalibrationModeForObject(*updated, destination, copySaved ? savedMode : mode);
  }
  if (!writeStationData(updatedTeams, currentTeam)) {
    unlockState();
    sendError(request, 500, "Could not save calibration data to ESP32 storage");
    return;
  }
  JsonDocument response;
  response["team"] = currentTeam;
  response["object"] = destination;
  response["mode"] = calibrationModeForObject(*updated, destination);
  response["calibrationLoaded"] = !destinationPoints.empty();
  writeDisplayOffsets(response.as<JsonObject>(), displayOffsetsForObject(updated, destination));
  response["forceCalibrationReady"] = forceCalibrationReady(updated, destination);
  if (zeroOffsets) zeroCapture.id = 0;
  if (!saveOffsets && zeroCapture.team == currentTeam &&
      zeroCapture.object == destination) zeroCapture.interrupted = true;
  teams.swap(updatedTeams);
  unlockState();
  sendJson(request, 200, response);
}

void handleTeams(AsyncWebServerRequest *request) {
  if (!lockState()) {
    sendError(request, 503, "Team data is unavailable");
    return;
  }
  JsonDocument response;
  response["currentTeam"] = currentTeam;
  JsonArray teamArray = response["teams"].to<JsonArray>();
  for (const TeamRecord &team : teams) {
    JsonObject item = teamArray.add<JsonObject>();
    item["name"] = team.name;
    item["calibrationLoaded"] =
        validCalibration(team.calibration4424) ||
        validCalibration(team.calibration6412);
  }
  unlockState();
  sendJson(request, 200, response);
}

void handleCreateTeam(AsyncWebServerRequest *request, uint8_t *body,
                      size_t length, size_t index, size_t total) {
  if (index != 0 || length != total || total > 1024) {
    sendError(request, 400, "Invalid or oversized request body");
    return;
  }
  JsonDocument document;
  if (deserializeJson(document, body, length)) {
    sendError(request, 400, "Request body must be valid JSON");
    return;
  }
  const char *nameInput = document["name"] | "";
  String name(nameInput);
  name.trim();
  if (name.isEmpty() || name.length() > MaxTeamNameLength) {
    sendError(request, 400, "Team name must contain 1 to 32 characters");
    return;
  }
  for (size_t i = 0; i < name.length(); ++i) {
    if (static_cast<uint8_t>(name[i]) < 32) {
      sendError(request, 400, "Team name contains an invalid character");
      return;
    }
  }
  if (!lockState()) {
    sendError(request, 503, "Team data is unavailable");
    return;
  }
  if (testRunning) {
    unlockState();
    sendError(request, 409, "Stop the test before creating a team");
    return;
  }
  if (teams.size() >= MaxTeams) {
    unlockState();
    sendError(request, 409, "The ESP32 team storage limit has been reached");
    return;
  }
  if (findTeam(name) != nullptr) {
    unlockState();
    sendError(request, 409, "A team with that name already exists");
    return;
  }
  std::vector<TeamRecord> updatedTeams = teams;
  updatedTeams.push_back({name, {}, {}});
  if (!writeStationData(updatedTeams, name)) {
    unlockState();
    sendError(request, 500, "Could not save team data to ESP32 storage");
    return;
  }
  teams = updatedTeams;
  currentTeam = name;
  unlockState();
  JsonDocument response;
  response["currentTeam"] = name;
  sendJson(request, 201, response);
}

void handleSelectTeam(AsyncWebServerRequest *request, uint8_t *body,
                      size_t length, size_t index, size_t total) {
  if (index != 0 || length != total || total > 1024) {
    sendError(request, 400, "Invalid or oversized request body");
    return;
  }
  JsonDocument document;
  if (deserializeJson(document, body, length)) {
    sendError(request, 400, "Request body must be valid JSON");
    return;
  }
  const char *name = document["name"] | "";
  if (!lockState()) {
    sendError(request, 503, "Team data is unavailable");
    return;
  }
  if (testRunning) {
    unlockState();
    sendError(request, 409, "Stop the test before changing teams");
    return;
  }
  if (findTeam(String(name)) == nullptr) {
    unlockState();
    sendError(request, 404, "Team does not exist");
    return;
  }
  if (!writeStationData(teams, String(name))) {
    unlockState();
    sendError(request, 500, "Could not save the selected team to ESP32 storage");
    return;
  }
  currentTeam = name;
  unlockState();
  JsonDocument response;
  response["currentTeam"] = name;
  sendJson(request, 200, response);
}

void handleCalibrationDataExport(AsyncWebServerRequest *request) {
  if (!lockState()) {
    sendError(request, 503, "Calibration data is unavailable");
    return;
  }
  JsonDocument response;
  response["schemaVersion"] = 1;
  response["currentTeam"] = currentTeam;
  JsonArray teamArray = response["teams"].to<JsonArray>();
  const char *objects[] = {"NACA 4424", "NACA 6412"};
  for (const TeamRecord &team : teams) {
    JsonObject teamItem = teamArray.add<JsonObject>();
    teamItem["name"] = team.name;
    JsonArray calibrations = teamItem["calibrations"].to<JsonArray>();
    for (const char *objectName : objects) {
      const String object(objectName);
      JsonObject calibration = calibrations.add<JsonObject>();
      calibration["object"] = object;
      calibration["mode"] = calibrationModeForObject(team, object);
      writeDisplayOffsets(calibration, displayOffsetsForObject(&team, object));
      JsonArray points = calibration["points"].to<JsonArray>();
      const std::vector<CalibrationPoint> *entries =
          calibrationForObject(team, object);
      for (const CalibrationPoint &point : *entries) {
        JsonObject item = points.add<JsonObject>();
        item["weightGrams"] = point.weightGrams;
        item["liftVolts"] = point.liftVolts;
        item["dragVolts"] = point.dragVolts;
      }
    }
  }
  JsonObject amplifier = response["amplifierCalibration"].to<JsonObject>();
  amplifier["inputOffsetMillivolts"] =
      amplifierInputOffsetVolts * 1000.0f;
  JsonArray lift = amplifier["lift"].to<JsonArray>();
  JsonArray drag = amplifier["drag"].to<JsonArray>();
  for (const AmplifierCalibration::Point &point : liftAmplifierCalibration) {
    JsonObject item = lift.add<JsonObject>();
    item["inputVolts"] = point.inputVolts;
    item["adcOutputVolts"] = point.adcOutputVolts;
  }
  for (const AmplifierCalibration::Point &point : dragAmplifierCalibration) {
    JsonObject item = drag.add<JsonObject>();
    item["inputVolts"] = point.inputVolts;
    item["adcOutputVolts"] = point.adcOutputVolts;
  }
  unlockState();
  sendJson(request, 200, response);
}

void handleCalibrationDataImportBody(AsyncWebServerRequest *request,
                                     uint8_t *body, size_t length) {
  if (length > MaxCalibrationBackupBytes) {
    sendError(request, 400,
              "Invalid or oversized calibration backup file.");
    return;
  }
  JsonDocument document;
  if (deserializeJson(document, body, length)) {
    sendError(request, 400,
              "Calibration backup must contain valid JSON.");
    return;
  }
  const JsonVariantConst schemaVersion = document["schemaVersion"];
  const bool hasTeams = document["teams"].is<JsonArray>();
  const bool hasAmplifier =
      document["amplifierCalibration"].is<JsonObject>();
  if ((!schemaVersion.isNull() &&
       (!schemaVersion.is<int>() || schemaVersion.as<int>() != 1)) ||
      (!document["teams"].isNull() && !hasTeams) ||
      (!document["amplifierCalibration"].isNull() && !hasAmplifier) ||
      (!hasTeams && !hasAmplifier)) {
    sendError(request, 400,
              "Unsupported or incomplete calibration backup.");
    return;
  }

  JsonArrayConst importedTeamArray =
      document["teams"].as<JsonArrayConst>();
  if (importedTeamArray.size() > MaxTeams) {
    sendError(request, 400, "Backup exceeds the 20-team storage limit.");
    return;
  }
  std::vector<TeamRecord> importedTeams;
  importedTeams.reserve(importedTeamArray.size());
  for (JsonObjectConst item : importedTeamArray) {
    String name = item["name"] | "";
    name.trim();
    if (name.isEmpty() || name.length() > MaxTeamNameLength) {
      sendError(request, 400,
                "Each imported team must have a valid name.");
      return;
    }
    for (size_t i = 0; i < name.length(); ++i) {
      if (static_cast<uint8_t>(name[i]) < 32) {
        sendError(request, 400, "A team name contains an invalid character.");
        return;
      }
    }
    for (const TeamRecord &existing : importedTeams) {
      if (existing.name == name) {
        sendError(request, 400,
                  "Backup contains duplicate team names.");
        return;
      }
    }

    TeamRecord team;
    team.name = name;
    const JsonVariantConst calibrationsValue = item["calibrations"];
    const JsonVariantConst legacyCalibrationValue = item["calibration"];
    if (!calibrationsValue.isNull()) {
      if (!calibrationsValue.is<JsonArrayConst>()) {
        sendError(request, 400,
                  "Team object calibrations must be an array.");
        return;
      }
      const JsonArrayConst calibrations =
          calibrationsValue.as<JsonArrayConst>();
      if (calibrations.size() > 2) {
        sendError(request, 400,
                  "A team may include at most two object calibrations.");
        return;
      }
      bool has4424 = false;
      bool has6412 = false;
      for (JsonObjectConst calibration : calibrations) {
        const String object = calibration["object"] | "";
        if (!validCalibrationObject(object)) {
          sendError(request, 400,
                    "Backup contains an unsupported test object.");
          return;
        }
        if ((object == "NACA 4424" && has4424) ||
            (object == "NACA 6412" && has6412)) {
          sendError(request, 400,
                    "A team contains duplicate object calibrations.");
          return;
        }
        has4424 = has4424 || object == "NACA 4424";
        has6412 = has6412 || object == "NACA 6412";
        const String mode = calibration["mode"] | "standard";
        const JsonVariantConst pointsValue = calibration["points"];
        if (!validCalibrationMode(mode) ||
            (!pointsValue.isNull() && !pointsValue.is<JsonArrayConst>())) {
          sendError(request, 400,
                    "Object calibration mode or points are invalid.");
          return;
        }
        std::vector<CalibrationPoint> *points =
            calibrationForObject(team, object);
        setCalibrationModeForObject(team, object, mode);
        displayOffsetsForObject(team, object) =
            readDisplayOffsets(calibration["displayOffsets"]);
        if (pointsValue.is<JsonArrayConst>()) {
          const JsonArrayConst entries = pointsValue.as<JsonArrayConst>();
          if (entries.size() > MaxObjectCalibrationRows) {
            sendError(request, 400,
                      "An object calibration exceeds its point limit.");
            return;
          }
          for (JsonObjectConst entry : entries) {
            points->push_back({entry["weightGrams"] | NAN,
                               entry["liftVolts"] | NAN,
                               entry["dragVolts"] | NAN});
          }
        }
        if (!points->empty() && !validCalibration(*points)) {
          sendError(request, 400,
                    "An object calibration cannot produce a linear fit.");
          return;
        }
      }
    } else if (!legacyCalibrationValue.isNull()) {
      if (!legacyCalibrationValue.is<JsonArrayConst>()) {
        sendError(request, 400,
                  "Legacy team calibration must be an array.");
        return;
      }
      const JsonArrayConst entries =
          legacyCalibrationValue.as<JsonArrayConst>();
      if (entries.size() > MaxCalibrationPoints) {
        sendError(request, 400,
                  "A legacy object calibration exceeds 51 points.");
        return;
      }
      for (JsonObjectConst entry : entries) {
        team.calibration4424.push_back({entry["weightGrams"] | NAN,
                                        entry["liftVolts"] | NAN,
                                        entry["dragVolts"] | NAN});
      }
      if (!team.calibration4424.empty() &&
          !validCalibration(team.calibration4424)) {
        sendError(request, 400,
                  "Legacy object calibration cannot produce a linear fit.");
        return;
      }
    }
    importedTeams.push_back(team);
  }

  JsonObjectConst amplifier = document["amplifierCalibration"];
  const JsonVariantConst liftValue = amplifier["lift"];
  const JsonVariantConst dragValue = amplifier["drag"];
  if ((!liftValue.isNull() && !liftValue.is<JsonArrayConst>()) ||
      (!dragValue.isNull() && !dragValue.is<JsonArrayConst>())) {
    sendError(request, 400,
              "Amplifier calibration channels must be arrays when present.");
    return;
  }
  const float offsetMillivolts =
      amplifier["inputOffsetMillivolts"] | 0.0f;
  if (!isfinite(offsetMillivolts) || fabsf(offsetMillivolts) > 10000.0f) {
    sendError(request, 400,
              "Amplifier input offset must be between -10000 and 10000 mV.");
    return;
  }
  std::vector<AmplifierCalibration::Point> importedLift;
  std::vector<AmplifierCalibration::Point> importedDrag;
  CalibrationPolynomial liftFit;
  CalibrationPolynomial dragFit;
  if (liftValue.is<JsonArrayConst>()) {
    for (JsonObjectConst item : liftValue.as<JsonArrayConst>()) {
      importedLift.push_back({item["inputVolts"] | NAN,
                              item["adcOutputVolts"] | NAN});
    }
  }
  if (dragValue.is<JsonArrayConst>()) {
    for (JsonObjectConst item : dragValue.as<JsonArrayConst>()) {
      importedDrag.push_back({item["inputVolts"] | NAN,
                              item["adcOutputVolts"] | NAN});
    }
  }
  const bool validLiftCurve =
      importedLift.empty() ||
      (importedLift.size() == AmplifierCalibration::DacCalibrationPointCount &&
       validAmplifierCalibration(importedLift.data(), importedLift.size()) &&
       fitAmplifierLine(importedLift.data(), importedLift.size(), liftFit));
  const bool validDragCurve =
      importedDrag.empty() ||
      (importedDrag.size() == AmplifierCalibration::DacCalibrationPointCount &&
       validAmplifierCalibration(importedDrag.data(), importedDrag.size()) &&
       fitAmplifierLine(importedDrag.data(), importedDrag.size(), dragFit));
  if (!validLiftCurve || !validDragCurve) {
    sendError(request, 400,
              "Each amplifier channel must be empty or contain a valid 11-point curve.");
    return;
  }

  if (!lockState()) {
    sendError(request, 503, "Calibration data is unavailable");
    return;
  }
  if (testRunning || getWindTunnelControlStatus().running) {
    unlockState();
    sendError(request, 409,
              "Stop the active test before importing calibration data.");
    return;
  }

  std::vector<TeamRecord> mergedTeams = teams;
  for (const TeamRecord &imported : importedTeams) {
    bool replaced = false;
    for (TeamRecord &existing : mergedTeams) {
      if (existing.name == imported.name) {
        existing = imported;
        replaced = true;
        break;
      }
    }
    if (!replaced) {
      if (mergedTeams.size() >= MaxTeams) {
        unlockState();
        sendError(request, 409,
                  "Import would exceed the 20-team storage limit.");
        return;
      }
      mergedTeams.push_back(imported);
    }
  }

  String selectedTeam = currentTeam;
  if (selectedTeam.isEmpty() && mergedTeams.size() > 0) {
    const String importedSelection =
        document["currentTeam"] | "";
    bool selectionExists = false;
    for (const TeamRecord &team : mergedTeams) {
      selectionExists = selectionExists || team.name == importedSelection;
    }
    selectedTeam = selectionExists ? importedSelection : mergedTeams.front().name;
  }
  const std::vector<TeamRecord> previousTeams = teams;
  const String previousCurrentTeam = currentTeam;
  if (!writeStationData(mergedTeams, selectedTeam)) {
    unlockState();
    sendError(request, 500,
              "Could not save imported team calibrations to SPIFFS.");
    return;
  }
  const float inputOffsetVolts = offsetMillivolts / 1000.0f;
  if (!writeAmplifierCalibration(importedLift, importedDrag,
                                 inputOffsetVolts)) {
    if (!writeStationData(previousTeams, previousCurrentTeam)) {
      Serial.println(
          "ERROR: Failed to roll back team data after amplifier calibration import failed.");
    }
    unlockState();
    sendError(request, 500,
              "Could not save imported amplifier calibration to SPIFFS.");
    return;
  }
  teams = mergedTeams;
  currentTeam = selectedTeam;
  liftAmplifierCalibration = importedLift;
  dragAmplifierCalibration = importedDrag;
  amplifierInputOffsetVolts = inputOffsetVolts;
  zeroCapture.interrupted = true;
  unlockState();

  JsonDocument response;
  response["importedTeamCount"] = importedTeams.size();
  response["totalTeamCount"] = mergedTeams.size();
  response["currentTeam"] = selectedTeam;
  sendJson(request, 200, response);
}

void clearCalibrationImportRequest(AsyncWebServerRequest *request) {
  auto *buffer =
      static_cast<CalibrationImportRequestBody *>(request->_tempObject);
  if (buffer != nullptr) {
    free(buffer->data);
    free(buffer);
    request->_tempObject = nullptr;
  }
}

void handleCalibrationDataImport(AsyncWebServerRequest *request,
                                 uint8_t *body, size_t length,
                                 size_t index, size_t total) {
  if (total > MaxCalibrationBackupBytes) {
    clearCalibrationImportRequest(request);
    sendError(request, 400,
              "Invalid or oversized calibration backup file.");
    return;
  }

  auto *buffer =
      static_cast<CalibrationImportRequestBody *>(request->_tempObject);
  if (index == 0) {
    clearCalibrationImportRequest(request);
    buffer = static_cast<CalibrationImportRequestBody *>(
        calloc(1, sizeof(CalibrationImportRequestBody)));
    if (buffer == nullptr) {
      sendError(request, 503,
                "Could not allocate memory for the calibration backup.");
      return;
    }
    buffer->data = static_cast<uint8_t *>(calloc(total + 1, 1));
    if (buffer->data == nullptr) {
      free(buffer);
      sendError(request, 503,
                "Could not allocate memory for the calibration backup.");
      return;
    }
    buffer->total = total;
    request->_tempObject = buffer;
  }

  if (buffer == nullptr || total != buffer->total ||
      index != buffer->received || length > total - buffer->received) {
    clearCalibrationImportRequest(request);
    sendError(request, 400,
              "Invalid or incomplete calibration backup request body.");
    return;
  }

  memcpy(buffer->data + index, body, length);
  buffer->received += length;
  if (buffer->received < buffer->total) {
    return;
  }

  request->_tempObject = nullptr;
  handleCalibrationDataImportBody(request, buffer->data, buffer->received);
  free(buffer->data);
  free(buffer);
}

void handleStatus(AsyncWebServerRequest *request) {
  const String requestedObject =
      request->hasParam("object") ? request->getParam("object")->value()
                                 : "NACA 4424";
  if (!validCalibrationObject(requestedObject)) {
    sendError(request, 400, "Select a supported test object");
    return;
  }
  bool running = false;
  bool stable = false;
  bool completed = false;
  bool hasData = false;
  String controlError;
  TestSettings current;
  String selectedTeam;
  String selectedObject;
  bool teamCalibrationLoaded = false;
  JsonDocument response;
  if (!lockState()) {
    sendError(request, 503, "Test state is unavailable");
    return;
  }
  running = testRunning;
  current = settings;
  stable = steadyStateAchieved;
  completed = testCompleted;
  hasData = testSampleCount > 0;
  controlError = testControlError;
  selectedTeam = currentTeam;
  selectedObject = running ? current.airfoil : requestedObject;
  const TeamRecord *team = findTeam(currentTeam);
  const std::vector<CalibrationPoint> *points =
      team != nullptr ? calibrationForObject(*team, selectedObject) : nullptr;
  teamCalibrationLoaded =
      points != nullptr && validCalibration(*points);
  const String selectedCalibrationMode =
      team != nullptr ? calibrationModeForObject(*team, selectedObject)
                      : "standard";
  const bool teamForceCalibrationReady =
      forceCalibrationReady(team, selectedObject);
  const ForceDisplayOffsets &offsets = current.displayOffsets;
  JsonArray results = response["incrementResults"].to<JsonArray>();
  for (uint32_t i = 0; i < incrementResultCount; ++i) {
    const IncrementResult &result = incrementResults[i];
    JsonObject row = results.add<JsonObject>();
    row["speed"] = result.speed;
    if (isfinite(result.lift)) row["lift"] = result.lift + offsets.lift;
    if (isfinite(result.drag)) row["drag"] = result.drag + offsets.drag;
    row["outcome"] = incrementOutcomeLabel(result.outcome);
  }
  unlockState();
  response["wifiConnected"] = WiFi.status() == WL_CONNECTED;
  response["adsAvailable"] = isAdsConnected();
  response["adsError"] = getAdsError();
  const MeasurementValues values = getMeasurementValues();
  response["measurementsReady"] = isAdsConnected() && values.hasSample;
  addTestProgress(response, current, running, hasData, completed);
  response["controlError"] = controlError;
  response["tunnelStatus"] = running ? "Running" : "No active test";
  response["calibrationLoaded"] = teamCalibrationLoaded;
  response["forceCalibrationReady"] = teamForceCalibrationReady;
  response["calibrationMode"] = selectedCalibrationMode;
  response["calibratedSpeedMph"] = current.setpointMph;
  response["speed"] = current.setpointMph;
  response["startSpeedMph"] = current.startSpeedMph;
  response["endSpeedMph"] = current.endSpeedMph;
  response["speedIncrementMph"] = current.speedIncrementMph;
  response["stabilizationSeconds"] = current.stabilizationSeconds;
  response["tunnelSettleSeconds"] = current.tunnelSettleSeconds;
  response["steadyStateErrorNewtons"] = current.steadyStateErrorNewtons;
  response["movingAverageWindowMs"] = current.movingAverageWindowMs;
  response["steadyStateHoldSeconds"] = current.steadyStateHoldSeconds;
  response["steadyState"] = running && stable;
  response["sampleRate"] = current.sampleRateHz;
  response["showLift"] = current.showLift;
  response["showDrag"] = current.showDrag;
  response["team"] = running ? current.team : selectedTeam;
  response["object"] = selectedObject;
  response["units"] = current.units;
  addTunnelStatus(response);
  sendJson(request, 200, response);
}

String csvEscapeField(const String &value) {
  String escaped;
  escaped.reserve(value.length() + 2);
  escaped += '"';
  for (size_t i = 0; i < value.length(); ++i) {
    const char character = value[i];
    if (character == '"') {
      escaped += "\"\"";
    } else {
      escaped += character;
    }
  }
  escaped += '"';
  return escaped;
}

String csvNumber(float value, unsigned int decimals) {
  return isfinite(value) ? String(value, decimals) : String();
}

bool nextTestCsvRow(CsvStreamState &stream) {
  String fields[15];
  const bool setupRow = !stream.setupWritten;
  if (setupRow) {
    stream.setupWritten = true;
    fields[0] = "Setup";
  } else if (stream.nextIncrement < stream.incrementCount) {
    const IncrementResult &increment = stream.increments[stream.nextIncrement++];
    fields[0] = "Increment";
    fields[2] = csvNumber(increment.speed, 3);
    fields[3] = incrementOutcomeLabel(increment.outcome);
    fields[4] = csvNumber(increment.lift, 6);
    fields[5] = csvNumber(increment.drag, 6);
  } else if (stream.nextSample < stream.sampleCount) {
    const TestSample &sample = stream.samples.get()[stream.nextSample++];
    fields[0] = "Sample";
    fields[1] = String(sample.elapsedMs);
    fields[2] = csvNumber(sample.setpointMph, 3);
    if (sample.liftEnabled) {
      if (sample.liftCalibrated) fields[4] = csvNumber(sample.liftNewtons, 6);
      fields[6] = csvNumber(sample.liftAdcRaw, 2);
      fields[8] = csvNumber(sample.liftAdcVolts, 6);
      fields[10] = csvNumber(sample.liftFilteredCounts, 2);
      fields[12] = csvNumber(sample.liftFilteredVolts, 6);
    }
    if (sample.dragEnabled) {
      if (sample.dragCalibrated) fields[5] = csvNumber(sample.dragNewtons, 6);
      fields[7] = csvNumber(sample.dragAdcRaw, 2);
      fields[9] = csvNumber(sample.dragAdcVolts, 6);
      fields[11] = csvNumber(sample.dragFilteredCounts, 2);
      fields[13] = csvNumber(sample.dragFilteredVolts, 6);
    }
    const bool calibrationLoaded =
        (sample.liftEnabled || sample.dragEnabled) &&
        (!sample.liftEnabled || sample.liftCalibrated) &&
        (!sample.dragEnabled || sample.dragCalibrated);
    fields[14] = calibrationLoaded ? "true" : "false";
  } else {
    return false;
  }

  for (const String &field : fields) {
    stream.pending += field;
    stream.pending += ',';
  }
  if (setupRow) {
    stream.pending += stream.setup;
  } else {
    // Setup metadata is written once; keep the remaining rows rectangular.
    for (size_t column = 1; column < CsvSetupColumnCount; ++column) {
      stream.pending += ',';
    }
    stream.pending += "\r\n";
  }
  return true;
}

void handleExport(AsyncWebServerRequest *request) {
  constexpr size_t PageSampleCount = 48;
  const auto *offsetParam = request->getParam("offset");
  const bool paged = offsetParam != nullptr;
  const size_t offset = paged ? offsetParam->value().toInt() : 0;
  auto stream = std::make_shared<CsvStreamState>();
  if (!lockState()) {
    sendError(request, 503, "Test data is unavailable");
    return;
  }
  if (settings.team.isEmpty()) {
    unlockState();
    sendError(request, 404, "Start a test before downloading its CSV.");
    return;
  }
  stream->samples = testSamples;
  const String runId(testStartedAt);
  size_t snapshotCount = testSampleCount;
  if (paged && offset > 0) {
    const auto *run = request->getParam("run");
    const auto *count = request->getParam("count");
    snapshotCount = count != nullptr ? count->value().toInt() : 0;
    if (run == nullptr || run->value() != runId ||
        snapshotCount > testSampleCount || offset >= snapshotCount) {
      unlockState();
      sendError(request, 409, "The test changed during download. Download its CSV again.");
      return;
    }
  }
  stream->sampleCount = paged ? min(snapshotCount, offset + PageSampleCount) : snapshotCount;
  stream->incrementCount = offset == 0 ? incrementResultCount : 0;
  for (size_t index = 0; index < stream->incrementCount; ++index) {
    stream->increments[index] = incrementResults[index];
  }
  const TestSettings test = settings;
  const bool completed = testCompleted;
  const bool truncated = testSamplesTruncated;
  const char *runState = testRunning ? "Running" : completed ? "Complete" : "Stopped";
  unlockState();

  const String setupFields[CsvSetupColumnCount] = {
      csvEscapeField(test.team), csvEscapeField(test.airfoil),
      csvEscapeField(test.units), csvEscapeField(test.calibrationMode),
      String(test.startSpeedMph, 3), String(test.endSpeedMph, 3),
      String(test.speedIncrementMph, 3), String(test.tunnelSettleSeconds),
      String(test.stabilizationSeconds),
      test.stabilizationSeconds > 0 ? "Time limit" : "Never",
      String(test.steadyStateErrorNewtons, 6), String(test.movingAverageWindowMs),
      String(test.steadyStateHoldSeconds), String(test.sampleRateHz),
      String(Config::ConfiguredLoadCellExcitationVolts, 2),
      "A3 single-ended", "A0 single-ended", runState,
      completed ? "true" : "false", truncated ? "true" : "false",
      String(snapshotCount),
  };
  for (size_t index = 0; index < CsvSetupColumnCount; ++index) {
    if (index > 0) stream->setup += ',';
    stream->setup += setupFields[index];
  }
  stream->setup += "\r\n";

  constexpr char header[] =
      "record_type,elapsed_ms,setpoint_speed_mph,increment_result,"
      "lift_force_newtons,drag_force_newtons,lift_adc_raw_counts,"
      "drag_adc_raw_counts,lift_amplifier_output_raw_v,drag_amplifier_output_raw_v,"
      "lift_adc_filtered_counts,drag_adc_filtered_counts,"
      "lift_amplifier_output_filtered_v,drag_amplifier_output_filtered_v,"
      "calibration_loaded,team,test_object,force_display_units,calibration_mode,"
      "start_speed_mph,end_speed_mph,speed_increment_mph,tunnel_settling_seconds,"
      "steady_state_wait_limit_seconds,steady_state_wait_mode,steady_state_tolerance_n,"
      "moving_average_window_ms,required_steady_state_seconds,logging_sample_rate_hz,"
      "configured_load_cell_excitation_v,lift_ads_input,drag_ads_input,run_status,"
      "run_complete,sample_buffer_truncated,samples_exported\r\n";

  // Count the same snapshot without buffering the full file in ESP32 RAM.
  stream->setupWritten = offset != 0;
  stream->nextSample = offset;
  size_t contentLength = offset == 0 ? sizeof(header) - 1 : 0;
  while (nextTestCsvRow(*stream)) {
    contentLength += stream->pending.length();
    stream->pending = "";
  }
  stream->setupWritten = offset != 0;
  stream->nextIncrement = 0;
  stream->nextSample = offset;
  if (offset == 0) stream->pending = header;

  AsyncWebServerResponse *response = request->beginResponse(
      "text/csv; charset=utf-8", contentLength,
      [stream](uint8_t *buffer, size_t maxLength, size_t) -> size_t {
        size_t written = 0;
        while (written < maxLength) {
          if (stream->pending.isEmpty() && !nextTestCsvRow(*stream)) break;
          const size_t count = min(maxLength - written, stream->pending.length());
          memcpy(buffer + written, stream->pending.c_str(), count);
          stream->pending.remove(0, count);
          written += count;
        }
        return written;
      });
  if (response == nullptr) {
    sendError(request, 503, "Not enough memory to start the CSV download.");
    return;
  }
  response->addHeader("Cache-Control", "no-store");
  if (paged) {
    response->addHeader("X-CSV-Run", runId);
    response->addHeader("X-CSV-Sample-Count", String(snapshotCount));
    response->addHeader("X-CSV-Next-Offset", String(stream->sampleCount));
  }
  response->addHeader("Content-Disposition",
                      "attachment; filename=wind-tunnel-data.csv");
  request->send(response);
}

void beginWifi() {
  WiFi.mode(WIFI_STA);
  if (strlen(WIFI_SSID) == 0) {
    Serial.println(
        "Wi-Fi credentials not configured; add include/WiFiSecrets.h.");
    return;
  }
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiAttemptAt = millis();
}

void configureRoutes() {
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!spiffsMounted || !SPIFFS.exists("/index.html")) {
      request->send(500, "text/plain",
                    "Dashboard missing; upload the SPIFFS filesystem image.");
      return;
    }
    request->send(SPIFFS, "/index.html", "text/html");
  });
  server.on("/api/status", HTTP_GET, handleStatus);
  measurementSocket.enable(true);
  measurementSocket.cleanupClients();
  measurementSocket.onEvent(handleMeasurementSocketEvent);
  server.addHandler(&measurementSocket);
  realtimeInputSocket.enable(true);
  realtimeInputSocket.cleanupClients();
  realtimeInputSocket.onEvent(handleRealtimeInputSocketEvent);
  server.addHandler(&realtimeInputSocket);
  server.on("/api/start", HTTP_POST, [](AsyncWebServerRequest *) {}, nullptr,
            handleStart);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/skip-increment", HTTP_POST, handleSkipIncrement);
  server.on("/api/tunnel/set-speed", HTTP_POST, [](AsyncWebServerRequest *) {},
            nullptr, handleTunnelSetSpeed);
  server.on("/api/tunnel/start", HTTP_POST, handleTunnelStart);
  server.on("/api/tunnel/stop", HTTP_POST, handleTunnelStop);
  server.on("/api/tunnel/status", HTTP_GET, handleTunnelStatus);
  server.on("/api/tunnel/bench-output", HTTP_POST, [](AsyncWebServerRequest *) {},
            nullptr, handleDacBenchOutput);
  server.on("/api/tunnel/bench-stop", HTTP_POST, handleDacBenchStop);
  server.on("/api/amplifier-calibration", HTTP_GET,
            handleAmplifierCalibration);
  server.on("/api/amplifier-calibration", HTTP_POST,
            [](AsyncWebServerRequest *) {}, nullptr,
            handleSaveAmplifierCalibration);
  server.on("/api/amplifier-calibration/offset", HTTP_POST,
            [](AsyncWebServerRequest *) {}, nullptr,
            handleSaveAmplifierInputOffset);
  server.on("/api/inputs/raw", HTTP_GET, handleRawInputs);
  server.on("/api/i2c/scan", HTTP_GET, handleI2cScan);
  server.on("/api/teams", HTTP_GET, handleTeams);
  server.on("/api/teams", HTTP_POST, [](AsyncWebServerRequest *) {}, nullptr,
            handleCreateTeam);
  server.on("/api/team/select", HTTP_POST, [](AsyncWebServerRequest *) {},
            nullptr, handleSelectTeam);
  server.on("/api/calibration-data", HTTP_GET,
            handleCalibrationDataExport);
  server.on("/api/calibration-data", HTTP_POST,
            [](AsyncWebServerRequest *) {}, nullptr,
            handleCalibrationDataImport);
  server.on("/api/calibration", HTTP_GET, handleCalibration);
  auto *calibrationHandler =
      new AsyncCallbackJsonWebHandler("/api/calibration", handleSaveCalibration);
  calibrationHandler->setMethod(HTTP_POST);
  calibrationHandler->setMaxContentLength(8192);
  server.addHandler(calibrationHandler);
  server.on("/api/export.csv", HTTP_GET, handleExport);
}
}  // namespace

void initializeWebServer() {
  stateMutex = xSemaphoreCreateMutex();
  if (stateMutex == nullptr) {
    Serial.println("ERROR: Could not create the web-server state mutex.");
    return;
  }

  spiffsMounted = SPIFFS.begin(true);
  if (!spiffsMounted) {
    Serial.println("ERROR: SPIFFS could not be mounted.");
  } else {
    loadStationData();
    loadAmplifierCalibration();
  }

  beginWifi();
  configureRoutes();
  server.begin();
  Serial.println("Asynchronous web server started on port 80.");
}

void updateWebServer() {
  updateWindTunnelControl();
  if (WiFi.status() == WL_CONNECTED && !wifiAddressPrinted) {
    Serial.print("Wi-Fi connected. Dashboard: http://");
    Serial.println(WiFi.localIP());
    updateNetworkDisplay(WiFi.localIP().toString(), WiFi.SSID());
    wifiAddressPrinted = true;
  } else if (WiFi.status() != WL_CONNECTED) {
    if (wifiAddressPrinted) {
      updateNetworkDisplay("0.0.0.0", "Not connected");
    }
    wifiAddressPrinted = false;
    if (strlen(WIFI_SSID) > 0 &&
        millis() - lastWifiAttemptAt >= 15000U) {
      WiFi.reconnect();
      lastWifiAttemptAt = millis();
    }
  }

  if (millis() - lastDisplayRefreshAt >= DisplayRefreshIntervalMs) {
    lastDisplayRefreshAt = millis();
    if (WiFi.status() == WL_CONNECTED) {
      updateNetworkDisplay(WiFi.localIP().toString(), WiFi.SSID());
    } else {
      updateNetworkDisplay("0.0.0.0", "Not connected");
    }
  }

  broadcastRealtimeInputs();
  if (!lockState()) {
    return;
  }

  const MeasurementValues values = getMeasurementValues();
  const uint32_t captureNow = millis();
  if (zeroCapture.id != 0 && captureNow - zeroCapture.startedAt < ZeroCaptureDurationMs) {
    if (testRunning || !values.hasSample || !isAdsConnected() ||
        captureNow - zeroCapture.lastSampleAt > 1000U) {
      zeroCapture.interrupted = true;
    } else if (!zeroCapture.interrupted && values.sequence != zeroCapture.lastSequence) {
      const TeamRecord *team = findTeam(zeroCapture.team);
      // Capture calibrated force before the saved tare is applied, so setting
      // zero again replaces the tare rather than adding another correction.
      const float lift = zeroCapture.channels != "drag"
          ? zeroCaptureForceNewtons(team, zeroCapture.object, values.liftVolts, true) : 0.0f;
      const float drag = zeroCapture.channels != "lift"
          ? zeroCaptureForceNewtons(team, zeroCapture.object, values.dragVolts, false) : 0.0f;
      if (!isfinite(lift) || !isfinite(drag)) {
        zeroCapture.interrupted = true;
      } else {
        zeroCapture.lastSequence = values.sequence;
        zeroCapture.lastSampleAt = values.sampledAtMs;
        zeroCapture.liftForceSum += lift;
        zeroCapture.dragForceSum += drag;
        ++zeroCapture.count;
      }
    }
  }
  const bool activeChannels = settings.showLift || settings.showDrag;
  const uint32_t maxSampleAgeMs =
      max(1000U, (3000U + settings.sampleRateHz - 1U) /
                     settings.sampleRateHz);
  const bool sampleStreamStale =
      activeChannels &&
      (!values.hasSample || millis() - lastSampleAt > maxSampleAgeMs);
  if (sampleStreamStale && !measurementStreamStale) {
    if (settings.showLift) resetSteadyStateWindow(liftSteadyState);
    if (settings.showDrag) resetSteadyStateWindow(dragSteadyState);
    measurementStreamStale = true;
    updateOverallSteadyState(settings);
  } else if (!sampleStreamStale) {
    measurementStreamStale = false;
  }

  const uint32_t now = millis();
  const uint32_t speedElapsedMs = now - speedStepStartedAt;
  const uint32_t settleMs = settings.tunnelSettleSeconds * 1000U;
  const bool settling = speedElapsedMs < settleMs;
  const bool steadyStateTimeoutReached =
      !settling && settings.stabilizationSeconds > 0 &&
      speedElapsedMs - settleMs >= settings.stabilizationSeconds * 1000U;
  if (testRunning && incrementResultCount < settings.stepIndex &&
      steadyStateTimeoutReached) {
    recordIncrementResult(IncrementOutcome::TimedOut);
  }

  const uint32_t sampleInterval = 1000U / settings.sampleRateHz;
  if (testRunning && values.hasSample &&
      values.sequence != lastLoggedSequence &&
      now - lastSampleAt >= sampleInterval) {
    lastLoggedSequence = values.sequence;
    lastSampleAt = now;
    const TeamRecord *team = findTeam(settings.team);
    const bool liftEnabled = settings.showLift;
    const bool dragEnabled = settings.showDrag;
    const ForceVoltage liftVoltage = inferForceVoltage(liftEnabled ? values.liftVolts : NAN, true);
    const ForceVoltage dragVoltage = inferForceVoltage(dragEnabled ? values.dragVolts : NAN, false);
    const float liftInstant =
        liftEnabled && team != nullptr
            ? calibratedForceNewtons(team, settings.airfoil, liftVoltage, true)
            : NAN;
    const float dragInstant =
        dragEnabled && team != nullptr
            ? calibratedForceNewtons(team, settings.airfoil, dragVoltage, false)
            : NAN;
    const bool liftCalibrated = isfinite(liftInstant);
    const bool dragCalibrated = isfinite(dragInstant);
    const float lift =
        liftCalibrated
            ? updateOneSecondAverage(liftSteadyState, liftInstant,
                                     settings.sampleRateHz)
            : NAN;
    const float drag =
        dragCalibrated
            ? updateOneSecondAverage(dragSteadyState, dragInstant,
                                     settings.sampleRateHz)
            : NAN;
    const bool calibrated =
        (liftEnabled || dragEnabled) &&
        (!liftEnabled || liftCalibrated) &&
        (!dragEnabled || dragCalibrated);
    if (liftEnabled) {
      if (!liftCalibrated) {
        resetSteadyStateWindow(liftSteadyState);
        resetChannelDisplayAverage(liftSteadyState);
      } else if (!settling && incrementResultCount < settings.stepIndex) {
        updateSteadyStateChannel(liftSteadyState, liftInstant, settings,
                                 now);
      }
    }
    if (dragEnabled) {
      if (!dragCalibrated) {
        resetSteadyStateWindow(dragSteadyState);
        resetChannelDisplayAverage(dragSteadyState);
      } else if (!settling && incrementResultCount < settings.stepIndex) {
        updateSteadyStateChannel(dragSteadyState, dragInstant, settings,
                                 now);
      }
    }
    updateOverallSteadyState(settings);
    if (steadyStateAchieved && incrementResultCount < settings.stepIndex) {
      recordIncrementResult(IncrementOutcome::Steady);
    }
    if (testSampleCount < testSampleCapacity) {
      testSamples.get()[testSampleCount++] =
          {lastSampleAt - testStartedAt,
           settings.setpointMph,
           liftEnabled ? static_cast<float>(values.liftAdcRaw) : NAN,
           dragEnabled ? static_cast<float>(values.dragAdcRaw) : NAN,
           liftEnabled ? values.liftAdcVolts : NAN,
           dragEnabled ? values.dragAdcVolts : NAN,
           liftEnabled ? values.liftRaw : NAN,
           dragEnabled ? values.dragRaw : NAN,
           liftEnabled ? values.liftVolts : NAN,
           dragEnabled ? values.dragVolts : NAN,
           lift,
           drag,
           liftEnabled,
           dragEnabled,
           liftCalibrated,
           dragCalibrated};
    } else {
      testSamplesTruncated = true;
    }

    if (measurementSocket.count() > 0) {
      const ForceDisplayOffsets &offsets = settings.displayOffsets;
      JsonDocument measurement;
      addTestProgress(measurement, settings, true, true, false);
      measurement["controlError"] = testControlError;
      measurement["adsAvailable"] = isAdsConnected();
      measurement["adsError"] = getAdsError();
      measurement["sampleAgeMs"] = 0;
      measurement["speed"] = settings.setpointMph;
      measurement["steadyState"] = steadyStateAchieved;
      measurement["settling"] = settling;
      measurement["settleRemainingSeconds"] =
          settling ? (settleMs - speedElapsedMs) / 1000.0f : 0.0f;
      if (liftEnabled) {
        measurement["liftRaw"] = values.liftRaw;
        measurement["liftVolts"] = values.liftVolts;
      } else {
        measurement["liftRaw"] = nullptr;
        measurement["liftVolts"] = nullptr;
      }
      if (dragEnabled) {
        measurement["dragRaw"] = values.dragRaw;
        measurement["dragVolts"] = values.dragVolts;
      } else {
        measurement["dragRaw"] = nullptr;
        measurement["dragVolts"] = nullptr;
      }
      if (isfinite(liftVoltage.inferredVolts)) {
        measurement["liftAmplifierInputVolts"] = liftVoltage.inferredVolts;
      } else {
        measurement["liftAmplifierInputVolts"] = nullptr;
      }
      if (isfinite(dragVoltage.inferredVolts)) {
        measurement["dragAmplifierInputVolts"] = dragVoltage.inferredVolts;
      } else {
        measurement["dragAmplifierInputVolts"] = nullptr;
      }
      measurement["sampleSequence"] = values.sequence;
      if (liftEnabled && liftCalibrated) {
        measurement["lift"] = lift + offsets.lift;
      } else {
        measurement["lift"] = nullptr;
      }
      if (dragEnabled && dragCalibrated) {
        measurement["drag"] = drag + offsets.drag;
      } else {
        measurement["drag"] = nullptr;
      }
      if (liftEnabled && liftSteadyState.hasLastSteadyValue) {
        measurement["steadyStateLift"] =
            liftSteadyState.lastSteadyValue + offsets.lift;
      } else {
        measurement["steadyStateLift"] = nullptr;
      }
      if (dragEnabled && dragSteadyState.hasLastSteadyValue) {
        measurement["steadyStateDrag"] =
            dragSteadyState.lastSteadyValue + offsets.drag;
      } else {
        measurement["steadyStateDrag"] = nullptr;
      }
      measurement["calibrationLoaded"] = calibrated;
      queueMeasurement(measurement);
    }
  }
  if (testRunning && measurementSocket.count() > 0 &&
      millis() - lastMeasurementHeartbeatAt >=
          MeasurementHeartbeatIntervalMs) {
    lastMeasurementHeartbeatAt = millis();
    const ForceDisplayOffsets &offsets = settings.displayOffsets;
    JsonDocument heartbeat;
    addTestProgress(heartbeat, settings, true, testSampleCount > 0, false);
    heartbeat["controlError"] = testControlError;
    heartbeat["adsAvailable"] = isAdsConnected();
    heartbeat["adsError"] = getAdsError();
    heartbeat["sampleAgeMs"] =
        values.hasSample ? millis() - lastSampleAt : millis() - testStartedAt;
    heartbeat["sampleSequence"] = values.sequence;
    heartbeat["liftRaw"] = nullptr;
    heartbeat["dragRaw"] = nullptr;
    heartbeat["lift"] = nullptr;
    heartbeat["drag"] = nullptr;
    if (settings.showLift && liftSteadyState.hasLastSteadyValue) {
      heartbeat["steadyStateLift"] = liftSteadyState.lastSteadyValue + offsets.lift;
    } else {
      heartbeat["steadyStateLift"] = nullptr;
    }
    if (settings.showDrag && dragSteadyState.hasLastSteadyValue) {
      heartbeat["steadyStateDrag"] = dragSteadyState.lastSteadyValue + offsets.drag;
    } else {
      heartbeat["steadyStateDrag"] = nullptr;
    }
    heartbeat["steadyState"] = steadyStateAchieved;
    heartbeat["settling"] = settling;
    heartbeat["settleRemainingSeconds"] =
        settling ? (settleMs - speedElapsedMs) / 1000.0f : 0.0f;
    queueMeasurement(heartbeat);
  }
  if (testRunning && incrementResultCount == settings.stepIndex) {
    advanceTestSpeed();
  }
  unlockState();

  if (measurementSocket.count() == 0) {
    pendingMeasurementBatch = "";
    pendingMeasurementCount = 0;
  } else if (pendingMeasurementCount > 0 &&
             (pendingMeasurementCount >= MaxMeasurementBatchSize ||
              millis() - measurementBatchStartedAt >=
                  MeasurementBatchIntervalMs)) {
    String batch;
    batch.reserve(pendingMeasurementBatch.length() + 2);
    batch = '[';
    batch += pendingMeasurementBatch;
    batch += ']';
    if (measurementSocket.availableForWriteAll()) {
      measurementSocket.textAll(batch);
      pendingMeasurementBatch = "";
      pendingMeasurementCount = 0;
    }
  }
}
