#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <Adafruit_DRV2605.h>
#include <ctype.h>
#include <string.h>

// LEFT driver: GPIO21/22.
// RIGHT driver and VL53L5CX: GPIO32/33.
TwoWire rightBus(1);
Adafruit_DRV2605 leftDriver, rightDriver;
SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData measurement;

// Keep this consistent with your working sensor wiring.
constexpr bool USE_SENSOR_CONTROL_PINS = true;
constexpr int SENSOR_PWR = 25;
constexpr int SENSOR_LPN = 26;
constexpr int SENSOR_RST = 27;

// Fixed experiment settings.
constexpr int THRESHOLD_MM = 1800;
constexpr int REFERENCE_MM = 1000;

constexpr uint8_t FIRST_ROW = 2;
constexpr uint8_t LAST_ROW = 5;
constexpr uint8_t MIN_VALID = 3;
constexpr uint8_t MIN_NEAR = 2;
constexpr uint8_t CONFIRM_FRAMES = 2;

constexpr uint8_t MOTOR_LEVEL = 110;
constexpr uint32_t TRIAL_MS = 3000;
constexpr uint32_t PULSE_MS = 500;
constexpr uint32_t REPEAT_MS = 1000;
constexpr uint32_t TIMEOUT_MS = 700;

// Keep the mapping verified using your previous sketch.
// F reverses it during setup, before the first trial.
bool flipColumns = true;
bool preview = false;

constexpr uint8_t NONE = 0;
constexpr uint8_t LEFT = 1;
constexpr uint8_t CENTRE = 2;
constexpr uint8_t RIGHT = 3;
constexpr uint8_t MULTIPLE = 4;
constexpr uint8_t UNKNOWN = 5;

constexpr uint8_t IDLE = 0;
constexpr uint8_t RECORDING = 1;
constexpr uint8_t WAIT_OBSERVATION = 2;

uint8_t state = IDLE;
uint8_t expected = UNKNOWN;
uint8_t rawDirection = UNKNOWN;
uint8_t stableDirection = UNKNOWN;
uint8_t candidate = UNKNOWN;
uint8_t confirmations = 0;

// Array order: LEFT, CENTRE, RIGHT.
uint8_t validZones[3] = {};
uint8_t nearZones[3] = {};
int minimumMm[3] = {-1, -1, -1};

bool pulseActive = false;
bool leftCommanded = false;
bool rightCommanded = false;
bool timeoutReported = false;
bool firstPulseRecorded = false;

uint32_t trialId = 0;
uint32_t trialStarted = 0;
uint32_t pulseStarted = 0;
uint32_t lastFrameTime = 0;

uint32_t frames = 0;
uint32_t readErrors = 0;
uint32_t timeouts = 0;
uint32_t directionFrames[6] = {};
uint32_t rawUnknownFrames = 0;

uint32_t leftPulses = 0;
uint32_t rightPulses = 0;
uint32_t bothPulses = 0;
uint32_t firstPulseMs = 0;

// Totals order: LEFT, RIGHT, CENTRE.
// A trial is counted after its physical observation is entered.
uint32_t totals[3] = {};
uint32_t correctTotals[3] = {};
uint32_t abortedTrials = 0;

char input[48];
size_t inputLength = 0;
bool inputOverflow = false;


const char *nameOf(uint8_t direction)
{
  switch (direction) {
    case NONE:     return "NONE";
    case LEFT:     return "LEFT";
    case CENTRE:   return "CENTRE";
    case RIGHT:    return "RIGHT";
    case MULTIPLE: return "MULTIPLE";
    default:       return "UNKNOWN";
  }
}


const char *observationName(uint8_t value)
{
  switch (value) {
    case 0: return "NONE";
    case 1: return "LEFT_ONLY";
    case 2: return "RIGHT_ONLY";
    case 3: return "BOTH_TOGETHER";
    default: return "INCONSISTENT";
  }
}


bool obstacle(uint8_t direction)
{
  return direction == LEFT ||
         direction == CENTRE ||
         direction == RIGHT ||
         direction == MULTIPLE;
}


void resetDetection()
{
  rawDirection = UNKNOWN;
  stableDirection = UNKNOWN;
  candidate = UNKNOWN;
  confirmations = 0;
}


void stopMotors()
{
  leftDriver.setRealtimeValue(0);
  rightDriver.setRealtimeValue(0);

  leftCommanded = false;
  rightCommanded = false;
  pulseActive = false;
}


void configureMotor(Adafruit_DRV2605 &driver)
{
  driver.useERM();

  uint8_t control =
      driver.readRegister8(DRV2605_REG_CONTROL3);

  // Open-loop ERM, signed RTP.
  control = (control | 0x20) & ~0x08;

  driver.writeRegister8(
      DRV2605_REG_CONTROL3, control);

  // Approximately 2.99V full-scale drive.
  driver.writeRegister8(
      DRV2605_REG_CLAMPV, 0x88);

  driver.setRealtimeValue(0);
  driver.setMode(DRV2605_MODE_REALTIME);
}


void pulse(uint8_t direction)
{
  stopMotors();

  leftCommanded =
      direction == LEFT ||
      direction == CENTRE ||
      direction == MULTIPLE;

  rightCommanded =
      direction == RIGHT ||
      direction == CENTRE ||
      direction == MULTIPLE;

  if (leftCommanded)
    leftDriver.setRealtimeValue(MOTOR_LEVEL);

  if (rightCommanded)
    rightDriver.setRealtimeValue(MOTOR_LEVEL);

  pulseStarted = millis();
  pulseActive = leftCommanded || rightCommanded;

  if (leftCommanded && rightCommanded)
    ++bothPulses;
  else if (leftCommanded)
    ++leftPulses;
  else if (rightCommanded)
    ++rightPulses;

  if (pulseActive && !firstPulseRecorded) {
    firstPulseMs = pulseStarted - trialStarted;
    firstPulseRecorded = true;
  }
}


const char *commandPattern()
{
  uint8_t kinds =
      (leftPulses > 0) +
      (rightPulses > 0) +
      (bothPulses > 0);

  if (kinds == 0) return "NONE";
  if (kinds > 1) return "MIXED";
  if (leftPulses) return "LEFT_ONLY";
  if (rightPulses) return "RIGHT_ONLY";

  return "BOTH_ONLY";
}


void printConfig()
{
  Serial.print("# CONFIG reference_mm=");
  Serial.print(REFERENCE_MM);

  Serial.print(" threshold_mm=");
  Serial.print(THRESHOLD_MM);

  Serial.print(" flip_columns=");
  Serial.print(flipColumns ? 1 : 0);

  Serial.println(
      " rows=2-5 rate_hz=10 min_valid=3 min_near=2"
      " confirm_frames=2 motor_level=110"
      " pulse_ms=500 repeat_ms=1000 trial_ms=3000");
}


void printHeaders()
{
  Serial.println(
      "FRAME_HEADER,trial_id,expected,reference_mm,time_ms,"
      "left_min_mm,centre_min_mm,right_min_mm,"
      "left_valid,centre_valid,right_valid,"
      "left_near,centre_near,right_near,"
      "raw_direction,stable_direction,"
      "left_commanded,right_commanded");

  Serial.println(
      "TRIAL_HEADER,trial_id,expected,reference_mm,"
      "threshold_mm,flip_columns,duration_ms,frames,"
      "raw_unknown_frames,none_frames,left_frames,"
      "centre_frames,right_frames,multiple_frames,"
      "unconfirmed_frames,read_errors,timeouts,"
      "left_only_pulses,right_only_pulses,both_pulses,"
      "first_command_ms,command_pattern,"
      "observed_pattern,correct,status");
}


void help()
{
  Serial.println(
      "# L/R/C: start LEFT/RIGHT/CENTRE measurement"
      " (3 seconds)");

  Serial.println(
      "# After OBSERVE: 0=none, 1=left only,"
      " 2=right only, 3=both together, 4=inconsistent");

  Serial.println(
      "# Q=summary, V=preview on/off,"
      " F=flip mapping before first trial, H=help");

  Serial.println(
      "# S=stop/abort; optionally S,reason"
      " such as S,MOVED_TARGET");

  Serial.println(
      "# Trial labels never control which motor runs."
      " Sensor decisions control motors.");

  Serial.println("# READY");
}


void printPercentage(uint32_t numerator,
                     uint32_t denominator)
{
  if (denominator == 0)
    Serial.print("NA");
  else
    Serial.print(
        100.0f * numerator / denominator, 2);
}


void summary()
{
  Serial.println(
      "SUMMARY_HEADER,direction,completed_trials,"
      "correct,incorrect,accuracy_percent");

  uint32_t all = 0;
  uint32_t good = 0;

  const uint8_t directions[3] = {
    LEFT, RIGHT, CENTRE
  };

  for (int i = 0; i < 3; ++i) {
    Serial.print("SUMMARY,");
    Serial.print(nameOf(directions[i]));

    Serial.print(',');
    Serial.print(totals[i]);

    Serial.print(',');
    Serial.print(correctTotals[i]);

    Serial.print(',');
    Serial.print(totals[i] - correctTotals[i]);

    Serial.print(',');
    printPercentage(correctTotals[i], totals[i]);

    Serial.println();

    all += totals[i];
    good += correctTotals[i];
  }

  Serial.print("SUMMARY,ALL,");
  Serial.print(all);

  Serial.print(',');
  Serial.print(good);

  Serial.print(',');
  Serial.print(all - good);

  Serial.print(',');
  printPercentage(good, all);

  Serial.println();

  Serial.print("# ABORTED_TRIALS=");
  Serial.println(abortedTrials);

  Serial.print("# PENDING_OBSERVATION=");
  Serial.println(
      state == WAIT_OBSERVATION ? 1 : 0);
}


void reportTrial(int observed,
                 const char *status,
                 uint32_t duration)
{
  // observed = -1 for an aborted, unscored trial.
  int wanted =
      expected == LEFT ? 1 :
      expected == RIGHT ? 2 : 3;

  bool correct =
      observed >= 0 && observed == wanted;

  Serial.print("TRIAL,");
  Serial.print(trialId);

  Serial.print(',');
  Serial.print(nameOf(expected));

  Serial.print(',');
  Serial.print(REFERENCE_MM);

  Serial.print(',');
  Serial.print(THRESHOLD_MM);

  Serial.print(',');
  Serial.print(flipColumns ? 1 : 0);

  Serial.print(',');
  Serial.print(duration);

  Serial.print(',');
  Serial.print(frames);

  Serial.print(',');
  Serial.print(rawUnknownFrames);

  const uint8_t order[6] = {
    NONE, LEFT, CENTRE, RIGHT, MULTIPLE, UNKNOWN
  };

  for (uint8_t direction : order) {
    Serial.print(',');
    Serial.print(directionFrames[direction]);
  }

  Serial.print(',');
  Serial.print(readErrors);

  Serial.print(',');
  Serial.print(timeouts);

  Serial.print(',');
  Serial.print(leftPulses);

  Serial.print(',');
  Serial.print(rightPulses);

  Serial.print(',');
  Serial.print(bothPulses);

  Serial.print(',');
  if (firstPulseRecorded)
    Serial.print(firstPulseMs);

  Serial.print(',');
  Serial.print(commandPattern());

  Serial.print(',');
  if (observed < 0)
    Serial.print("NOT_RECORDED");
  else
    Serial.print(observationName(observed));

  Serial.print(',');
  if (observed < 0)
    Serial.print("NA");
  else
    Serial.print(correct ? 1 : 0);

  Serial.print(',');
  Serial.println(status);

  if (observed >= 0) {
    int index =
        expected == LEFT ? 0 :
        expected == RIGHT ? 1 : 2;

    ++totals[index];

    if (correct)
      ++correctTotals[index];
  }
}


void startTrial(uint8_t direction)
{
  stopMotors();
  resetDetection();

  preview = false;
  expected = direction;
  ++trialId;

  frames = 0;
  readErrors = 0;
  timeouts = 0;
  rawUnknownFrames = 0;

  leftPulses = 0;
  rightPulses = 0;
  bothPulses = 0;
  firstPulseMs = 0;

  firstPulseRecorded = false;
  timeoutReported = false;

  memset(directionFrames, 0, sizeof(directionFrames));

  trialStarted = millis();
  state = RECORDING;

  Serial.print("# START trial=");
  Serial.print(trialId);

  Serial.print(" expected=");
  Serial.println(nameOf(expected));

  Serial.println(
      "# Keep the target still and observe BOTH"
      " physical motors for 3 seconds");
}


void endIfDue()
{
  if (state == RECORDING &&
      (uint32_t)(millis() - trialStarted) >= TRIAL_MS) {

    stopMotors();
    state = WAIT_OBSERVATION;

    Serial.println("# END: motors commanded OFF");

    Serial.println(
        "# OBSERVE: enter 0=none, 1=left only,"
        " 2=right only, 3=both together, 4=inconsistent");
  }
}


void handleCommand(char *line)
{
  if (line[0] == 'S' &&
      (line[1] == '\0' || line[1] == ',')) {

    stopMotors();

    if (state != IDLE) {
      ++abortedTrials;

      Serial.print("# ABORT_REASON ");
      Serial.println(
          line[1] == ',' ? line + 2 : "UNSPECIFIED");

      reportTrial(
          -1,
          "ABORTED",
          state == RECORDING ?
              millis() - trialStarted : TRIAL_MS);
    }

    state = IDLE;
    resetDetection();

    Serial.println("# STOPPED; READY");
    return;
  }

  if (strlen(line) != 1) {
    Serial.println(
        "# ERROR: use one command letter"
        " or one observation digit");
    return;
  }

  char command = line[0];

  if (state == WAIT_OBSERVATION &&
      command >= '0' && command <= '4') {

    reportTrial(
        command - '0', "COMPLETED", TRIAL_MS);

    state = IDLE;
    resetDetection();

    Serial.println("# READY");
    return;
  }

  if (command == 'Q' && state != RECORDING) {
    summary();
    return;
  }

  if (state != IDLE) {
    Serial.println(
        "# BUSY: wait for END and enter"
        " the physical observation; S aborts");
    return;
  }

  if (command == 'L' ||
      command == 'R' ||
      command == 'C') {

    startTrial(
        command == 'L' ? LEFT :
        command == 'R' ? RIGHT : CENTRE);

  } else if (command == 'V') {

    preview = !preview;

    Serial.print("# PREVIEW=");
    Serial.println(preview ? 1 : 0);

  } else if (command == 'F') {

    if (trialId != 0) {
      Serial.println(
          "# Mapping locked after first trial."
          " Keep configuration fixed for this dataset.");
      return;
    }

    flipColumns = !flipColumns;
    resetDetection();
    printConfig();

  } else if (command == 'H') {

    printConfig();
    printHeaders();
    help();

  } else {

    Serial.println("# ERROR: send H for commands");
  }
}


void readCommands()
{
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\r')
      continue;

    if (c == '\n') {
      if (inputOverflow) {
        Serial.println("# ERROR: command too long");
      } else if (inputLength) {
        input[inputLength] = '\0';
        handleCommand(input);
      }

      inputLength = 0;
      inputOverflow = false;

    } else if (inputLength < sizeof(input) - 1) {

      input[inputLength++] =
          toupper(static_cast<unsigned char>(c));

    } else {

      inputOverflow = true;
    }
  }
}


void analyse()
{
  for (int i = 0; i < 3; ++i) {
    validZones[i] = 0;
    nearZones[i] = 0;
    minimumMm[i] = -1;
  }

  for (int row = FIRST_ROW; row <= LAST_ROW; ++row) {
    for (int col = 0; col < 8; ++col) {

      int zone = row * 8 + col;
      int index = zone * VL53L5CX_NB_TARGET_PER_ZONE;
      int distance = measurement.distance_mm[index];

      if (measurement.nb_target_detected[zone] == 0 ||
          measurement.target_status[index] != 5 ||
          distance <= 0)
        continue;

      int sceneCol =
          flipColumns ? 7 - col : col;

      // LEFT: scene columns 0–2.
      // CENTRE: scene columns 3–4.
      // RIGHT: scene columns 5–7.
      int region =
          sceneCol < 3 ? 0 :
          sceneCol < 5 ? 1 : 2;

      ++validZones[region];

      if (minimumMm[region] < 0 ||
          distance < minimumMm[region])
        minimumMm[region] = distance;

      if (distance < THRESHOLD_MM)
        ++nearZones[region];
    }
  }

  bool left =
      validZones[0] >= MIN_VALID &&
      nearZones[0] >= MIN_NEAR;

  bool centre =
      validZones[1] >= MIN_VALID &&
      nearZones[1] >= MIN_NEAR;

  bool right =
      validZones[2] >= MIN_VALID &&
      nearZones[2] >= MIN_NEAR;

  if (centre)
    rawDirection = CENTRE;
  else if (left && right)
    rawDirection = MULTIPLE;
  else if (left)
    rawDirection = LEFT;
  else if (right)
    rawDirection = RIGHT;
  else if (validZones[0] >= MIN_VALID &&
           validZones[1] >= MIN_VALID &&
           validZones[2] >= MIN_VALID)
    rawDirection = NONE;
  else
    rawDirection = UNKNOWN;
}


void updateDetection()
{
  if (rawDirection == UNKNOWN) {
    resetDetection();

    if (state == RECORDING)
      stopMotors();

    return;
  }

  if (rawDirection != candidate) {
    candidate = rawDirection;
    confirmations = 1;

  } else if (confirmations < CONFIRM_FRAMES) {

    ++confirmations;
  }

  if (confirmations >= CONFIRM_FRAMES &&
      stableDirection != candidate) {

    stableDirection = candidate;

    if (state == RECORDING) {
      stopMotors();

      if (obstacle(stableDirection))
        pulse(stableDirection);
    }
  }
}


void printFrame()
{
  Serial.print(
      state == RECORDING ? "FRAME," : "PREVIEW,");

  Serial.print(
      state == RECORDING ? trialId : 0);

  Serial.print(',');
  Serial.print(
      state == RECORDING ? nameOf(expected) : "NA");

  Serial.print(',');
  Serial.print(REFERENCE_MM);

  Serial.print(',');
  Serial.print(
      state == RECORDING ?
          millis() - trialStarted : millis());

  for (int i = 0; i < 3; ++i) {
    Serial.print(',');
    Serial.print(minimumMm[i]);
  }

  for (int i = 0; i < 3; ++i) {
    Serial.print(',');
    Serial.print(validZones[i]);
  }

  for (int i = 0; i < 3; ++i) {
    Serial.print(',');
    Serial.print(nearZones[i]);
  }

  Serial.print(',');
  Serial.print(nameOf(rawDirection));

  Serial.print(',');
  Serial.print(nameOf(stableDirection));

  Serial.print(',');
  Serial.print(leftCommanded ? 1 : 0);

  Serial.print(',');
  Serial.println(rightCommanded ? 1 : 0);
}


void fatal(const char *message)
{
  Serial.print("# FATAL ");
  Serial.println(message);

  while (true)
    delay(1000);
}


void setup()
{
  Serial.begin(115200);
  delay(500);

  Serial.println(
      "# Experiment 13: physical haptic-direction activation");

  if (USE_SENSOR_CONTROL_PINS) {
    pinMode(SENSOR_PWR, OUTPUT);
    pinMode(SENSOR_LPN, OUTPUT);
    pinMode(SENSOR_RST, OUTPUT);

    digitalWrite(SENSOR_PWR, LOW);
    digitalWrite(SENSOR_LPN, LOW);
    digitalWrite(SENSOR_RST, LOW);

    delay(10);
    digitalWrite(SENSOR_PWR, HIGH);

    delay(10);
    digitalWrite(SENSOR_LPN, HIGH);

    delay(10);
  }

  Wire.begin(21, 22);
  Wire.setClock(400000);
  Wire.setTimeOut(50);

  rightBus.begin(32, 33);
  rightBus.setClock(400000);
  rightBus.setTimeOut(50);

  if (!leftDriver.begin(&Wire))
    fatal("LEFT driver not found on GPIO21/22");

  configureMotor(leftDriver);

  if (!rightDriver.begin(&rightBus))
    fatal("RIGHT driver not found on GPIO32/33");

  configureMotor(rightDriver);

  Serial.println("# Both drivers found");

  if (!sensor.begin(0x29, rightBus))
    fatal("VL53L5CX not found on GPIO32/33");

  // Always AFTER begin().
  sensor.setWireMaxPacketSize(128);

  if (!sensor.setResolution(64) ||
      !sensor.setRangingFrequency(10) ||
      !sensor.setRangingMode(
          SF_VL53L5CX_RANGING_MODE::CONTINUOUS) ||
      !sensor.startRanging())
    fatal("Sensor ranging setup failed");

  rightBus.setClock(400000);
  lastFrameTime = millis();

  printConfig();
  printHeaders();
  help();
}


void loop()
{
  endIfDue();
  readCommands();
  endIfDue();

  if (pulseActive &&
      (uint32_t)(millis() - pulseStarted) >= PULSE_MS)
    stopMotors();

  if (sensor.isDataReady()) {

    bool ok = sensor.getRangingData(&measurement);

    // Reading may finish outside the trial window.
    endIfDue();

    if (pulseActive &&
        (uint32_t)(millis() - pulseStarted) >= PULSE_MS)
      stopMotors();

    if (ok) {
      lastFrameTime = millis();
      timeoutReported = false;

      analyse();
      updateDetection();

      if (state == RECORDING) {
        ++frames;
        ++directionFrames[stableDirection];

        if (rawDirection == UNKNOWN)
          ++rawUnknownFrames;

        printFrame();

      } else if (preview && state == IDLE) {

        printFrame();
      }

    } else {

      resetDetection();

      if (state == RECORDING) {
        ++readErrors;
        stopMotors();

        Serial.println("# SENSOR_READ_ERROR");
      }
    }
  }

  if ((uint32_t)(millis() - lastFrameTime) >
      TIMEOUT_MS) {

    resetDetection();

    if (state == RECORDING) {
      stopMotors();

      if (!timeoutReported) {
        ++timeouts;
        Serial.println("# SENSOR_TIMEOUT");
      }
    }

    timeoutReported = true;

  } else if (state == RECORDING &&
             obstacle(stableDirection) &&
             !pulseActive &&
             (uint32_t)(millis() - pulseStarted) >=
                 REPEAT_MS) {

    pulse(stableDirection);
  }

  delay(1);
}