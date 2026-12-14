#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <Adafruit_DRV2605.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>

constexpr int LEFT_SDA = 21, LEFT_SCL = 22;
constexpr int RIGHT_SDA = 32, RIGHT_SCL = 33;
constexpr int THRESHOLD_MM = 1800;
constexpr int ROW_FIRST = 2, ROW_LAST = 5;
constexpr int MIN_VALID = 3, MIN_NEAR = 2, CONFIRM_FRAMES = 2;
constexpr int RATE_HZ = 10, WARMUP_FRAMES = 5, FRAMES_PER_RUN = 100;
constexpr uint8_t MOTOR_LEVEL = 110, MOTOR_CLAMP = 0x88;
constexpr uint32_t PULSE_MS = 500, REPEAT_MS = 1000, TIMEOUT_MS = 2000;
bool flipColumns = true;

enum Direction : uint8_t { UNKNOWN, NONE, LEFT, CENTRE, RIGHT, MULTIPLE };
struct ZoneStats { int minimum = -1; int valid = 0; int near = 0; };
// Explicit declarations keep Arduino's generated prototypes type-safe.
const char *directionName(Direction d);
bool isDetection(Direction d);
void confirmDecision(Direction next);
void collectZones(ZoneStats z[3]);
Direction classify(const ZoneStats z[3]);
TwoWire rightBus(1);
SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData data;
Adafruit_DRV2605 motorLeft, motorRight;
Direction raw = UNKNOWN, stable = UNKNOWN, candidate = UNKNOWN;
Direction expected = NONE, pulseDirection = UNKNOWN;
int confirmations = 0, referenceMM = 0, samples = 0, warmup = 0;
uint32_t runID = 0, trialStart = 0, lastFrame = 0, pulseStart = 0;
uint32_t counts[5] = {}; // TP, TN, FP, FN, UNKNOWN
uint32_t stableSwitches = 0, readErrors = 0;
bool running = false, commandLeft = false, commandRight = false;
char position = 'N', commandBuffer[64];
size_t commandLength = 0;
bool commandOverflow = false;

const char *directionName(Direction d) {
  switch (d) {
    case NONE: return "NONE";
    case LEFT: return "LEFT";
    case CENTRE: return "CENTRE";
    case RIGHT: return "RIGHT";
    case MULTIPLE: return "MULTIPLE";
    default: return "UNKNOWN";
  }
}

bool isDetection(Direction d) {
  return d == LEFT || d == CENTRE || d == RIGHT || d == MULTIPLE;
}

void setMotors(bool left, bool right) {
  if (left != commandLeft) motorLeft.setRealtimeValue(left ? MOTOR_LEVEL : 0);
  if (right != commandRight) motorRight.setRealtimeValue(right ? MOTOR_LEVEL : 0);
  commandLeft = left;
  commandRight = right;
}

void updateMotors(uint32_t now) {
  if (!running || warmup > 0 || !isDetection(stable)) {
    setMotors(false, false);
    pulseDirection = UNKNOWN;
    return;
  }
  if (pulseDirection != stable) {
    pulseDirection = stable;
    pulseStart = now;
  }
  bool on = ((now - pulseStart) % REPEAT_MS) < PULSE_MS;
  setMotors(on && (stable == LEFT || stable == CENTRE || stable == MULTIPLE),
            on && (stable == RIGHT || stable == CENTRE || stable == MULTIPLE));
}

void resetDecision() {
  raw = stable = candidate = UNKNOWN;
  confirmations = 0;
}

void confirmDecision(Direction next) {
  raw = next;
  if (raw == UNKNOWN) { // Unknown must not retain a stale clear/detection state.
    resetDecision();
    return;
  }
  if (candidate != raw) { candidate = raw; confirmations = 1; }
  else if (confirmations < CONFIRM_FRAMES) ++confirmations;
  if (confirmations >= CONFIRM_FRAMES) stable = candidate;
}

void collectZones(ZoneStats z[3]) {
  for (int r = ROW_FIRST; r <= ROW_LAST; ++r) {
    for (int physicalColumn = 0; physicalColumn < 8; ++physicalColumn) {
      int sourceColumn = flipColumns ? 7 - physicalColumn : physicalColumn;
      int zone = r * 8 + sourceColumn;
      int target = zone * VL53L5CX_NB_TARGET_PER_ZONE;
      int distance = data.distance_mm[target];
      if (data.nb_target_detected[zone] == 0 ||
          data.target_status[target] != 5 || distance <= 0) continue;
      int sector = physicalColumn <= 2 ? 0 : (physicalColumn <= 4 ? 1 : 2);
      ++z[sector].valid;
      if (z[sector].minimum < 0 || distance < z[sector].minimum)
        z[sector].minimum = distance;
      if (distance < THRESHOLD_MM) ++z[sector].near;
    }
  }
}

Direction classify(const ZoneStats z[3]) {
  bool l = z[0].valid >= MIN_VALID && z[0].near >= MIN_NEAR;
  bool c = z[1].valid >= MIN_VALID && z[1].near >= MIN_NEAR;
  bool r = z[2].valid >= MIN_VALID && z[2].near >= MIN_NEAR;
  if (c) return CENTRE;
  if (l && r) return MULTIPLE;
  if (l) return LEFT;
  if (r) return RIGHT;
  return z[0].valid >= MIN_VALID && z[1].valid >= MIN_VALID &&
         z[2].valid >= MIN_VALID ? NONE : UNKNOWN;
}

void finishRun(const char *reason) {
  running = false;
  setMotors(false, false);
  pulseDirection = UNKNOWN;
  Serial.printf("# SUMMARY run=%lu reason=%s frames=%d TP=%lu TN=%lu FP=%lu FN=%lu UNKNOWN=%lu switches=%lu read_errors=%lu\n",
    (unsigned long)runID, reason, samples, (unsigned long)counts[0],
    (unsigned long)counts[1], (unsigned long)counts[2],
    (unsigned long)counts[3], (unsigned long)counts[4],
    (unsigned long)stableSwitches, (unsigned long)readErrors);
}

void printHelp() {
  Serial.println("# Commands: RUN C 1600 | RUN L 1750 | RUN R 1850 | RUN N 0 | STOP | HELP");
  Serial.println("# Use millimetres and Newline. C/L/R = physical target position. N = clear baseline.");
  Serial.println("# Each run: 5 unlogged settling frames + 100 logged frames. Re-enter RUN to repeat.");
}

void handleCommand(char *line) {
  for (char *p = line; *p; ++p) *p = toupper((unsigned char)*p);
  if (!strcmp(line, "STOP")) { if (running) finishRun("STOPPED"); return; }
  if (!strcmp(line, "HELP")) { printHelp(); return; }
  char verb[8], pos, extra; int distance;
  if (sscanf(line, "%7s %c %d %c", verb, &pos, &distance, &extra) != 3 ||
      strcmp(verb, "RUN") || !strchr("LCRN", pos) || distance < 0 ||
      distance > 10000 || (pos != 'N' && distance == 0) ||
      (pos == 'N' && distance != 0)) {
    Serial.println("# Invalid command. Example: RUN C 1600. Baseline: RUN N 0.");
    return;
  }
  if (running) { Serial.println("# Run active. Wait for summary or send STOP."); return; }
  position = pos; referenceMM = distance;
  expected = pos == 'N' || distance >= THRESHOLD_MM ? NONE :
             (pos == 'L' ? LEFT : (pos == 'R' ? RIGHT : CENTRE));
  ++runID; samples = 0; warmup = WARMUP_FRAMES;
  memset(counts, 0, sizeof(counts)); stableSwitches = readErrors = 0;
  resetDecision(); pulseDirection = UNKNOWN; setMotors(false, false);
  trialStart = lastFrame = millis(); running = true;
  Serial.printf("# RUN id=%lu position=%c reference_mm=%d expected=%s threshold_mm=%d flip_columns=%d rows=2-5 rate_hz=10 min_valid=3 min_near=2 confirm_frames=2 settling_frames=5 frames=100 motor_level=110 pulse_ms=500 repeat_ms=1000\n",
    (unsigned long)runID, position, referenceMM, directionName(expected), THRESHOLD_MM, flipColumns);
  Serial.println("run,sample,position,reference_mm,threshold_mm,time_ms,elapsed_ms,left_min_mm,centre_min_mm,right_min_mm,left_valid,centre_valid,right_valid,left_near,centre_near,right_near,raw,stable,expected,binary_result,direction_match,command_left,command_right");
}

void readCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      commandBuffer[commandLength] = '\0';
      if (commandOverflow) Serial.println("# Command too long; discarded.");
      else if (commandLength) handleCommand(commandBuffer);
      commandLength = 0; commandOverflow = false;
    } else if (commandLength < sizeof(commandBuffer) - 1 && !commandOverflow) {
      commandBuffer[commandLength++] = c;
    } else commandOverflow = true;
  }
}

void processFrame(uint32_t now) {
  ZoneStats z[3]; collectZones(z);
  Direction previous = stable;
  confirmDecision(classify(z));
  if (warmup > 0) { --warmup; return; }
  if (stable != previous) ++stableSwitches;
  updateMotors(now);
  int outcome = stable == UNKNOWN ? 4 :
    (isDetection(expected) ? (isDetection(stable) ? 0 : 3) :
                             (isDetection(stable) ? 2 : 1));
  static const char *labels[] = {"TP", "TN", "FP", "FN", "UNKNOWN"};
  ++counts[outcome]; ++samples;
  // direction_match is separate from binary obstacle detection correctness.
  const char *match = stable == UNKNOWN ? "NA" : (stable == expected ? "YES" : "NO");
  Serial.printf("%lu,%d,%c,%d,%d,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%s,%s,%s,%s,%s,%d,%d\n",
    (unsigned long)runID, samples, position, referenceMM, THRESHOLD_MM,
    (unsigned long)now, (unsigned long)(now - trialStart),
    z[0].minimum, z[1].minimum, z[2].minimum,
    z[0].valid, z[1].valid, z[2].valid, z[0].near, z[1].near, z[2].near,
    directionName(raw), directionName(stable), directionName(expected), labels[outcome],
    match, commandLeft, commandRight);
  if (samples >= FRAMES_PER_RUN) finishRun("COMPLETE");
}

void configureMotor(Adafruit_DRV2605 &motor) {
  motor.useERM();
  motor.writeRegister8(0x17, MOTOR_CLAMP);
  // ERM open loop, signed RTP: level 0 stops, level 110 drives forward.
  motor.writeRegister8(0x1D, (motor.readRegister8(0x1D) | 0x20) & ~0x08);
  motor.setMode(DRV2605_MODE_REALTIME);
  motor.setRealtimeValue(0);
}

void fatal(const char *message) {
  Serial.println(message);
  while (true) delay(100);
}

void setup() {
  Serial.begin(115200); delay(1000);
  Wire.begin(LEFT_SDA, LEFT_SCL); Wire.setClock(400000);
  rightBus.begin(RIGHT_SDA, RIGHT_SCL); rightBus.setClock(400000);
  if (!motorLeft.begin(&Wire)) fatal("# ERROR: left driver missing on GPIO21/22.");
  configureMotor(motorLeft);
  if (!motorRight.begin(&rightBus)) fatal("# ERROR: right driver missing on GPIO32/33.");
  configureMotor(motorRight);
  Serial.println("# Initialising VL53L5CX; this may take several seconds.");
  if (!sensor.begin(0x29, rightBus)) fatal("# ERROR: VL53L5CX missing on GPIO32/33.");
  // Call AFTER begin: avoids the uninitialised I2C pointer in this library.
  sensor.setWireMaxPacketSize(128);
  if (!sensor.setResolution(64) || !sensor.setRangingFrequency(RATE_HZ) ||
      !sensor.startRanging()) fatal("# ERROR: sensor configuration failed.");
  Serial.println("# Experiment 12 ready. Place target BEFORE sending RUN.");
  printHelp();
}

void loop() {
  readCommands();
  uint32_t now = millis(); updateMotors(now);
  if (sensor.isDataReady()) {
    bool ok = sensor.getRangingData(&data);
    now = millis();
    if (running && ok) { lastFrame = now; processFrame(now); }
    else if (running && !ok) {
      ++readErrors; resetDecision(); setMotors(false, false);
      Serial.printf("# READ_ERROR run=%lu time_ms=%lu\n", (unsigned long)runID, (unsigned long)now);
    }
  }
  if (running && (uint32_t)(millis() - lastFrame) > TIMEOUT_MS) finishRun("SENSOR_TIMEOUT");
  delay(1);
}
