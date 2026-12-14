#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
// If your VL53L5CX is still wired to the second bus pins, use 32 and 33.
constexpr bool USE_GPIO_CONTROL_PINS = true;
// Set false if PWR_EN/LPn are tied to 3.3V and I2C_RST is unconnected.
constexpr int PWR_EN_PIN = 25;
constexpr int LPN_PIN = 26;
constexpr int I2C_RST_PIN = 27;
constexpr uint16_t THRESHOLD_MM = 1800;
constexpr uint8_t RATE_HZ = 10;
constexpr uint32_t SETTLE_MS = 1000;
constexpr uint32_t RECORD_MS = 3000;
constexpr uint8_t CENTRAL_ZONES[4] = {27, 28, 35, 36};
constexpr uint8_t MIN_VALID_ZONES = 3;
constexpr bool LOG_ALL_ZONES = false;

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData data;
bool trialActive = false;
bool recordingAnnounced = false;
uint32_t trialStarted = 0, trialId = 0;
uint32_t frames = 0, validFrames = 0, warningFrames = 0, readErrors = 0;
uint32_t firstWarningMs = 0;
bool warningAny = false;
char groundTruth = 'N';
long referenceMm = 0;
char condition[24] = "";
char commandBuffer[64];
size_t commandLength = 0;
bool commandOverflow = false;
uint32_t totalTP = 0, totalFN = 0, totalFP = 0, totalTN = 0;
uint32_t totalNoData = 0, totalFrames = 0, totalInvalid = 0, totalReadErrors = 0;
uint32_t conditionTrials[7] = {}; // A-F, then OTHER.

void rate(uint32_t numerator, uint32_t denominator) {
  if (!denominator) Serial.print("NA");
  else Serial.print(100.0f * numerator / denominator, 2);
}

void printSummary() {
  Serial.println("SUMMARY_HEADER,trials,TP,FN,FP,TN,detection_rate_percent,missed_detection_rate_percent,false_positive_rate_percent,no_usable_data_trials,frames,invalid_frames,read_errors");
  Serial.print("SUMMARY,"); Serial.print(totalTP + totalFN + totalFP + totalTN);
  Serial.print(','); Serial.print(totalTP);
  Serial.print(','); Serial.print(totalFN);
  Serial.print(','); Serial.print(totalFP);
  Serial.print(','); Serial.print(totalTN);
  Serial.print(','); rate(totalTP, totalTP + totalFN);
  Serial.print(','); rate(totalFN, totalTP + totalFN);
  Serial.print(','); rate(totalFP, totalFP + totalTN);
  Serial.print(','); Serial.print(totalNoData);
  Serial.print(','); Serial.print(totalFrames);
  Serial.print(','); Serial.print(totalInvalid);
  Serial.print(','); Serial.println(totalReadErrors);
  Serial.println("COUNT_HEADER,condition,trials");
  for (int i = 0; i < 7; ++i) {
    Serial.print("COUNT,");
    if (i < 6) Serial.print(static_cast<char>('A' + i)); else Serial.print("OTHER");
    Serial.print(','); Serial.println(conditionTrials[i]);
  }
}

void emitHeaders() {
  Serial.println("# CONFIG threshold_mm=1800 resolution=64 rate_hz=10 zones=27|28|35|36 validity=status5_and_positive_distance min_valid_zones=3 aggregation=mean temporal_filter=none settle_ms=1000 record_ms=3000");
  Serial.print("FRAME_HEADER,trial_id,condition,ground_truth,reference_mm,frame,elapsed_ms,valid_zones,central_mean_mm,decision");
  for (int i = 0; i < (LOG_ALL_ZONES ? 64 : 4); ++i) {
    int zone = LOG_ALL_ZONES ? i : CENTRAL_ZONES[i];
    Serial.print(",z"); Serial.print(zone); Serial.print("_mm,s"); Serial.print(zone);
  }
  Serial.println();
  Serial.println("TRIAL_HEADER,trial_id,condition,ground_truth,reference_mm,threshold_mm,settle_ms,record_ms,frames,valid_frames,invalid_frames,read_errors,warning_frames,warning_any,first_warning_ms,no_usable_data,result");
  Serial.println("# COMMANDS P,1000,A | N,2200,D | N,0,F | H=help | S=summary | R=reset counts. Use a newline.");
}

void ready() { Serial.println("# READY"); }

void fatal(const char *message) {
  Serial.print("# FATAL "); Serial.println(message);
  while (true) delay(1000);
}

void finishTrial() {
  const char *result = groundTruth == 'P'
      ? (warningAny ? "TP" : "FN") : (warningAny ? "FP" : "TN");
  if (groundTruth == 'P') { if (warningAny) ++totalTP; else ++totalFN; }
  else { if (warningAny) ++totalFP; else ++totalTN; }
  totalNoData += validFrames == 0 ? 1 : 0;
  totalFrames += frames; totalInvalid += frames - validFrames; totalReadErrors += readErrors;
  int conditionIndex = strlen(condition) == 1 && condition[0] >= 'A' && condition[0] <= 'F'
      ? condition[0] - 'A' : 6;
  ++conditionTrials[conditionIndex];
  Serial.print("TRIAL,"); Serial.print(trialId);
  Serial.print(','); Serial.print(condition);
  Serial.print(','); Serial.print(groundTruth);
  Serial.print(','); Serial.print(referenceMm);
  Serial.print(','); Serial.print(THRESHOLD_MM);
  Serial.print(','); Serial.print(SETTLE_MS);
  Serial.print(','); Serial.print(RECORD_MS);
  Serial.print(','); Serial.print(frames);
  Serial.print(','); Serial.print(validFrames);
  Serial.print(','); Serial.print(frames - validFrames);
  Serial.print(','); Serial.print(readErrors);
  Serial.print(','); Serial.print(warningFrames);
  Serial.print(','); Serial.print(warningAny ? 1 : 0);
  Serial.print(',');
  if (warningAny) Serial.print(firstWarningMs);
  Serial.print(','); Serial.print(validFrames == 0 ? 1 : 0);
  Serial.print(','); Serial.println(result);
  trialActive = false;
  ready();
}

void handleCommand(char *line) {
  if (!strcmp(line, "H") || !strcmp(line, "h")) {
    if (trialActive) { Serial.println("# BUSY"); return; }
    emitHeaders(); ready(); return;
  }
  if (trialActive) { Serial.println("# BUSY wait for READY"); return; }
  if (!strcmp(line, "S") || !strcmp(line, "s")) { printSummary(); ready(); return; }
  if (!strcmp(line, "R") || !strcmp(line, "r")) {
    totalTP = totalFN = totalFP = totalTN = totalNoData = 0;
    totalFrames = totalInvalid = totalReadErrors = trialId = 0;
    memset(conditionTrials, 0, sizeof(conditionTrials));
    Serial.println("# RESET counts cleared; previous Serial Monitor text is unchanged");
    ready(); return;
  }
  char *kind = strtok(line, ",");
  char *distance = strtok(nullptr, ",");
  char *label = strtok(nullptr, ",");
  char *extra = strtok(nullptr, ",");
  if (!kind || !distance || !label || extra || strlen(kind) != 1 ||
      strlen(label) == 0 || strlen(label) >= sizeof(condition)) {
    Serial.println("# ERROR use P,1000,A or N,2200,D or N,0,F"); ready(); return;
  }
  char gt = toupper(static_cast<unsigned char>(kind[0]));
  char *end = nullptr;
  long ref = strtol(distance, &end, 10);
  bool goodLabel = true;
  for (size_t i = 0; label[i]; ++i)
    if (!isalnum(static_cast<unsigned char>(label[i])) && label[i] != '_') goodLabel = false;
  if (end == distance || *end || ref < 0 || ref > 100000 || !goodLabel ||
      (gt != 'P' && gt != 'N') ||
      (gt == 'P' && (ref == 0 || ref >= THRESHOLD_MM)) ||
      (gt == 'N' && ref != 0 && ref < THRESHOLD_MM)) {
    Serial.println("# ERROR P requires 0<reference<1800; N requires reference>=1800 or 0; label must be alphanumeric/underscore");
    ready(); return;
  }
  groundTruth = gt; referenceMm = ref; strcpy(condition, label);
  ++trialId;
  frames = validFrames = warningFrames = readErrors = 0;
  warningAny = false; firstWarningMs = 0;
  recordingAnnounced = false;
  Serial.print("# START trial="); Serial.print(trialId);
  Serial.print(" condition="); Serial.println(condition);
  trialStarted = millis();
  trialActive = true;
}

void readCommands() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      if (commandOverflow) {
        Serial.println("# ERROR command too long");
        if (!trialActive) ready();
      } else if (commandLength) {
        commandBuffer[commandLength] = '\0';
        handleCommand(commandBuffer);
      }
      commandLength = 0; commandOverflow = false;
    } else if (commandLength < sizeof(commandBuffer) - 1) {
      commandBuffer[commandLength++] = c;
    } else commandOverflow = true;
  }
}

void logFrame(uint32_t elapsedMs) {
  uint8_t validCount = 0;
  int32_t totalMm = 0;
  for (uint8_t zone : CENTRAL_ZONES) {
    int index = zone * VL53L5CX_NB_TARGET_PER_ZONE;
    int distance = data.distance_mm[index];
    if (data.nb_target_detected[zone] > 0 && data.target_status[index] == 5 && distance > 0) {
      ++validCount; totalMm += distance;
    }
  }
  bool valid = validCount >= MIN_VALID_ZONES;
  // Integer comparison avoids rounding around the threshold.
  bool warning = valid && totalMm < static_cast<int32_t>(THRESHOLD_MM) * validCount;
  ++frames;
  if (valid) ++validFrames;
  if (warning) {
    ++warningFrames;
    if (!warningAny) firstWarningMs = elapsedMs;
    warningAny = true;
  }
  Serial.print("FRAME,"); Serial.print(trialId);
  Serial.print(','); Serial.print(condition);
  Serial.print(','); Serial.print(groundTruth);
  Serial.print(','); Serial.print(referenceMm);
  Serial.print(','); Serial.print(frames);
  Serial.print(','); Serial.print(elapsedMs);
  Serial.print(','); Serial.print(validCount);
  Serial.print(',');
  if (valid) Serial.print(static_cast<float>(totalMm) / validCount, 2);
  Serial.print(',');
  if (!valid) Serial.print("UNKNOWN"); else Serial.print(warning ? 1 : 0);
  for (int i = 0; i < (LOG_ALL_ZONES ? 64 : 4); ++i) {
    int zone = LOG_ALL_ZONES ? i : CENTRAL_ZONES[i];
    int index = zone * VL53L5CX_NB_TARGET_PER_ZONE;
    Serial.print(','); Serial.print(data.distance_mm[index]);
    Serial.print(','); Serial.print(data.target_status[index]);
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("# BOOT Experiment11_VL53L5CX_1800mm v1");
  if (USE_GPIO_CONTROL_PINS) {
    pinMode(PWR_EN_PIN, OUTPUT); pinMode(LPN_PIN, OUTPUT); pinMode(I2C_RST_PIN, OUTPUT);
    digitalWrite(PWR_EN_PIN, LOW); digitalWrite(LPN_PIN, LOW); digitalWrite(I2C_RST_PIN, LOW);
    delay(10); digitalWrite(PWR_EN_PIN, HIGH);
    delay(10); digitalWrite(LPN_PIN, HIGH); delay(10);
  }
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Wire.setTimeOut(50);
  Serial.println("# INITIALIZING sensor; this can take several seconds");
  if (!sensor.begin()) fatal("sensor.begin failed; check power, I2C pins, LPn and PWR_EN");
  // Calling this before begin() caused a crash in the earlier setup.
  sensor.setWireMaxPacketSize(128);
  if (!sensor.setResolution(64)) fatal("setResolution failed");
  if (!sensor.setRangingFrequency(RATE_HZ)) fatal("setRangingFrequency failed");
  if (!sensor.setRangingMode(SF_VL53L5CX_RANGING_MODE::CONTINUOUS)) fatal("setRangingMode failed");
  if (!sensor.startRanging()) fatal("startRanging failed");
  emitHeaders(); ready();
}

void loop() {
  readCommands();
  uint32_t sinceStart = millis() - trialStarted;
  if (trialActive && sinceStart >= SETTLE_MS + RECORD_MS) {
    finishTrial();
  } else if (trialActive && sinceStart >= SETTLE_MS && !recordingAnnounced) {
    Serial.println("# RECORDING keep the scene still");
    recordingAnnounced = true;
  }
  // Keep reading while idle and settling; never score those frames.
  if (sensor.isDataReady()) {
    bool ok = sensor.getRangingData(&data);
    sinceStart = millis() - trialStarted;
    bool inWindow = trialActive && sinceStart >= SETTLE_MS && sinceStart < SETTLE_MS + RECORD_MS;
    if (inWindow && ok) logFrame(sinceStart - SETTLE_MS);
    else if (inWindow && !ok) {
      ++readErrors;
      Serial.print("# READ_ERROR trial="); Serial.println(trialId);
    }
  }
  delay(1);
}
