/*
  EXPERIMENT 15 — AUDIO WARNING FUNCTIONAL TEST
  Standard ESP32-WROOM / ESP32 DevKit.

  SENSOR:
    SDA -> GPIO32
    SCL -> GPIO33
    Keep existing sensor power/control connections.

  MAX98357A:
    BCLK -> GPIO26
    LRC  -> GPIO25
    DIN  -> GPIO27
    SD   -> 3V3
    VIN  -> regulated 5V
    GND  -> common GND
    GAIN -> unconnected

  SPEAKER:
    Connected across SPK+ and SPK-.
    Neither speaker wire connects to GND.

  SERIAL MONITOR:
    115200 baud, Newline.

  COMMANDS:
    TEST SLOW
    TEST MEDIUM
    TEST FAST

    RUN C 1600
    RUN C 1000
    RUN C 500
    RUN C 2000
    RUN N 0

    STOP
    HELP

  TEST = manual audio check, independent of sensor.
  RUN  = sensor-controlled recording.

  AUTO:
    5 settling frames, then 10 seconds recording.

  PATTERNS:
    SLOW:   1200 <= distance < 1800 mm
            200 ms ON, 1800 ms OFF.

    MEDIUM: 600 <= distance < 1200 mm
            200 ms ON, 800 ms OFF.

    FAST:   0 < distance < 600 mm
            200 ms ON, 300 ms OFF.

  Tone frequency: 1000 Hz.
  Volume is fixed throughout the experiment.

  IMPORTANT:
    Entered reference distance labels the trial.
    Measured sensor distances select the audio pattern.

    Logs describe software audio commands.
    Buffered audio can lag behind those commands.
    Record what you actually hear separately.
*/

#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <esp_arduino_version.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <atomic>
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error "This wiring is for classic ESP32, not ESP32-S3/C3."
#endif

#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <ESP_I2S.h>
I2SClass audio;
#else
#include <driver/i2s.h>
#endif

constexpr int SAMPLE_RATE = 16000;

// Low starting volume.
// Keep this unchanged between experimental runs.
constexpr int AMPLITUDE = 800;

constexpr uint32_t RUN_MS = 10000;
constexpr uint32_t ON_MS = 200;
constexpr uint32_t STALE_MS = 500;
constexpr uint32_t TIMEOUT_MS = 2000;

// One cycle of a 1000 Hz sine wave at 16000 samples/s.
const int16_t WAVE[16] = {
  0, 383, 707, 924, 1000, 924, 707, 383,
  0, -383, -707, -924, -1000, -924, -707, -383
};

std::atomic<bool> audioGate{false};
std::atomic<bool> audioFault{false};

TwoWire sensorBus(1);
SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData data;

enum Direction {
  UNKNOWN, NONE, LEFT, CENTRE, RIGHT, MULTIPLE
};

enum Pattern {
  P_UNKNOWN, OFF, SLOW, MEDIUM, FAST
};

struct Zones {
  int minimum = -1;
  int second = -1;
  int valid = 0;
  int near = 0;
};

struct State {
  Direction direction = UNKNOWN;
  Pattern pattern = P_UNKNOWN;
};

struct Timing {
  uint32_t rises = 0;
  uint32_t falls = 0;
  uint32_t periods = 0;
  uint32_t lastRise = 0;
  uint32_t onMin = 0;
  uint32_t onMax = 0;
  uint32_t periodMin = 0;
  uint32_t periodMax = 0;
};

// Explicit declarations for Arduino preprocessing.
const char *dirName(Direction d);
const char *patName(Pattern p);
uint32_t periodFor(Pattern p);
Pattern patternFor(int mm);
bool sameState(State a, State b);
void classifyFrame(Zones z[3], State &next, int &distance);
void confirmState(State next);
void startRun(bool manual, int reference, Pattern pattern);

State rawState;
State stableState;
State candidateState;

Pattern expectedPattern = OFF;
Pattern scheduledPattern = OFF;

Timing timing;

bool sensorReady = false;
bool running = false;
bool measuring = false;
bool manualMode = false;
bool gate = false;
bool staleReported = false;

int confirmations = 0;
int settling = 0;
int referenceMM = 0;

uint32_t runID = 0;
uint32_t measureStart = 0;
uint32_t commandStart = 0;
uint32_t lastGood = 0;
uint32_t phaseStart = 0;

uint32_t frames = 0;
uint32_t matches = 0;
uint32_t mismatches = 0;
uint32_t unknowns = 0;
uint32_t switches = 0;
uint32_t readErrors = 0;

char input[64];
size_t inputLength = 0;
bool inputOverflow = false;

const char *dirName(Direction d) {
  switch (d) {
    case NONE:     return "NONE";
    case LEFT:     return "LEFT";
    case CENTRE:   return "CENTRE";
    case RIGHT:    return "RIGHT";
    case MULTIPLE: return "MULTIPLE";
    default:       return "UNKNOWN";
  }
}

const char *patName(Pattern p) {
  switch (p) {
    case OFF:    return "OFF";
    case SLOW:   return "SLOW";
    case MEDIUM: return "MEDIUM";
    case FAST:   return "FAST";
    default:     return "UNKNOWN";
  }
}

uint32_t periodFor(Pattern p) {
  return p == SLOW ? 2000 :
         p == MEDIUM ? 1000 :
         p == FAST ? 500 : 0;
}

Pattern patternFor(int mm) {
  if (mm <= 0) return P_UNKNOWN;
  if (mm >= 1800) return OFF;
  if (mm >= 1200) return SLOW;
  return mm >= 600 ? MEDIUM : FAST;
}

bool sameState(State a, State b) {
  return a.direction == b.direction &&
         a.pattern == b.pattern;
}

void fatal(const char *message) {
  audioGate.store(false);
  Serial.println(message);

  while (true) {
    delay(1000);
  }
}

// Separate audio task continuously sends sound or silence.
// Both I2S channels carry identical samples.
void audioTask(void *) {
  int16_t buffer[128];
  uint32_t phase = 0;

  while (true) {
    bool enabled = audioGate.load();

    // 64 stereo frames = 4 ms at 16000 frames/s.
    for (int i = 0; i < 64; ++i) {
      int16_t value = enabled
        ? int32_t(WAVE[phase]) * AMPLITUDE / 1000
        : 0;

      phase = (phase + 1) % 16;

      buffer[2 * i] = value;
      buffer[2 * i + 1] = value;
    }

    size_t offset = 0;

    while (offset < sizeof(buffer)) {
      size_t written = 0;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
      written = audio.write(
        reinterpret_cast<uint8_t *>(buffer) + offset,
        sizeof(buffer) - offset
      );
#else
      esp_err_t error = i2s_write(
        I2S_NUM_0,
        reinterpret_cast<uint8_t *>(buffer) + offset,
        sizeof(buffer) - offset,
        &written,
        pdMS_TO_TICKS(1000)
      );

      if (error != ESP_OK) {
        written = 0;
      }
#endif

      if (written == 0) {
        audioGate.store(false);
        audioFault.store(true);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
        audio.end();
#else
        i2s_zero_dma_buffer(I2S_NUM_0);
        i2s_stop(I2S_NUM_0);
#endif

        vTaskDelete(nullptr);
        return;
      }

      offset += written;
    }
  }
}

void beginAudio() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3

  audio.setPins(26, 25, 27);

  if (!audio.begin(
        I2S_MODE_STD,
        SAMPLE_RATE,
        I2S_DATA_BIT_WIDTH_16BIT,
        I2S_SLOT_MODE_STEREO)) {
    fatal("# ERROR: audio initialization failed.");
  }

#else

  i2s_config_t config = {};

  config.mode =
    static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX);

  config.sample_rate = SAMPLE_RATE;
  config.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  config.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  config.dma_buf_count = 4;
  config.dma_buf_len = 64;
  config.tx_desc_auto_clear = true;

  if (i2s_driver_install(
        I2S_NUM_0, &config, 0, nullptr) != ESP_OK) {
    fatal("# ERROR: audio driver installation failed.");
  }

  i2s_pin_config_t pins = {};

  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = 26;
  pins.ws_io_num = 25;
  pins.data_out_num = 27;
  pins.data_in_num = I2S_PIN_NO_CHANGE;

  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
    fatal("# ERROR: audio pin configuration failed.");
  }

  i2s_zero_dma_buffer(I2S_NUM_0);

#endif

  if (xTaskCreate(
        audioTask, "audio", 4096,
        nullptr, 2, nullptr) != pdPASS) {
    fatal("# ERROR: could not start audio task.");
  }
}

void classifyFrame(
  Zones z[3], State &next, int &distance
) {
  // ROI rows 2-5; flip_columns = 1.
  for (int row = 2; row <= 5; ++row) {
    for (int col = 0; col < 8; ++col) {
      int zone = row * 8 + (7 - col);
      int target = zone * VL53L5CX_NB_TARGET_PER_ZONE;
      int mm = data.distance_mm[target];

      if (!data.nb_target_detected[zone] ||
          data.target_status[target] != 5 ||
          mm <= 0) {
        continue;
      }

      int sector = col <= 2 ? 0 : (col <= 4 ? 1 : 2);
      Zones &s = z[sector];

      ++s.valid;

      if (mm < 1800) {
        ++s.near;
      }

      if (s.minimum < 0 || mm < s.minimum) {
        s.second = s.minimum;
        s.minimum = mm;
      } else if (s.second < 0 || mm < s.second) {
        s.second = mm;
      }
    }
  }

  bool l = z[0].valid >= 3 && z[0].near >= 2;
  bool c = z[1].valid >= 3 && z[1].near >= 2;
  bool r = z[2].valid >= 3 && z[2].near >= 2;

  Direction d;

  // Same sector priority as Experiment 14.
  if (c) {
    d = CENTRE;
  } else if (l && r) {
    d = MULTIPLE;
  } else if (l) {
    d = LEFT;
  } else if (r) {
    d = RIGHT;
  } else if (
    z[0].valid >= 3 &&
    z[1].valid >= 3 &&
    z[2].valid >= 3
  ) {
    d = NONE;
  } else {
    d = UNKNOWN;
  }

  // Require a second valid zone to support urgency.
  if (d == LEFT) {
    distance = z[0].second;
  } else if (d == CENTRE) {
    distance = z[1].second;
  } else if (d == RIGHT) {
    distance = z[2].second;
  } else if (d == MULTIPLE) {
    distance = z[0].second < z[2].second
      ? z[0].second : z[2].second;
  } else {
    distance = -1;
  }

  Pattern p = d == NONE ? OFF :
              d == UNKNOWN ? P_UNKNOWN :
              patternFor(distance);

  next = {d, p};
}

void resetDecision() {
  rawState = stableState = candidateState = State{};
  confirmations = 0;
}

void confirmState(State next) {
  rawState = next;

  if (next.direction == UNKNOWN ||
      next.pattern == P_UNKNOWN) {
    resetDecision();
    return;
  }

  if (!sameState(next, candidateState)) {
    candidateState = next;
    confirmations = 1;
  } else if (confirmations < 2) {
    ++confirmations;
  }

  if (confirmations >= 2) {
    stableState = candidateState;
  }
}

void rangeAdd(
  uint32_t value,
  uint32_t count,
  uint32_t &low,
  uint32_t &high
) {
  if (count == 1 || value < low) low = value;
  if (count == 1 || value > high) high = value;
}

void setGate(bool on, const char *reason) {
  if (gate == on) return;

  uint32_t now = millis();

  gate = on;
  audioGate.store(on);

  if (on) {
    if (timing.rises) {
      ++timing.periods;

      rangeAdd(
        now - timing.lastRise,
        timing.periods,
        timing.periodMin,
        timing.periodMax
      );
    }

    ++timing.rises;
    timing.lastRise = now;
  } else {
    ++timing.falls;

    rangeAdd(
      now - timing.lastRise,
      timing.falls,
      timing.onMin,
      timing.onMax
    );
  }

  Serial.printf(
    "# EDGE run=%lu time_ms=%lu elapsed_ms=%lu "
    "audio_command=%d pattern=%s reason=%s\n",
    (unsigned long)runID,
    (unsigned long)now,
    (unsigned long)(
      now - (measuring ? measureStart : commandStart)
    ),
    on,
    patName(scheduledPattern),
    reason
  );
}

void silence(const char *reason) {
  setGate(false, reason);
  scheduledPattern = OFF;
}

void updateAudio() {
  if (!running ||
      !measuring ||
      audioFault.load() ||
      (!manualMode &&
       uint32_t(millis() - lastGood) > STALE_MS)) {
    silence("INACTIVE_OR_STALE");
    return;
  }

  Pattern p = stableState.pattern;

  if (periodFor(p) == 0) {
    silence("OFF_OR_UNKNOWN");
    return;
  }

  if (p != scheduledPattern) {
    silence("PATTERN_CHANGE");
    scheduledPattern = p;
    phaseStart = millis();
  }

  bool on =
    uint32_t(millis() - phaseStart) % periodFor(p) < ON_MS;

  setGate(on, "PATTERN");
}

void finishRun(const char *reason) {
  silence(reason);
  running = false;

  Serial.printf(
    "# SUMMARY run=%lu mode=%s reason=%s duration_ms=%lu "
    "frames=%lu matching_frames=%lu pattern_mismatch=%lu "
    "unknown_frames=%lu state_switches=%lu read_errors=%lu "
    "audio_fault=%d\n",
    (unsigned long)runID,
    manualMode ? "MANUAL" : "AUTO",
    reason,
    (unsigned long)(
      measuring ? uint32_t(millis() - measureStart) : 0
    ),
    (unsigned long)frames,
    (unsigned long)matches,
    (unsigned long)mismatches,
    (unsigned long)unknowns,
    (unsigned long)switches,
    (unsigned long)readErrors,
    int(audioFault.load())
  );

  Serial.printf(
    "# TIMING run=%lu rising_commands=%lu on_intervals=%lu "
    "on_min_ms=%lu on_max_ms=%lu periods=%lu "
    "period_min_ms=%lu period_max_ms=%lu\n",
    (unsigned long)runID,
    (unsigned long)timing.rises,
    (unsigned long)timing.falls,
    (unsigned long)timing.onMin,
    (unsigned long)timing.onMax,
    (unsigned long)timing.periods,
    (unsigned long)timing.periodMin,
    (unsigned long)timing.periodMax
  );

  Serial.println(
    "# NOTE: command times only; buffered audio can lag. "
    "Record heard sound separately. "
    "Unknown frames are not clear-scene successes."
  );
}

void serviceRun() {
  if (!running) return;

  uint32_t now = millis();

  if (audioFault.load()) {
    finishRun("AUDIO_ERROR");
    return;
  }

  if (measuring &&
      uint32_t(now - measureStart) >= RUN_MS) {
    finishRun("COMPLETE");
    return;
  }

  if (!manualMode &&
      uint32_t(now - lastGood) > TIMEOUT_MS) {
    finishRun("SENSOR_TIMEOUT");
    return;
  }

  if (!manualMode &&
      uint32_t(now - lastGood) > STALE_MS &&
      !staleReported) {
    resetDecision();
    silence("STALE_DATA");
    staleReported = true;

    Serial.println(
      "# STALE: no fresh sensor data; audio stopped."
    );
  }

  updateAudio();
}

void printHelp() {
  Serial.println(
    "# RUN C 1600 | RUN C 1000 | RUN C 500 | "
    "RUN C 2000 | RUN N 0"
  );

  Serial.println(
    "# TEST SLOW | TEST MEDIUM | TEST FAST | STOP | HELP"
  );

  Serial.println(
    "# Place target before RUN. "
    "Five settling frames, then 10 seconds."
  );
}

void startRun(
  bool manual,
  int reference,
  Pattern pattern
) {
  silence("NEW_RUN");
  resetDecision();
  timing = Timing{};

  manualMode = manual;
  referenceMM = reference;
  ++runID;

  expectedPattern = manual ? pattern :
    (reference == 0 ? OFF : patternFor(reference));

  frames = matches = mismatches = unknowns = 0;
  switches = readErrors = 0;

  commandStart = lastGood = millis();
  measureStart = commandStart;

  staleReported = false;
  settling = manual ? 0 : 5;
  measuring = manual;
  running = true;

  if (manual) {
    stableState = {CENTRE, pattern};
  }

  Serial.printf(
    "# RUN id=%lu experiment=15 mode=%s reference_mm=%d "
    "expected_pattern=%s rows=2-5 flip_columns=1 rate_hz=10 "
    "threshold_mm=1800 min_valid=3 min_near=2 confirm_frames=2 "
    "settling_frames=%d duration_ms=10000 tone_hz=1000 "
    "amplitude=%d on_ms=200 slow_period_ms=2000 "
    "medium_period_ms=1000 fast_period_ms=500 "
    "distance_rule=second_smallest_active_sector\n",
    (unsigned long)runID,
    manual ? "MANUAL" : "AUTO",
    referenceMM,
    patName(expectedPattern),
    settling,
    AMPLITUDE
  );

  if (manual) {
    Serial.println(
      "# MANUAL sensor_driven=0; "
      "frame counts are not sensor validation."
    );
  } else {
    Serial.println(
      "run,sample,reference_mm,time_ms,elapsed_ms,"
      "left_min_mm,centre_min_mm,right_min_mm,"
      "left_valid,centre_valid,right_valid,"
      "left_near,centre_near,right_near,"
      "pattern_distance_mm,raw_direction,stable_direction,"
      "raw_pattern,selected_pattern,expected_pattern,"
      "pattern_match,audio_command"
    );
  }

  updateAudio();
}

void handleCommand(char *line) {
  for (char *p = line; *p; ++p) {
    *p = toupper(static_cast<unsigned char>(*p));
  }

  if (!strcmp(line, "HELP") || !strcmp(line, "H")) {
    printHelp();
    return;
  }

  if (!strcmp(line, "STOP") || !strcmp(line, "S")) {
    if (running) {
      finishRun("STOPPED");
    } else {
      silence("STOPPED");
    }
    return;
  }

  if (running) {
    Serial.println(
      "# Busy. Wait for SUMMARY or send STOP."
    );
    return;
  }

  if (audioFault.load()) {
    Serial.println(
      "# Audio failed. Correct fault and reset board."
    );
    return;
  }

  char verb[8], pos, word[12], extra;
  int mm;

  if (sscanf(
        line, "%7s %c %d %c",
        verb, &pos, &mm, &extra) == 3 &&
      !strcmp(verb, "RUN")) {

    bool valid =
      (pos == 'C' && mm > 0 && mm <= 10000) ||
      (pos == 'N' && mm == 0);

    if (!valid) {
      Serial.println(
        "# Use RUN C distance_mm or RUN N 0."
      );
      return;
    }

    if (!sensorReady) {
      Serial.println(
        "# Sensor unavailable. Only manual TEST is allowed."
      );
      return;
    }

    startRun(false, mm, OFF);
    return;
  }

  if (sscanf(
        line, "%7s %11s %c",
        verb, word, &extra) == 2 &&
      !strcmp(verb, "TEST")) {

    Pattern p = !strcmp(word, "SLOW") ? SLOW :
                !strcmp(word, "MEDIUM") ? MEDIUM :
                !strcmp(word, "FAST") ? FAST :
                P_UNKNOWN;

    if (p != P_UNKNOWN) {
      startRun(true, -1, p);
      return;
    }
  }

  Serial.println(
    "# Invalid command. Send HELP. "
    "Set line ending to Newline."
  );
}

void readCommands() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\r') continue;

    if (c == '\n') {
      input[inputLength] = '\0';

      if (inputOverflow) {
        Serial.println("# Command too long; discarded.");
      } else if (inputLength) {
        handleCommand(input);
      }

      inputLength = 0;
      inputOverflow = false;
    } else if (
      inputLength < sizeof(input) - 1 &&
      !inputOverflow
    ) {
      input[inputLength++] = c;
    } else {
      inputOverflow = true;
    }
  }
}

void processFrame(uint32_t now) {
  Zones z[3];
  State next;
  int distance;

  State previous = stableState;

  classifyFrame(z, next, distance);
  confirmState(next);

  if (settling > 0) {
    --settling;
    return;
  }

  bool first = !measuring;

  if (first) {
    measuring = true;
    measureStart = now;

    Serial.printf(
      "# MEASURE_BEGIN run=%lu time_ms=%lu\n",
      (unsigned long)runID,
      (unsigned long)now
    );
  }

  if (uint32_t(now - measureStart) >= RUN_MS) {
    finishRun("COMPLETE");
    return;
  }

  if (!first && !sameState(previous, stableState)) {
    ++switches;
  }

  updateAudio();
  ++frames;

  bool unknown =
    stableState.direction == UNKNOWN ||
    stableState.pattern == P_UNKNOWN;

  bool match = stableState.pattern == expectedPattern;

  if (unknown) {
    ++unknowns;
  } else if (match) {
    ++matches;
  } else {
    ++mismatches;
  }

  Serial.printf(
    "%lu,%lu,%d,%lu,%lu,"
    "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,"
    "%s,%s,%s,%s,%s,%s,%d\n",
    (unsigned long)runID,
    (unsigned long)frames,
    referenceMM,
    (unsigned long)now,
    (unsigned long)(now - measureStart),
    z[0].minimum,
    z[1].minimum,
    z[2].minimum,
    z[0].valid,
    z[1].valid,
    z[2].valid,
    z[0].near,
    z[1].near,
    z[2].near,
    distance,
    dirName(rawState.direction),
    dirName(stableState.direction),
    patName(rawState.pattern),
    patName(stableState.pattern),
    patName(expectedPattern),
    unknown ? "NA" : (match ? "YES" : "NO"),
    int(gate)
  );
}

// Clear previous DRV2605L real-time motor commands, if present.
// No motor warnings are generated during this audio experiment.
void quietDriver(TwoWire &bus) {
  bus.beginTransmission(0x5A);
  bus.write(0x02);
  bus.write(0);
  bus.endTransmission();
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(21, 22);
  Wire.setClock(400000);

  sensorBus.begin(32, 33);
  sensorBus.setClock(400000);

  quietDriver(Wire);
  quietDriver(sensorBus);

  Serial.println(
    "# Initializing VL53L5CX; please wait."
  );

  sensorReady = sensor.begin(0x29, sensorBus);

  if (sensorReady) {
    // Must follow sensor.begin().
    sensor.setWireMaxPacketSize(128);

    sensorReady =
      sensor.setResolution(64) &&
      sensor.setRangingFrequency(10) &&
      sensor.startRanging();
  }

  if (!sensorReady) {
    Serial.println(
      "# Sensor initialization failed; manual TEST only."
    );
  }

  beginAudio();

  Serial.println(
    "# Experiment 15 ready. Speaker silent between runs."
  );

  printHelp();
}

void loop() {
  readCommands();
  serviceRun();

  if (running &&
      !manualMode &&
      sensorReady &&
      sensor.isDataReady()) {

    bool ok = sensor.getRangingData(&data);
    uint32_t now = millis();

    serviceRun();

    if (running && ok) {
      lastGood = now;
      staleReported = false;
      processFrame(now);
    } else if (running && !ok) {
      ++readErrors;
      resetDecision();
      silence("READ_ERROR");

      Serial.println("# READ_ERROR: audio stopped.");
    }
  }

  serviceRun();
  delay(1);
}