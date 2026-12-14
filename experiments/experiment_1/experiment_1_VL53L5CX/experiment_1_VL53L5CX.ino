#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <stdio.h>
#include <string.h>

#define SDA_PIN 32
#define SCL_PIN 33

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData data;


// =====================================================
// EXPERIMENT SETTINGS
// =====================================================

// Change these two values before each recording.
const int REFERENCE_DISTANCE_MM = 2000;
const uint16_t RUN_ID = 3;

// Number of official attempts to record.
const uint16_t NUM_ATTEMPTS = 100;

// Discard five successfully retrieved warm-up frames.
const uint8_t WARMUP_FRAMES = 5;

// Abort startup if five frames cannot be retrieved
// within this many warm-up attempts.
const uint8_t MAX_WARMUP_ATTEMPTS = 10;

// Preserve the original sensor configuration.
const uint8_t RESOLUTION = 64;          // 8 x 8 zones
const uint8_t RANGING_FREQUENCY_HZ = 10;

// Maximum polling time for a new frame per attempt.
// This is a logging timeout, not a distance limit.
const uint32_t DATA_TIMEOUT_MS = 1000;

// First target in each of the four central zones.
const uint8_t CENTRAL_ZONES[4] = {27, 28, 35, 36};


// =====================================================
// LOGGER RESULT CODES
// =====================================================

// These are program codes, not sensor target statuses.
const int FRAME_OK = 0;
const int DATA_TIMEOUT = 1;
const int READY_CHECK_FAILED = 2;
const int FRAME_READ_FAILED = 3;

// Used when an API operation was not called.
const int NOT_CALLED = 999;


// =====================================================
// COUNTERS
// =====================================================

uint16_t attemptNumber = 0;
uint16_t receivedCount = 0;
uint16_t acceptedCount = 0;

uint16_t invalidCentralCount = 0;
uint16_t timeoutCount = 0;
uint16_t readyFailureCount = 0;
uint16_t readFailureCount = 0;

uint8_t warmupCount = 0;
uint8_t warmupAttempts = 0;

bool rangingStarted = false;
bool finished = false;


// =====================================================
// MEDIAN OF FOUR VALUES
// =====================================================

int medianOfFour(int a, int b, int c, int d)
{
  int values[4] = {a, b, c, d};

  for (int i = 0; i < 3; i++)
  {
    for (int j = i + 1; j < 4; j++)
    {
      if (values[j] < values[i])
      {
        int temp = values[i];
        values[i] = values[j];
        values[j] = temp;
      }
    }
  }

  // Preserve the integer calculation from the original code.
  // For positive distances, a half-millimetre result is rounded down.
  return (values[1] + values[2]) / 2;
}


// =====================================================
// CHECK THE MOST RECENT LIBRARY OPERATION
// =====================================================

bool lastOperationOK()
{
  return sensor.lastError.lastErrorCode ==
         SF_VL53L5CX_ERROR_TYPE::NO_ERROR;
}


// =====================================================
// WAIT FOR AND RETRIEVE ONE FRAME
// =====================================================

int readNextFrame(
  uint32_t &waitMs,
  int &readyCode,
  uint32_t &readyValue,
  int &readCode,
  uint32_t &readValue)
{
  uint32_t startTime = millis();

  readyCode = NOT_CALLED;
  readyValue = 0;

  readCode = NOT_CALLED;
  readValue = 0;

  int outcome = DATA_TIMEOUT;

  while ((uint32_t)(millis() - startTime) < DATA_TIMEOUT_MS)
  {
    bool ready = sensor.isDataReady();

    // Save the error immediately because another library
    // operation can replace it.
    readyCode = (int)sensor.lastError.lastErrorCode;
    readyValue = sensor.lastError.lastErrorValue;

    if (!lastOperationOK())
    {
      outcome = READY_CHECK_FAILED;
      break;
    }

    if (ready)
    {
      // Clear the previous result before retrieving a new frame.
      memset(&data, 0, sizeof(data));

      bool readOK = sensor.getRangingData(&data);

      readCode = (int)sensor.lastError.lastErrorCode;
      readValue = sensor.lastError.lastErrorValue;

      if (readOK && lastOperationOK())
      {
        outcome = FRAME_OK;
      }
      else
      {
        outcome = FRAME_READ_FAILED;
      }

      break;
    }

    delay(2);
  }

  waitMs = (uint32_t)(millis() - startTime);

  return outcome;
}


// =====================================================
// HANDLE INITIALIZATION OR WARM-UP FAILURE
// =====================================================

void setupFailed(const char *message)
{
  int code = (int)sensor.lastError.lastErrorCode;
  uint32_t value = sensor.lastError.lastErrorValue;

  finished = true;

  Serial.printf("# SETUP_FAILED: %s\n", message);

  Serial.printf(
    "# last_library_error_code=%d\n",
    code
  );

  Serial.printf(
    "# last_library_error_value=%lu\n",
    (unsigned long)value
  );

  Serial.printf(
    "# warmup_frames_received=%u\n",
    (unsigned int)warmupCount
  );

  Serial.println("# run_complete=NO");

  if (rangingStarted)
  {
    sensor.stopRanging();
    rangingStarted = false;
  }

  Serial.println("END_ABORTED");
}


// =====================================================
// FINISH THE RECORDING AND PRINT A SUMMARY
// =====================================================

void finishRun()
{
  finished = true;

  Serial.println("CSV_END");

  bool stopOK = sensor.stopRanging();

  rangingStarted = false;

  int stopCode = (int)sensor.lastError.lastErrorCode;
  uint32_t stopValue = sensor.lastError.lastErrorValue;

  Serial.println("# run_complete=YES");

  Serial.printf(
    "# planned_attempts=%u\n",
    (unsigned int)NUM_ATTEMPTS
  );

  Serial.printf(
    "# logged_attempts=%u\n",
    (unsigned int)attemptNumber
  );

  Serial.printf(
    "# frames_received=%u\n",
    (unsigned int)receivedCount
  );

  Serial.printf(
    "# accepted_attempts=%u\n",
    (unsigned int)acceptedCount
  );

  Serial.printf(
    "# invalid_central_frames=%u\n",
    (unsigned int)invalidCentralCount
  );

  Serial.printf(
    "# data_timeouts=%u\n",
    (unsigned int)timeoutCount
  );

  Serial.printf(
    "# ready_check_failures=%u\n",
    (unsigned int)readyFailureCount
  );

  Serial.printf(
    "# frame_read_failures=%u\n",
    (unsigned int)readFailureCount
  );

  // Includes all logged attempts in the denominator.
  Serial.printf(
    "# accepted_attempt_percent=%.2f\n",
    100.0 * acceptedCount / attemptNumber
  );

  // Includes only successfully retrieved frames
  // in the denominator.
  if (receivedCount > 0)
  {
    Serial.printf(
      "# central_acceptance_of_received_frames_percent=%.2f\n",
      100.0 * acceptedCount / receivedCount
    );
  }
  else
  {
    Serial.println(
      "# central_acceptance_of_received_frames_percent=NA"
    );
  }

  Serial.printf(
    "# stop_success=%s\n",
    stopOK ? "YES" : "NO"
  );

  Serial.printf(
    "# stop_error_code=%d\n",
    stopCode
  );

  Serial.printf(
    "# stop_error_value=%lu\n",
    (unsigned long)stopValue
  );

  Serial.println("END");
}


// =====================================================
// SETUP
// =====================================================

void setup()
{
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Serial.println("# experiment=VL53L5CX_extended_range");

  Serial.printf(
    "# run_id=%u\n",
    (unsigned int)RUN_ID
  );

  Serial.printf(
    "# reference_mm=%d\n",
    REFERENCE_DISTANCE_MM
  );

  Serial.println("# initializing_sensor");

  if (!sensor.begin(0x29, Wire))
  {
    setupFailed("sensor_initialization_failed");
    return;
  }

  Wire.setClock(400000);

  // Set 8 x 8 resolution.
  if (!sensor.setResolution(RESOLUTION))
  {
    setupFailed("could_not_set_resolution");
    return;
  }

  // Set the original 10 Hz frequency.
  if (!sensor.setRangingFrequency(RANGING_FREQUENCY_HZ))
  {
    setupFailed("could_not_set_ranging_frequency");
    return;
  }

  // Read back the configuration.
  uint8_t actualResolution = sensor.getResolution();

  if (!lastOperationOK() ||
      actualResolution != RESOLUTION)
  {
    setupFailed("resolution_readback_failed_or_mismatched");
    return;
  }

  uint8_t actualFrequency = sensor.getRangingFrequency();

  if (!lastOperationOK() ||
      actualFrequency != RANGING_FREQUENCY_HZ)
  {
    setupFailed("frequency_readback_failed_or_mismatched");
    return;
  }

  // Print settings with the recording.
  Serial.println("# i2c_clock_hz=400000");

  Serial.printf(
    "# resolution_zones=%u\n",
    (unsigned int)actualResolution
  );

  Serial.printf(
    "# requested_frequency_hz=%u\n",
    (unsigned int)actualFrequency
  );

  Serial.printf(
    "# targets_per_zone=%u\n",
    (unsigned int)VL53L5CX_NB_TARGET_PER_ZONE
  );

  Serial.println(
    "# selected_target=first_reported_target_per_zone"
  );

  Serial.println("# central_zones=27_28_35_36");

  Serial.println(
    "# acceptance=all_four_target_statuses_equal_5"
  );

  Serial.println(
    "# representative_distance=integer_median_of_four"
  );

  Serial.printf(
    "# data_timeout_ms=%lu\n",
    (unsigned long)DATA_TIMEOUT_MS
  );

  Serial.printf(
    "# warmup_frames_required=%u\n",
    (unsigned int)WARMUP_FRAMES
  );

  Serial.printf(
    "# max_warmup_attempts=%u\n",
    (unsigned int)MAX_WARMUP_ATTEMPTS
  );

  Serial.println("# api_error_code_999=not_called");

  Serial.println(
    "# zone_value_NA=frame_not_successfully_retrieved"
  );

  if (!sensor.startRanging())
  {
    setupFailed("could_not_start_ranging");
    return;
  }

  rangingStarted = true;

  // Discard five successfully retrieved frames.
  // Their central-zone statuses do not have to be 5.
  while (warmupCount < WARMUP_FRAMES &&
         warmupAttempts < MAX_WARMUP_ATTEMPTS)
  {
    warmupAttempts++;

    uint32_t waitMs;
    uint32_t readyValue;
    uint32_t readValue;

    int readyCode;
    int readCode;

    int outcome = readNextFrame(
      waitMs,
      readyCode,
      readyValue,
      readCode,
      readValue
    );

    if (outcome == FRAME_OK)
    {
      warmupCount++;
    }
    else
    {
      Serial.printf(
        "# warmup_failure: attempt=%u,outcome=%d,wait_ms=%lu,"
        "ready_code=%d,ready_value=%lu,"
        "read_code=%d,read_value=%lu\n",
        (unsigned int)warmupAttempts,
        outcome,
        (unsigned long)waitMs,
        readyCode,
        (unsigned long)readyValue,
        readCode,
        (unsigned long)readValue
      );

      if (outcome != DATA_TIMEOUT)
      {
        delay(100);
      }
    }
  }

  if (warmupCount < WARMUP_FRAMES)
  {
    setupFailed("five_warmup_frames_not_obtained");
    return;
  }

  Serial.printf(
    "# warmup_successes=%u\n",
    (unsigned int)warmupCount
  );

  Serial.printf(
    "# warmup_attempts=%u\n",
    (unsigned int)warmupAttempts
  );

  Serial.println("CSV_BEGIN");

  Serial.println(
    "attempt,time_ms,reference_mm,"
    "z27_mm,z27_status,"
    "z28_mm,z28_status,"
    "z35_mm,z35_status,"
    "z36_mm,z36_status,"
    "central_median_mm,central_status,"
    "run_id,frame_received,accepted,valid_zones,"
    "error_mm,wait_ms,"
    "ready_error_code,ready_error_value,"
    "read_error_code,read_error_value"
  );
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop()
{
  if (finished)
  {
    delay(10);
    return;
  }

  attemptNumber++;

  uint32_t waitMs;
  uint32_t readyValue;
  uint32_t readValue;

  int readyCode;
  int readCode;

  int outcome = readNextFrame(
    waitMs,
    readyCode,
    readyValue,
    readCode,
    readValue
  );

  // ESP32 logging timestamp, not an internal sensor timestamp.
  uint32_t timestamp = millis();

  bool frameReceived = (outcome == FRAME_OK);

  int distances[4] = {-1, -1, -1, -1};
  int statuses[4] = {-1, -1, -1, -1};

  int validZones = 0;
  int centralMedian = -1;

  bool accepted = false;

  const char *centralStatus = "invalid";

  char validZonesText[8] = "NA";
  char errorText[24] = "NA";

  if (frameReceived)
  {
    receivedCount++;

    for (int k = 0; k < 4; k++)
    {
      // With the default one-target configuration,
      // these indices are 27, 28, 35 and 36.
      int index =
        CENTRAL_ZONES[k] * VL53L5CX_NB_TARGET_PER_ZONE;

      distances[k] = data.distance_mm[index];
      statuses[k] = data.target_status[index];

      if (statuses[k] == 5)
      {
        validZones++;
      }
    }

    snprintf(
      validZonesText,
      sizeof(validZonesText),
      "%d",
      validZones
    );

    // Preserve the original strict four-zone criterion.
    accepted = (validZones == 4);

    if (accepted)
    {
      centralMedian = medianOfFour(
        distances[0],
        distances[1],
        distances[2],
        distances[3]
      );

      snprintf(
        errorText,
        sizeof(errorText),
        "%d",
        centralMedian - REFERENCE_DISTANCE_MM
      );

      centralStatus = "valid";
      acceptedCount++;
    }
    else
    {
      invalidCentralCount++;
    }
  }
  else if (outcome == DATA_TIMEOUT)
  {
    centralStatus = "data_timeout";
    timeoutCount++;
  }
  else if (outcome == READY_CHECK_FAILED)
  {
    centralStatus = "ready_check_failed";
    readyFailureCount++;
  }
  else
  {
    centralStatus = "frame_read_failed";
    readFailureCount++;
  }

  // ===================================================
  // PRINT CSV ROW
  // ===================================================

  Serial.printf(
    "%u,%lu,%d,",
    (unsigned int)attemptNumber,
    (unsigned long)timestamp,
    REFERENCE_DISTANCE_MM
  );

  for (int k = 0; k < 4; k++)
  {
    if (frameReceived)
    {
      // Retain actual values even if a zone is invalid.
      Serial.printf(
        "%d,%d,",
        distances[k],
        statuses[k]
      );
    }
    else
    {
      // No successfully retrieved frame:
      // never print values from an earlier frame.
      Serial.print("NA,NA,");
    }
  }

  Serial.printf(
    "%d,%s,%u,%u,%u,%s,%s,%lu,%d,%lu,%d,%lu\n",
    centralMedian,
    centralStatus,
    (unsigned int)RUN_ID,
    frameReceived ? 1U : 0U,
    accepted ? 1U : 0U,
    validZonesText,
    errorText,
    (unsigned long)waitMs,
    readyCode,
    (unsigned long)readyValue,
    readCode,
    (unsigned long)readValue
  );

  // Stop after exactly 100 official attempts.
  if (attemptNumber >= NUM_ATTEMPTS)
  {
    finishRun();
    return;
  }

  // Prevent rapid repeated attempts during API failures.
  if (outcome == READY_CHECK_FAILED ||
      outcome == FRAME_READ_FAILED)
  {
    delay(100);
  }
}