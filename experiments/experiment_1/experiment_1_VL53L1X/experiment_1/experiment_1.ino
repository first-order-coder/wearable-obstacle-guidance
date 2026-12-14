#include <Wire.h>
#include <Adafruit_VL53L1X.h>
#include <stdio.h>

#define SDA_PIN   21
#define SCL_PIN   22
#define XSHUT_PIN 18

Adafruit_VL53L1X vl53;

// -----------------------------------
// Experiment settings
// -----------------------------------

const uint16_t NUM_ATTEMPTS = 100;

// CHANGE THESE FOR EACH RECORDING
const int REFERENCE_DISTANCE_MM = 2500;
const uint16_t RUN_ID = 1;  // Use 1, 2 or 3

const uint16_t TIMING_BUDGET_MS = 100;

// Maximum wait for a new result.
// This is a logging timeout, not a warning-response requirement.
const uint32_t DATA_TIMEOUT_MS = 1000;

// API-error-column marker meaning the function was not called.
const int NOT_CALLED = 999;

// -----------------------------------
// Recording state
// -----------------------------------

uint16_t attemptNumber = 0;
uint16_t acceptedCount = 0;
uint16_t invalidRangeCount = 0;
uint16_t timeoutCount = 0;
uint16_t apiFailureCount = 0;

bool finished = false;

// -----------------------------------
// Convert sensor range status to text
// -----------------------------------

const char* getStatusText(uint8_t status) {
  switch (status) {
    case 0:
      return "valid";

    case 1:
      return "sigma_fail";

    case 2:
      return "signal_fail";

    case 7:
      return "wraparound";

    default:
      return "invalid_range";
  }
}

// -----------------------------------
// Report a setup failure
// -----------------------------------

void setupFailed(const char* message) {
  Serial.print("# SETUP_FAILED: ");
  Serial.println(message);

  finished = true;
}

// -----------------------------------
// Finish recording and print counters
// -----------------------------------

void finishRun(bool completed) {
  finished = true;

  int stopError = vl53.VL53L1X_StopRanging();

  Serial.println("CSV_END");

  Serial.printf("# run_complete=%s\n",
                completed ? "YES" : "NO");

  Serial.printf("# planned_attempts=%u\n",
                (unsigned int)NUM_ATTEMPTS);

  Serial.printf("# logged_attempts=%u\n",
                (unsigned int)attemptNumber);

  Serial.printf("# accepted=%u\n",
                (unsigned int)acceptedCount);

  Serial.printf("# invalid_range=%u\n",
                (unsigned int)invalidRangeCount);

  Serial.printf("# data_timeouts=%u\n",
                (unsigned int)timeoutCount);

  Serial.printf("# api_failure_attempts=%u\n",
                (unsigned int)apiFailureCount);

  if (attemptNumber > 0) {
    float acceptancePercentage =
        100.0f * acceptedCount / attemptNumber;

    Serial.printf("# acceptance_percent=%.2f\n",
                  acceptancePercentage);
  }

  Serial.printf("# stop_api_error=%d\n", stopError);

  Serial.println(completed ? "END" : "END_ABORTED");
}

// -----------------------------------
// Setup
// -----------------------------------

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Reset sensor using the existing XSHUT connection.
  pinMode(XSHUT_PIN, OUTPUT);

  digitalWrite(XSHUT_PIN, LOW);
  delay(20);

  digitalWrite(XSHUT_PIN, HIGH);
  delay(100);

  // Start I2C using the original pins and clock.
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  // Initialize sensor.
  if (!vl53.begin(0x29, &Wire)) {
    setupFailed("sensor_initialization_failed");
    return;
  }

  // Apply the original timing budget before starting ranging.
  if (!vl53.setTimingBudget(TIMING_BUDGET_MS)) {
    setupFailed("could_not_set_timing_budget");
    return;
  }

  // Read back the configuration.
  // Distance mode and intermeasurement period are not changed here.
  uint16_t actualMode = 0;
  uint16_t actualBudget = 0;
  uint16_t actualIntermeasurement = 0;

  int modeError =
      vl53.VL53L1X_GetDistanceMode(&actualMode);

  int budgetError =
      vl53.VL53L1X_GetTimingBudgetInMs(&actualBudget);

  int intervalError =
      vl53.VL53L1X_GetInterMeasurementInMs(
          &actualIntermeasurement);

  if (modeError != 0 ||
      budgetError != 0 ||
      intervalError != 0) {

    Serial.printf(
        "# configuration_read_errors: mode=%d,budget=%d,interval=%d\n",
        modeError, budgetError, intervalError);

    setupFailed("configuration_readback_failed");
    return;
  }

  if (actualBudget != TIMING_BUDGET_MS) {
    setupFailed("timing_budget_readback_does_not_match");
    return;
  }

  // Print metadata before the CSV data.
  Serial.println("# experiment=VL53L1X_extended_range");

  Serial.printf("# run_id=%u\n",
                (unsigned int)RUN_ID);

  Serial.printf("# reference_mm=%d\n",
                REFERENCE_DISTANCE_MM);

  Serial.println("# i2c_clock_hz=100000");

  Serial.printf("# timing_budget_ms=%u\n",
                (unsigned int)actualBudget);

  Serial.printf("# distance_mode=%u\n",
                (unsigned int)actualMode);

  Serial.println("# distance_mode_key=1_short_2_long");

  Serial.printf("# intermeasurement_readback_ms=%u\n",
                (unsigned int)actualIntermeasurement);

  Serial.printf("# data_timeout_ms=%lu\n",
                (unsigned long)DATA_TIMEOUT_MS);

  Serial.println("# roi=library_initialization_not_changed");
  Serial.println("# api_error_999=not_called");
  Serial.println("# missing_range_status=-1");

  // Start ranging.
  if (!vl53.startRanging()) {
    setupFailed("could_not_start_ranging");
    return;
  }

  // Preserve the original two-second startup delay.
  delay(2000);

  Serial.println("CSV_BEGIN");

  // The first six columns retain your original order.
  Serial.println(
      "attempt,time_ms,reference_mm,measured_mm,range_status,status,"
      "run_id,raw_distance_mm,error_mm,accepted,wait_ms,"
      "ready_error,status_error,distance_error,clear_error"
  );
}

// -----------------------------------
// Record one attempt per loop
// -----------------------------------

void loop() {
  if (finished) {
    delay(10);
    return;
  }

  attemptNumber++;

  uint32_t waitStart = millis();

  bool newData = false;
  uint8_t readyFlag = 0;

  int readyError = NOT_CALLED;
  int statusError = NOT_CALLED;
  int distanceError = NOT_CALLED;
  int clearError = NOT_CALLED;

  uint8_t rangeStatus = 255;
  uint16_t distance = 0;

  // Wait for a new result, checking for API errors.
  while ((uint32_t)(millis() - waitStart) < DATA_TIMEOUT_MS) {

    readyFlag = 0;

    readyError =
        vl53.VL53L1X_CheckForDataReady(&readyFlag);

    if (readyError != 0) {
      break;
    }

    if (readyFlag != 0) {
      newData = true;
      break;
    }

    delay(2);
  }

  uint32_t currentTime = millis();
  uint32_t waitTime = currentTime - waitStart;

  bool timedOut = !newData && readyError == 0;

  // Read both fields when a new result is available.
  // Preserve raw distance even if its range status is invalid.
  if (newData) {
    statusError =
        vl53.VL53L1X_GetRangeStatus(&rangeStatus);

    distanceError =
        vl53.VL53L1X_GetDistance(&distance);

    // Clear the result so it is not logged again.
    clearError =
        vl53.VL53L1X_ClearInterrupt();
  }

  bool transferOK =
      newData &&
      readyError == 0 &&
      statusError == 0 &&
      distanceError == 0 &&
      clearError == 0;

  bool accepted = transferOK && rangeStatus == 0;

  const char* statusText;

  if (accepted) {
    statusText = "valid";
    acceptedCount++;

  } else if (timedOut) {
    statusText = "data_timeout";
    timeoutCount++;

  } else if (!transferOK) {
    apiFailureCount++;

    if (readyError != 0) {
      statusText = "ready_check_failed";

    } else if (statusError != 0) {
      statusText = "status_read_failed";

    } else if (distanceError != 0) {
      statusText = "distance_read_failed";

    } else {
      statusText = "clear_interrupt_failed";
    }

  } else {
    statusText = getStatusText(rangeStatus);
    invalidRangeCount++;
  }

  // Missing sensor status is separate from a returned status code.
  int reportedStatus =
      (newData && statusError == 0)
          ? (int)rangeStatus
          : -1;

  long rawDistance =
      (newData && distanceError == 0)
          ? (long)distance
          : -1;

  long measuredDistance =
      accepted ? rawDistance : -1;

  // Only accepted measurements receive a distance error.
  char errorText[24];

  if (accepted) {
    long error =
        measuredDistance - REFERENCE_DISTANCE_MM;

    snprintf(errorText, sizeof(errorText), "%ld", error);

  } else {
    snprintf(errorText, sizeof(errorText), "NA");
  }

  // Print one CSV row for every attempt.
  Serial.printf(
      "%u,%lu,%d,%ld,%d,%s,%u,%ld,%s,%u,%lu,%d,%d,%d,%d\n",
      (unsigned int)attemptNumber,
      (unsigned long)currentTime,
      REFERENCE_DISTANCE_MM,
      measuredDistance,
      reportedStatus,
      statusText,
      (unsigned int)RUN_ID,
      rawDistance,
      errorText,
      accepted ? 1U : 0U,
      (unsigned long)waitTime,
      readyError,
      statusError,
      distanceError,
      clearError
  );

  // A failed interrupt clear could allow the same result to
  // be read repeatedly. Abort clearly rather than duplicate data.
  if (newData && clearError != 0) {
    Serial.println("# abort_reason=interrupt_clear_failed");
    finishRun(false);
    return;
  }

  // Normally finish after exactly 100 logged attempts.
  if (attemptNumber >= NUM_ATTEMPTS) {
    finishRun(true);
    return;
  }

  // Avoid rapidly counting repeated communication failures.
  if (!transferOK && !timedOut) {
    delay(100);
  }
}