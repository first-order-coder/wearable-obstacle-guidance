#include <Wire.h>
#include "Adafruit_VL53L1X.h"

// XSHUT and IRQ are not required for this polling test
Adafruit_VL53L1X vl53 = Adafruit_VL53L1X();

const int TOTAL_SAMPLES = 300;

int sampleNumber = 0;

uint32_t previousTime = 0;
uint32_t currentTime = 0;

// Statistics
double meanInterval = 0.0;
double M2 = 0.0;

uint32_t minInterval = 0xFFFFFFFF;
uint32_t maxInterval = 0;

void setup()
{
  Serial.begin(115200);
  delay(2000);

  Serial.println("VL53L1X Update Rate Test");

  Wire.begin();
  Wire.setClock(400000);

  Serial.println("Initializing VL53L1X...");

  // Default VL53L1X I2C address = 0x29
  if (!vl53.begin(0x29, &Wire))
  {
    Serial.print("Sensor initialization failed. Status: ");
    Serial.println(vl53.vl_status);
    while (1);
  }

  Serial.println("Sensor detected.");

  // --------------------------------------------------
  // SENSOR CONFIGURATION
  // --------------------------------------------------

  // Long-distance mode
  // 1 = short mode
  // 2 = long mode
  if (vl53.VL53L1X_SetDistanceMode(2) != 0)
  {
    Serial.println("Failed to set distance mode.");
    while (1);
  }

  // 50 ms timing budget
  if (!vl53.setTimingBudget(50))
  {
    Serial.println("Failed to set timing budget.");
    while (1);
  }

  // Inter-measurement period = 50 ms
  // Must be >= timing budget
  if (vl53.VL53L1X_SetInterMeasurementInMs(50) != 0)
  {
    Serial.println("Failed to set inter-measurement period.");
    while (1);
  }

  Serial.println("Distance mode: LONG");

  Serial.print("Timing budget: ");
  Serial.print(vl53.getTimingBudget());
  Serial.println(" ms");

  Serial.println("Inter-measurement period: 50 ms");
  Serial.println("Nominal target frequency: 20 Hz");

  // Start continuous ranging
  if (!vl53.startRanging())
  {
    Serial.print("Could not start ranging. Status: ");
    Serial.println(vl53.vl_status);
    while (1);
  }

  delay(1000);

  Serial.println();
  Serial.println(
      "Sample,Timestamp_us,Distance_mm,Delta_t_us,Delta_t_ms");

  previousTime = 0;
}

void loop()
{
  // Only process a NEW measurement
  if (vl53.dataReady())
  {
    // Timestamp as soon as we know new data is available
    currentTime = micros();

    int16_t distance = vl53.distance();

    // Clear interrupt so sensor can generate next reading
    vl53.clearInterrupt();

    // Ignore invalid measurements
    if (distance < 0)
    {
      Serial.println("Invalid measurement ignored.");
      return;
    }

    sampleNumber++;

    // --------------------------------------------
    // FIRST VALID SAMPLE
    // --------------------------------------------

    if (sampleNumber == 1)
    {
      Serial.print(sampleNumber);
      Serial.print(",");
      Serial.print(currentTime);
      Serial.print(",");
      Serial.print(distance);
      Serial.println(",-,-");

      previousTime = currentTime;
    }

    // --------------------------------------------
    // ALL SUBSEQUENT SAMPLES
    // --------------------------------------------

    else
    {
      uint32_t deltaTime = currentTime - previousTime;

      previousTime = currentTime;

      // Number of timing intervals collected
      int n = sampleNumber - 1;

      // -----------------------------
      // Welford mean/std calculation
      // -----------------------------

      double delta = deltaTime - meanInterval;

      meanInterval += delta / n;

      double delta2 = deltaTime - meanInterval;

      M2 += delta * delta2;

      // Minimum
      if (deltaTime < minInterval)
      {
        minInterval = deltaTime;
      }

      // Maximum
      if (deltaTime > maxInterval)
      {
        maxInterval = deltaTime;
      }

      // CSV output
      Serial.print(sampleNumber);
      Serial.print(",");
      Serial.print(currentTime);
      Serial.print(",");
      Serial.print(distance);
      Serial.print(",");
      Serial.print(deltaTime);
      Serial.print(",");
      Serial.println(deltaTime / 1000.0, 3);
    }

    // --------------------------------------------
    // END TEST AFTER 300 VALID MEASUREMENTS
    // --------------------------------------------

    if (sampleNumber >= TOTAL_SAMPLES)
    {
      vl53.stopRanging();

      int numberOfIntervals = TOTAL_SAMPLES - 1;

      double variance =
          M2 / (numberOfIntervals - 1);

      double standardDeviation_us =
          sqrt(variance);

      double meanInterval_ms =
          meanInterval / 1000.0;

      double standardDeviation_ms =
          standardDeviation_us / 1000.0;

      double actualFrequency =
          1000000.0 / meanInterval;

      Serial.println();
      Serial.println("===== TEST RESULTS =====");

      Serial.print("Valid measurements: ");
      Serial.println(TOTAL_SAMPLES);

      Serial.print("Mean interval: ");
      Serial.print(meanInterval_ms, 3);
      Serial.println(" ms");

      Serial.print("Standard deviation: ");
      Serial.print(standardDeviation_ms, 3);
      Serial.println(" ms");

      Serial.print("Minimum interval: ");
      Serial.print(minInterval / 1000.0, 3);
      Serial.println(" ms");

      Serial.print("Maximum interval: ");
      Serial.print(maxInterval / 1000.0, 3);
      Serial.println(" ms");

      Serial.print("Actual update frequency: ");
      Serial.print(actualFrequency, 3);
      Serial.println(" Hz");

      Serial.println("========================");

      while (1);
    }
  }
}