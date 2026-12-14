#include <Wire.h>
#include "Adafruit_VL53L1X.h"
#include <SparkFun_VL53L5CX_Library.h>

// ======================================================
// SECOND I2C BUS FOR VL53L5CX
// ======================================================

TwoWire I2C_5CX = TwoWire(1);

#define VL53L5CX_SDA 32
#define VL53L5CX_SCL 33

// ======================================================
// SENSORS
// ======================================================

Adafruit_VL53L1X vl53l1x = Adafruit_VL53L1X();

SparkFun_VL53L5CX vl53l5cx;
VL53L5CX_ResultsData data5cx;

// ======================================================
// TEST SETTINGS
// ======================================================

const int TOTAL_SAMPLES = 300;

// ======================================================
// VL53L1X VARIABLES
// ======================================================

int sample1X = 0;

uint32_t previous1X = 0;

double mean1X = 0.0;
double M2_1X = 0.0;

uint32_t min1X = 0xFFFFFFFF;
uint32_t max1X = 0;

int invalid1X = 0;

// ======================================================
// VL53L5CX VARIABLES
// ======================================================

int sample5CX = 0;

uint32_t previous5CX = 0;

double mean5CX = 0.0;
double M2_5CX = 0.0;

uint32_t min5CX = 0xFFFFFFFF;
uint32_t max5CX = 0;

int invalid5CX = 0;

// Flags
bool finished1X = false;
bool finished5CX = false;


// ======================================================
// SETUP
// ======================================================

void setup()
{
  Serial.begin(115200);

  delay(2000);

  Serial.println();
  Serial.println("==============================================");
  Serial.println("VL53L1X + VL53L5CX Combined Update Rate Test");
  Serial.println("==============================================");


  // ====================================================
  // VL53L1X - FIRST I2C BUS
  // ====================================================

  Serial.println();
  Serial.println("Initializing VL53L1X...");

  // Default ESP32 pins:
  // SDA = GPIO 21
  // SCL = GPIO 22

  Wire.begin(21, 22);

  if (!vl53l1x.begin(0x29, &Wire))
  {
    Serial.print("VL53L1X initialization failed. Status: ");
    Serial.println(vl53l1x.vl_status);

    while (1);
  }

  // Set bus speed after sensor initialization
  Wire.setClock(400000);

  Serial.println("VL53L1X detected.");


  // Long distance mode
  if (vl53l1x.VL53L1X_SetDistanceMode(2) != 0)
  {
    Serial.println("Failed to set VL53L1X distance mode.");
    while (1);
  }


  // Same setting as standalone test
  if (!vl53l1x.setTimingBudget(50))
  {
    Serial.println("Failed to set VL53L1X timing budget.");
    while (1);
  }


  if (vl53l1x.VL53L1X_SetInterMeasurementInMs(50) != 0)
  {
    Serial.println("Failed to set VL53L1X inter-measurement period.");
    while (1);
  }


  Serial.println("VL53L1X configuration:");
  Serial.println("  Mode: LONG");
  Serial.println("  Timing budget: 50 ms");
  Serial.println("  Inter-measurement: 50 ms");
  Serial.println("  Nominal rate: 20 Hz");


  // ====================================================
  // VL53L5CX - SECOND I2C BUS
  // ====================================================

  Serial.println();
  Serial.println("Initializing VL53L5CX...");

  I2C_5CX.begin(
    VL53L5CX_SDA,
    VL53L5CX_SCL,
    1000000
  );

  I2C_5CX.setClock(1000000);


  // Tell SparkFun library to use second bus
  if (!vl53l5cx.begin(0x29, I2C_5CX))
  {
    Serial.println("VL53L5CX initialization failed.");

    while (1);
  }

  Serial.println("VL53L5CX detected.");


  // Same configuration as standalone test
  vl53l5cx.setResolution(8 * 8);

  vl53l5cx.setRangingFrequency(15);


  Serial.println("VL53L5CX configuration:");

  Serial.print("  Resolution: ");
  Serial.println(vl53l5cx.getResolution());

  Serial.print("  Frequency: ");
  Serial.print(vl53l5cx.getRangingFrequency());
  Serial.println(" Hz");


  // ====================================================
  // START BOTH SENSORS
  // ====================================================

  if (!vl53l1x.startRanging())
  {
    Serial.println("Could not start VL53L1X ranging.");
    while (1);
  }


  vl53l5cx.startRanging();


  // Allow sensors to reach continuous operation
  delay(1000);


  Serial.println();
  Serial.println("Both sensors are now ranging.");

  Serial.println();
  Serial.println(
    "Sensor,Sample,Timestamp_us,Distance_mm,Delta_t_us,Delta_t_ms"
  );
}


// ======================================================
// LOOP
// ======================================================

void loop()
{

  // ====================================================
  // CHECK VL53L1X
  // ====================================================

  if (!finished1X && vl53l1x.dataReady())
  {
    uint32_t currentTime = micros();

    int16_t distance = vl53l1x.distance();

    // VERY IMPORTANT:
    // clear interrupt after reading
    vl53l1x.clearInterrupt();


    // Invalid result
    if (distance < 0)
    {
      invalid1X++;

      Serial.print("VL53L1X,INVALID,");
      Serial.print(currentTime);
      Serial.println(",-,-,-");
    }

    // Valid result
    else
    {
      sample1X++;


      // First valid sample
      if (sample1X == 1)
      {
        Serial.print("VL53L1X,");
        Serial.print(sample1X);
        Serial.print(",");
        Serial.print(currentTime);
        Serial.print(",");
        Serial.print(distance);
        Serial.println(",-,-");

        previous1X = currentTime;
      }

      else
      {
        uint32_t delta =
          currentTime - previous1X;

        previous1X = currentTime;


        // ----------------------------------------------
        // Running statistics - Welford method
        // ----------------------------------------------

        int n = sample1X - 1;

        double difference =
          delta - mean1X;

        mean1X += difference / n;

        double difference2 =
          delta - mean1X;

        M2_1X += difference * difference2;


        // Min / max
        if (delta < min1X)
          min1X = delta;

        if (delta > max1X)
          max1X = delta;


        // CSV output
        Serial.print("VL53L1X,");
        Serial.print(sample1X);
        Serial.print(",");
        Serial.print(currentTime);
        Serial.print(",");
        Serial.print(distance);
        Serial.print(",");
        Serial.print(delta);
        Serial.print(",");
        Serial.println(delta / 1000.0, 3);
      }


      if (sample1X >= TOTAL_SAMPLES)
      {
        finished1X = true;

        vl53l1x.stopRanging();

        Serial.println("VL53L1X collection complete.");
      }
    }
  }


  // ====================================================
  // CHECK VL53L5CX
  // ====================================================

  if (!finished5CX && vl53l5cx.isDataReady())
  {

    if (vl53l5cx.getRangingData(&data5cx))
    {
      uint32_t currentTime = micros();

      sample5CX++;


      // We only need one representative distance
      // for confirmation that a frame was returned.
      // Zone 0 is used here.
      int16_t distance =
        data5cx.distance_mm[0];


      // First frame
      if (sample5CX == 1)
      {
        Serial.print("VL53L5CX,");
        Serial.print(sample5CX);
        Serial.print(",");
        Serial.print(currentTime);
        Serial.print(",");
        Serial.print(distance);
        Serial.println(",-,-");

        previous5CX = currentTime;
      }

      else
      {
        uint32_t delta =
          currentTime - previous5CX;

        previous5CX = currentTime;


        // ----------------------------------------------
        // Statistics
        // ----------------------------------------------

        int n = sample5CX - 1;

        double difference =
          delta - mean5CX;

        mean5CX += difference / n;

        double difference2 =
          delta - mean5CX;

        M2_5CX += difference * difference2;


        // Min / max
        if (delta < min5CX)
          min5CX = delta;

        if (delta > max5CX)
          max5CX = delta;


        Serial.print("VL53L5CX,");
        Serial.print(sample5CX);
        Serial.print(",");
        Serial.print(currentTime);
        Serial.print(",");
        Serial.print(distance);
        Serial.print(",");
        Serial.print(delta);
        Serial.print(",");
        Serial.println(delta / 1000.0, 3);
      }


      if (sample5CX >= TOTAL_SAMPLES)
      {
        finished5CX = true;

        vl53l5cx.stopRanging();

        Serial.println("VL53L5CX collection complete.");
      }
    }

    else
    {
      invalid5CX++;
    }
  }


  // ====================================================
  // BOTH TESTS FINISHED
  // ====================================================

  if (finished1X && finished5CX)
  {
    printResults();

    while (1);
  }
}


// ======================================================
// PRINT FINAL RESULTS
// ======================================================

void printResults()
{

  // ====================================================
  // VL53L1X
  // ====================================================

  int intervals1X =
    TOTAL_SAMPLES - 1;

  double variance1X =
    M2_1X / (intervals1X - 1);

  double std1X =
    sqrt(variance1X);

  double frequency1X =
    1000000.0 / mean1X;


  // ====================================================
  // VL53L5CX
  // ====================================================

  int intervals5CX =
    TOTAL_SAMPLES - 1;

  double variance5CX =
    M2_5CX / (intervals5CX - 1);

  double std5CX =
    sqrt(variance5CX);

  double frequency5CX =
    1000000.0 / mean5CX;


  Serial.println();
  Serial.println();
  Serial.println("==============================================");
  Serial.println("COMBINED SENSOR TEST RESULTS");
  Serial.println("==============================================");


  // ----------------------------------------------------
  // VL53L1X RESULT
  // ----------------------------------------------------

  Serial.println();
  Serial.println("--- VL53L1X ---");

  Serial.print("Valid measurements: ");
  Serial.println(sample1X);

  Serial.print("Invalid measurements: ");
  Serial.println(invalid1X);

  Serial.print("Mean interval: ");
  Serial.print(mean1X / 1000.0, 3);
  Serial.println(" ms");

  Serial.print("Standard deviation: ");
  Serial.print(std1X / 1000.0, 3);
  Serial.println(" ms");

  Serial.print("Minimum interval: ");
  Serial.print(min1X / 1000.0, 3);
  Serial.println(" ms");

  Serial.print("Maximum interval: ");
  Serial.print(max1X / 1000.0, 3);
  Serial.println(" ms");

  Serial.print("Actual update frequency: ");
  Serial.print(frequency1X, 3);
  Serial.println(" Hz");


  // ----------------------------------------------------
  // VL53L5CX RESULT
  // ----------------------------------------------------

  Serial.println();
  Serial.println("--- VL53L5CX ---");

  Serial.print("Valid frames: ");
  Serial.println(sample5CX);

  Serial.print("Failed frame reads: ");
  Serial.println(invalid5CX);

  Serial.print("Mean interval: ");
  Serial.print(mean5CX / 1000.0, 3);
  Serial.println(" ms");

  Serial.print("Standard deviation: ");
  Serial.print(std5CX / 1000.0, 3);
  Serial.println(" ms");

  Serial.print("Minimum interval: ");
  Serial.print(min5CX / 1000.0, 3);
  Serial.println(" ms");

  Serial.print("Maximum interval: ");
  Serial.print(max5CX / 1000.0, 3);
  Serial.println(" ms");

  Serial.print("Actual update frequency: ");
  Serial.print(frequency5CX, 3);
  Serial.println(" Hz");


  Serial.println();
  Serial.println("==============================================");
}