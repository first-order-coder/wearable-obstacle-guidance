#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData measurementData;

const int TOTAL_SAMPLES = 300;

int sampleNumber = 0;

uint32_t previousTime = 0;
uint32_t currentTime = 0;

// Statistics
uint64_t sumInterval = 0;
uint32_t minInterval = 0xFFFFFFFF;
uint32_t maxInterval = 0;

void setup()
{
  Serial.begin(115200);
  delay(2000);

  Serial.println("VL53L5CX Update Rate Test");

  // Start I2C
  Wire.begin();

  // VL53L5CX supports up to 1 MHz I2C in the SparkFun example
  Wire.setClock(1000000);

  Serial.println("Initializing VL53L5CX...");

  if (sensor.begin() == false)
  {
    Serial.println("VL53L5CX not detected. Check wiring.");
    while (1);
  }

  Serial.println("Sensor detected.");

  // Use full 8x8 resolution = 64 zones
  sensor.setResolution(8 * 8);

  // Maximum update rate for 8x8 mode = 15 Hz
  sensor.setRangingFrequency(15);

  Serial.print("Resolution: ");
  Serial.println(sensor.getResolution());

  Serial.print("Configured frequency: ");
  Serial.print(sensor.getRangingFrequency());
  Serial.println(" Hz");

  // Start continuous ranging
  sensor.startRanging();

  delay(1000);

  Serial.println();
  Serial.println("Sample,Timestamp_us,Delta_t_us,Delta_t_ms");

  previousTime = 0;
}

void loop()
{
  // Only continue when a NEW frame is available
  if (sensor.isDataReady())
  {
    // Read the complete 8x8 frame
    if (sensor.getRangingData(&measurementData))
    {
      currentTime = micros();

      sampleNumber++;

      // First reading has no previous timestamp
      if (sampleNumber == 1)
      {
        Serial.print(sampleNumber);
        Serial.print(",");
        Serial.print(currentTime);
        Serial.println(",-,-");

        previousTime = currentTime;
      }
      else
      {
        uint32_t deltaTime = currentTime - previousTime;

        previousTime = currentTime;

        // Store statistics
        sumInterval += deltaTime;

        if (deltaTime < minInterval)
          minInterval = deltaTime;

        if (deltaTime > maxInterval)
          maxInterval = deltaTime;

        // CSV output
        Serial.print(sampleNumber);
        Serial.print(",");
        Serial.print(currentTime);
        Serial.print(",");
        Serial.print(deltaTime);
        Serial.print(",");
        Serial.println(deltaTime / 1000.0, 3);
      }

      // Stop after 300 valid frames
      if (sampleNumber >= TOTAL_SAMPLES)
      {
        sensor.stopRanging();

        uint32_t numberOfIntervals = TOTAL_SAMPLES - 1;

        float meanInterval_us =
            (float)sumInterval / numberOfIntervals;

        float meanInterval_ms =
            meanInterval_us / 1000.0;

        float actualFrequency =
            1000000.0 / meanInterval_us;

        Serial.println();
        Serial.println("===== TEST RESULTS =====");

        Serial.print("Valid frames: ");
        Serial.println(TOTAL_SAMPLES);

        Serial.print("Mean interval: ");
        Serial.print(meanInterval_ms, 3);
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
}