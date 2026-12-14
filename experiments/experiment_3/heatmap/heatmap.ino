#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData measurementData;

const int NUM_FRAMES = 50;
const int RANGING_FREQUENCY = 10;   // 10 Hz
const int RESOLUTION = 64;          // 8 x 8

bool recording = false;
int frameNumber = 0;

String testPosition = "";

void printCSVHeader()
{
  Serial.print("position,frame,time_ms");

  // Output labels r0c0 ... r7c7
  for (int row = 0; row < 8; row++)
  {
    for (int col = 0; col < 8; col++)
    {
      Serial.print(",r");
      Serial.print(row);
      Serial.print("c");
      Serial.print(col);
    }
  }

  Serial.println();
}

void setup()
{
  Serial.begin(115200);
  delay(2000);

  Serial.println();
  Serial.println("==============================================");
  Serial.println("VL53L5CX 8x8 Spatial Response Experiment");
  Serial.println("==============================================");

  // ESP32 I2C
  Wire.begin();

  // Use 400 kHz during initialization for reliability
  Wire.setClock(400000);

  Serial.println("I2C started.");
  Serial.println("Initializing VL53L5CX...");
  Serial.println("This may take several seconds.");

  // Initialize sensor FIRST
  if (sensor.begin() == false)
  {
    Serial.println();
    Serial.println("ERROR: VL53L5CX not detected.");
    Serial.println("Check:");
    Serial.println("- VCC");
    Serial.println("- GND");
    Serial.println("- SDA");
    Serial.println("- SCL");

    while (1)
    {
      delay(1000);
    }
  }

  Serial.println("Sensor detected successfully.");

  // Only change packet size AFTER begin()
  sensor.setWireMaxPacketSize(128);

  // Increase I2C speed
  Wire.setClock(1000000);

  Serial.println("Setting resolution to 8x8...");

  if (sensor.setResolution(8 * 8) == false)
  {
    Serial.println("ERROR: Could not set 8x8 resolution.");
    while (1)
    {
      delay(1000);
    }
  }

  Serial.println("Resolution set to 8x8.");

  Serial.println("Setting ranging frequency to 10 Hz...");

  if (sensor.setRangingFrequency(10) == false)
  {
    Serial.println("ERROR: Could not set ranging frequency.");
    while (1)
    {
      delay(1000);
    }
  }

  Serial.println("Starting ranging...");

  if (sensor.startRanging() == false)
  {
    Serial.println("ERROR: Could not start ranging.");
    while (1)
    {
      delay(1000);
    }
  }

  Serial.println();
  Serial.println("==============================================");
  Serial.println("VL53L5CX READY");
  Serial.println("==============================================");
  Serial.println("Resolution: 8 x 8");
  Serial.println("Zones: 64");
  Serial.println("Frequency: 10 Hz");
  Serial.println("Frames per test: 50");

  Serial.println();
  Serial.println("Type one of the following and press ENTER:");
  Serial.println();
  Serial.println("baseline");
  Serial.println("far_left");
  Serial.println("left");
  Serial.println("centre_left");
  Serial.println("centre");
  Serial.println("centre_right");
  Serial.println("right");
  Serial.println("far_right");
  Serial.println();
}

// ----------------------------------------------------
// Main loop
// ----------------------------------------------------
void loop()
{
  if (!recording && Serial.available())
  {
    testPosition = Serial.readStringUntil('\n');
    testPosition.trim();

    if (testPosition.length() > 0)
    {
      frameNumber = 0;
      recording = true;

      Serial.println();
      Serial.println("STARTING_TEST");
      Serial.print("Test position: ");
      Serial.println(testPosition);
      Serial.println();

      // Marks beginning of CSV section
      Serial.println("CSV_BEGIN");

      printCSVHeader();
    }
  }


  // --------------------------------------------------
  // Record sensor frames
  // --------------------------------------------------
  if (recording)
  {
    if (sensor.isDataReady())
    {
      if (sensor.getRangingData(&measurementData))
      {
        frameNumber++;

        // Test label
        Serial.print(testPosition);
        Serial.print(",");

        // Frame number
        Serial.print(frameNumber);
        Serial.print(",");

        // Timestamp
        Serial.print(millis());

        /*
           VL53L5CX/SparkFun orientation:

           SparkFun's example reverses the X direction
           because the raw ST data orientation does not
           directly correspond to the visual left-right
           orientation.

           We therefore output:

             r0c0 ... r0c7
             r1c0 ... r1c7
             ...
             r7c0 ... r7c7

           in an orientation convenient for heatmaps.
        */

        for (int row = 0; row < 8; row++)
        {
          int rowStart = row * 8;

          // Reverse X direction
          for (int col = 7; col >= 0; col--)
          {
            int zone = rowStart + col;

            Serial.print(",");
            Serial.print(measurementData.distance_mm[zone]);
          }
        }

        Serial.println();

        if (frameNumber >= NUM_FRAMES)
        {
          recording = false;

          Serial.println("CSV_END");
          Serial.println();
          Serial.println("----------------------------------------------");
          Serial.print("FINISHED: ");
          Serial.println(testPosition);
          Serial.print(NUM_FRAMES);
          Serial.println(" frames recorded.");
          Serial.println("----------------------------------------------");

          Serial.println();
          Serial.println("Move the obstacle to the next position.");
          Serial.println("Then type its position name and press ENTER.");
          Serial.println();
        }
      }
    }
  }

  delay(5);
}