#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

#define SDA_PIN 21
#define SCL_PIN 22

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData data;

void setup()
{
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(1000000);

  Serial.println("Initializing VL53L5CX...");

  if (sensor.begin() == false)
  {
    Serial.println("Sensor not found.");
    while (1);
  }

  sensor.setResolution(8 * 8);

  // 10 frames per second
  sensor.setRangingFrequency(10);

  sensor.startRanging();

  Serial.println("Sensor ready.");
}

void loop()
{
  if (sensor.isDataReady())
  {
    if (sensor.getRangingData(&data))
    {
      int zones[4] = {27, 28, 35, 36};

      Serial.println("Zone,Distance_mm,Status");

      for (int i = 0; i < 4; i++)
      {
        int z = zones[i];

        Serial.print(z);
        Serial.print(",");

        Serial.print(data.distance_mm[z]);
        Serial.print(",");

        Serial.println(data.target_status[z]);
      }

      Serial.println("-------------------");

      delay(500);
    }
  }
}