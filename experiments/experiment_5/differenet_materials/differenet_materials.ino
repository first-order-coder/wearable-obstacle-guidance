#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

SparkFun_VL53L5CX myImager;
VL53L5CX_ResultsData measurementData;

#define SDA_PIN       21
#define SCL_PIN       22
#define PWR_EN_PIN    25
#define LPN_PIN       26
#define I2C_RST_PIN   27

const float REFERENCE_DISTANCE_MM = 1000.0;
const int NUMBER_OF_SAMPLES = 30;

// Four central zones in 8x8 mode
const int centerZones[4] = {27, 28, 35, 36};

void setup()
{
  Serial.begin(115200);
  delay(1500);

  Serial.println();
  Serial.println("VL53L5CX MATERIAL TEST");
  Serial.println("----------------------");

  pinMode(PWR_EN_PIN, OUTPUT);
  pinMode(LPN_PIN, OUTPUT);
  pinMode(I2C_RST_PIN, OUTPUT);

  digitalWrite(PWR_EN_PIN, LOW);
  digitalWrite(LPN_PIN, LOW);
  digitalWrite(I2C_RST_PIN, LOW);

  delay(100);

  digitalWrite(PWR_EN_PIN, HIGH);
  delay(100);

  digitalWrite(LPN_PIN, HIGH);
  delay(100);

  digitalWrite(I2C_RST_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Serial.println("Initializing sensor...");

  if (myImager.begin() == false)
  {
    Serial.println("ERROR: Sensor not detected.");
    while (1)
      delay(1000);
  }

  Serial.println("Sensor detected.");

  if (myImager.setResolution(8 * 8) == false)
  {
    Serial.println("ERROR: Cannot set 8x8 resolution.");
    while (1)
      delay(1000);
  }

  if (myImager.setRangingFrequency(10) == false)
  {
    Serial.println("ERROR: Cannot set ranging frequency.");
    while (1)
      delay(1000);
  }

  if (myImager.startRanging() == false)
  {
    Serial.println("ERROR: Cannot start ranging.");
    while (1)
      delay(1000);
  }

  Serial.println();
  Serial.println("Sensor ready.");
  Serial.println("Place target at exactly 1000 mm.");
  Serial.println("Type material name and press ENTER.");
  Serial.println("Example: white_cardboard");
}

void loop()
{
  if (Serial.available())
  {
    String material = Serial.readStringUntil('\n');
    material.trim();

    if (material.length() > 0)
    {
      runMaterialTest(material);

      Serial.println();
      Serial.println("Place next material at 1000 mm.");
      Serial.println("Type material name and press ENTER.");
    }
  }
}

void runMaterialTest(String material)
{
  Serial.println();
  Serial.print("Testing: ");
  Serial.println(material);

  Serial.println("Starting in 3 seconds...");
  delay(3000);

  // Discard 10 initial frames
  int discarded = 0;

  while (discarded < 10)
  {
    if (myImager.isDataReady())
    {
      if (myImager.getRangingData(&measurementData))
      {
        discarded++;
      }
    }
    delay(5);
  }

  Serial.println();
  Serial.println(
    "material,sample,reference_mm,measured_mm,error_mm,"
    "valid_zones,z27_mm,z28_mm,z35_mm,z36_mm"
  );

  int sample = 0;
  int validFrames = 0;

  double sumDistance = 0;
  double sumAbsoluteError = 0;
  double sumSquaredDistance = 0;

  while (sample < NUMBER_OF_SAMPLES)
  {
    if (myImager.isDataReady())
    {
      if (myImager.getRangingData(&measurementData))
      {
        sample++;

        int validZones = 0;
        float distanceSum = 0;

        for (int i = 0; i < 4; i++)
        {
          int zone = centerZones[i];

          if (measurementData.target_status[zone] == 5)
          {
            distanceSum += measurementData.distance_mm[zone];
            validZones++;
          }
        }

        bool validFrame = false;
        float measuredDistance = 0;
        float error = 0;

        // Accept measurement if at least 3 of 4 central zones are valid
        if (validZones >= 3)
        {
          validFrame = true;

          measuredDistance = distanceSum / validZones;

          error =
            measuredDistance - REFERENCE_DISTANCE_MM;

          validFrames++;

          sumDistance += measuredDistance;

          sumAbsoluteError += abs(error);

          sumSquaredDistance +=
            measuredDistance * measuredDistance;
        }

        // Print CSV row
        Serial.print(material);
        Serial.print(",");

        Serial.print(sample);
        Serial.print(",");

        Serial.print(REFERENCE_DISTANCE_MM, 1);
        Serial.print(",");

        if (validFrame)
        {
          Serial.print(measuredDistance, 1);
          Serial.print(",");
          Serial.print(error, 1);
        }
        else
        {
          Serial.print("NA,NA");
        }

        Serial.print(",");
        Serial.print(validZones);

        // Raw central zone distances
        for (int i = 0; i < 4; i++)
        {
          Serial.print(",");
          Serial.print(
            measurementData.distance_mm[centerZones[i]]
          );
        }

        Serial.println();
      }
    }

    delay(5);
  }

  // -------------------------
  // SUMMARY
  // -------------------------

  float validPercentage =
    (validFrames / (float)NUMBER_OF_SAMPLES) * 100.0;

  float missedPercentage =
    100.0 - validPercentage;

  Serial.println();
  Serial.println("----- SUMMARY -----");

  Serial.print("Material: ");
  Serial.println(material);

  Serial.print("Valid measurements: ");
  Serial.print(validFrames);
  Serial.print("/");
  Serial.println(NUMBER_OF_SAMPLES);

  if (validFrames > 0)
  {
    double meanDistance =
      sumDistance / validFrames;

    double mae =
      sumAbsoluteError / validFrames;

    double standardDeviation = 0;

    if (validFrames > 1)
    {
      double variance =
        (sumSquaredDistance -
         (sumDistance * sumDistance) / validFrames)
        /
        (validFrames - 1);

      if (variance > 0)
      {
        standardDeviation = sqrt(variance);
      }
    }

    Serial.print("Mean distance (mm): ");
    Serial.println(meanDistance, 2);

    Serial.print("MAE (mm): ");
    Serial.println(mae, 2);

    Serial.print("Standard deviation (mm): ");
    Serial.println(standardDeviation, 2);
  }

  Serial.print("Valid reading percentage (%): ");
  Serial.println(validPercentage, 2);

  Serial.print("Missed detection percentage (%): ");
  Serial.println(missedPercentage, 2);

  Serial.println("-------------------");
}