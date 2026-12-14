#include <Wire.h>
#include <Adafruit_VL53L1X.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define XSHUT_PIN 18

Adafruit_VL53L1X vl53;

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("VL53L1X Test");

  pinMode(XSHUT_PIN, OUTPUT);

  Serial.println("Resetting sensor...");

  digitalWrite(XSHUT_PIN, LOW);
  delay(20);

  digitalWrite(XSHUT_PIN, HIGH);
  delay(100);

  Serial.println("Sensor reset complete");

  Wire.begin(SDA_PIN, SCL_PIN);

  // Use slow standard I2C first
  Wire.setClock(100000);

  Serial.println("I2C started");

  Serial.println("Initializing VL53L1X...");

  if (!vl53.begin(0x29, &Wire)) {

    Serial.print("Initialization failed. Status: ");
    Serial.println(vl53.vl_status);

    while (1) {
      delay(100);
    }
  }

  Serial.println("VL53L1X initialized!");

  Serial.print("Sensor ID: 0x");
  Serial.println(vl53.sensorID(), HEX);

  if (!vl53.startRanging()) {

    Serial.print("Could not start ranging. Status: ");
    Serial.println(vl53.vl_status);

    while (1) {
      delay(100);
    }
  }

  Serial.println("Ranging started");

  vl53.setTimingBudget(100);

  Serial.print("Timing budget: ");
  Serial.print(vl53.getTimingBudget());
  Serial.println(" ms");
}

void loop() {

  if (vl53.dataReady()) {

    int16_t distance = vl53.distance();

    if (distance == -1) {

      Serial.print("Measurement error. Status: ");
      Serial.println(vl53.vl_status);

    } else {

      Serial.print("Distance: ");
      Serial.print(distance);
      Serial.println(" mm");
    }

    vl53.clearInterrupt();
  }
}