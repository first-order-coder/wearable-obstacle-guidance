
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L1X.h>

#define SDA_PIN 21
#define SCL_PIN 22

Adafruit_VL53L1X sensor;

const int SAMPLE_COUNT = 200;
const int WARMUP_SAMPLES = 10;

int sampleNumber = 0;
int warmupCount = 0;
bool recording = false;

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);

  if (!sensor.begin(0x29, &Wire)) {
    Serial.println("ERROR: Sensor not found!");
    while (true) delay(1000);
  }

  if (!sensor.startRanging()) {
    Serial.println("ERROR: Could not start ranging!");
    while (true) delay(1000);
  }

  // Measurement timing budget: 50 milliseconds
  if (!sensor.setTimingBudget(50)) {
    Serial.println("ERROR: Invalid timing budget!");
    while (true) delay(1000);
  }

  Serial.println("VL53L1X ready");
  Serial.println("Send 's' to record 200 samples.");
}

void loop() {
  // Start a measurement session
  if (Serial.available()) {
    char command = Serial.read();

    if (command == 's' && !recording) {
      sampleNumber = 0;
      warmupCount = 0;
      recording = true;

      Serial.println("BEGIN");
      Serial.println("sample,timestamp_ms,raw_mm,valid");
    }
  }

  // Only read when fresh sensor data is available
  if (sensor.dataReady()) {
    int16_t distance = sensor.distance();
    unsigned long timestamp = millis();

    sensor.clearInterrupt();

    if (recording) {
      // Discard first 10 readings after starting
      if (warmupCount < WARMUP_SAMPLES) {
        warmupCount++;
      } else {
        sampleNumber++;

        Serial.print(sampleNumber);
        Serial.print(",");
        Serial.print(timestamp);
        Serial.print(",");
        Serial.print(distance);
        Serial.print(",");
        Serial.println(distance > 0 ? 1 : 0);

        if (sampleNumber >= SAMPLE_COUNT) {
          recording = false;
          Serial.println("END");
          Serial.println("Send 's' for next test.");
        }
      }
    }
  }

  delay(1);
}
