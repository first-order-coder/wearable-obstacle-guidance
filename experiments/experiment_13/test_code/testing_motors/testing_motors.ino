#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_DRV2605.h>
#include <ctype.h>

// LEFT driver uses the first ESP32 I2C controller.
constexpr int LEFT_SDA = 21;
constexpr int LEFT_SCL = 22;

// RIGHT driver uses the second ESP32 I2C controller.
constexpr int RIGHT_SDA = 32;
constexpr int RIGHT_SCL = 33;

TwoWire rightBus(1);

Adafruit_DRV2605 leftDriver;
Adafruit_DRV2605 rightDriver;

bool leftReady = false;
bool rightReady = false;

constexpr uint32_t PULSE_MS = 500;

// Signed RTP amplitude: 0 = off, 127 = full scale.
// Start at 110. Keep within 0–127.
constexpr uint8_t VIBRATION_LEVEL = 110;

bool pulseActive = false;
uint32_t pulseStarted = 0;


// Configure a FIT0774 ERM motor for a simple manual test.
void configureDriver(Adafruit_DRV2605 &driver)
{
  driver.useERM();

  // ERM open-loop operation.
  // Bit 5 = 1: open-loop.
  // Bit 3 = 0: signed RTP, where zero means off.
  uint8_t control3 =
      driver.readRegister8(DRV2605_REG_CONTROL3);

  control3 |= 0x20;
  control3 &= ~0x08;

  driver.writeRegister8(
      DRV2605_REG_CONTROL3, control3);

  // ERM open-loop full-scale drive:
  // 136 / 255 × 5.6 V ≈ 2.99 V.
  driver.writeRegister8(
      DRV2605_REG_CLAMPV, 0x88);

  driver.setRealtimeValue(0);
  driver.setMode(DRV2605_MODE_REALTIME);
}


void stopMotors()
{
  if (leftReady)
    leftDriver.setRealtimeValue(0);

  if (rightReady)
    rightDriver.setRealtimeValue(0);

  pulseActive = false;
}


void printHelp()
{
  Serial.println();
  Serial.println("Commands:");
  Serial.println("L = LEFT motor");
  Serial.println("R = RIGHT motor");
  Serial.println("C = CENTRE: both motors");
  Serial.println("B = Both motors, same as C");
  Serial.println("S = Stop immediately");
  Serial.println("H = Show commands");
  Serial.println("Each pulse lasts 500 ms.");
  Serial.println();
}


void startPulse(char command)
{
  if (pulseActive)
  {
    Serial.println("BUSY: wait for DONE, or send S.");
    return;
  }

  bool runLeft =
      command == 'L' || command == 'C' || command == 'B';

  bool runRight =
      command == 'R' || command == 'C' || command == 'B';

  if ((runLeft && !leftReady) ||
      (runRight && !rightReady))
  {
    Serial.println(
        "ERROR: a required driver was not detected.");
    return;
  }

  stopMotors();

  if (runLeft)
    leftDriver.setRealtimeValue(VIBRATION_LEVEL);

  if (runRight)
    rightDriver.setRealtimeValue(VIBRATION_LEVEL);

  pulseStarted = millis();
  pulseActive = true;

  Serial.print("COMMAND,");

  if (runLeft && runRight)
    Serial.print("CENTRE");
  else if (runLeft)
    Serial.print("LEFT");
  else
    Serial.print("RIGHT");

  Serial.print(",left_commanded=");
  Serial.print(runLeft ? 1 : 0);

  Serial.print(",right_commanded=");
  Serial.print(runRight ? 1 : 0);

  Serial.print(",duration_ms=");
  Serial.println(PULSE_MS);
}


void setup()
{
  Serial.begin(115200);
  delay(500);

  Serial.println("ESP32 dual haptic motor test");

  Wire.begin(LEFT_SDA, LEFT_SCL);
  Wire.setClock(400000);

  rightBus.begin(RIGHT_SDA, RIGHT_SCL);
  rightBus.setClock(400000);

  leftReady = leftDriver.begin(&Wire);

  if (leftReady)
  {
    configureDriver(leftDriver);
    Serial.println(
        "LEFT driver detected: SDA21, SCL22, address 0x5A");
  }
  else
  {
    Serial.println(
        "LEFT driver NOT detected. Check its wiring.");
  }

  rightReady = rightDriver.begin(&rightBus);

  if (rightReady)
  {
    configureDriver(rightDriver);
    Serial.println(
        "RIGHT driver detected: SDA32, SCL33, address 0x5A");
  }
  else
  {
    Serial.println(
        "RIGHT driver NOT detected. Check its wiring.");
  }

  stopMotors();
  printHelp();

  Serial.println("READY");
}


void loop()
{
  // Automatically stop after the pulse duration.
  if (pulseActive &&
      (uint32_t)(millis() - pulseStarted) >= PULSE_MS)
  {
    stopMotors();
    Serial.println("DONE: both motors commanded OFF.");
    Serial.println("READY");
  }

  while (Serial.available())
  {
    char command = Serial.read();

    // Ignore Serial Monitor line endings and spaces.
    if (command == '\n' ||
        command == '\r' ||
        command == ' ')
      continue;

    command = toupper(
        static_cast<unsigned char>(command));

    switch (command)
    {
      case 'L':
      case 'R':
      case 'C':
      case 'B':
        startPulse(command);
        break;

      case 'S':
        stopMotors();
        Serial.println("STOP: both motors commanded OFF.");
        Serial.println("READY");
        break;

      case 'H':
        printHelp();
        break;

      default:
        Serial.println("Unknown command. Send L, R, C, S or H.");
        break;
    }
  }
}