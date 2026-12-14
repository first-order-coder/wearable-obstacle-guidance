#include <Arduino.h>
#include <esp_arduino_version.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error "These pins are for a standard ESP32, not ESP32-S3/C3."
#endif

// Support Arduino-ESP32 versions 2.x and 3.x.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <ESP_I2S.h>
I2SClass audio;
#else
#include <driver/i2s.h>
#endif

constexpr int BCLK_PIN = 26;
constexpr int LRC_PIN  = 25;
constexpr int DIN_PIN  = 27;

constexpr uint32_t SAMPLE_RATE = 16000;
constexpr size_t BLOCK_FRAMES = 128;

// Low starting volume: maximum sample magnitude is 800 out of 32767.
constexpr int16_t AMPLITUDE = 4000;

// One cycle of a 1000 Hz sine wave at 16000 samples/second.
const int16_t WAVE[16] = {
  0, 383, 707, 924, 1000, 924, 707, 383,
  0, -383, -707, -924, -1000, -924, -707, -383
};

// Two audio samples per frame: left and right.
int16_t samples[BLOCK_FRAMES * 2];

char testMode = 'S';
uint32_t frameIndex = 0;

void fatal(const char *message) {
  Serial.println(message);

  while (true) {
    delay(1000);
  }
}

void startAudio() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3

  audio.setPins(BCLK_PIN, LRC_PIN, DIN_PIN);

  if (!audio.begin(
        I2S_MODE_STD,
        SAMPLE_RATE,
        I2S_DATA_BIT_WIDTH_16BIT,
        I2S_SLOT_MODE_STEREO)) {
    fatal("ERROR: I2S initialization failed.");
  }

#else

  i2s_config_t config = {};

  config.mode =
    static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX);

  config.sample_rate = SAMPLE_RATE;
  config.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  config.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  config.intr_alloc_flags = 0;
  config.dma_buf_count = 4;
  config.dma_buf_len = BLOCK_FRAMES;
  config.use_apll = false;
  config.tx_desc_auto_clear = true;

  if (i2s_driver_install(I2S_NUM_0, &config, 0, nullptr)
      != ESP_OK) {
    fatal("ERROR: I2S driver installation failed.");
  }

  i2s_pin_config_t pins = {};

  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = BCLK_PIN;
  pins.ws_io_num = LRC_PIN;
  pins.data_out_num = DIN_PIN;
  pins.data_in_num = I2S_PIN_NO_CHANGE;

  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
    fatal("ERROR: I2S pin configuration failed.");
  }

  i2s_zero_dma_buffer(I2S_NUM_0);

#endif
}

void writeAudio() {
  size_t offset = 0;

  while (offset < sizeof(samples)) {
    size_t written = 0;

#if ESP_ARDUINO_VERSION_MAJOR >= 3

    written = audio.write(
      reinterpret_cast<uint8_t *>(samples) + offset,
      sizeof(samples) - offset
    );

#else

    esp_err_t result = i2s_write(
      I2S_NUM_0,
      reinterpret_cast<uint8_t *>(samples) + offset,
      sizeof(samples) - offset,
      &written,
      pdMS_TO_TICKS(1000)
    );

    if (result != ESP_OK) {
      fatal("ERROR: Audio transmission failed.");
    }

#endif

    if (written == 0) {
      fatal("ERROR: No audio data transmitted.");
    }

    offset += written;
  }
}

void printHelp() {
  Serial.println();
  Serial.println("MAX98357A SPEAKER TEST");
  Serial.println("T = One-second tone");
  Serial.println("B = Three short beeps");
  Serial.println("S = Stop");
  Serial.println("H = Show commands");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  startAudio();

  Serial.println("Speaker test ready. Initially silent.");
  printHelp();
}

void loop() {
  // Read commands from Serial Monitor.
  while (Serial.available()) {
    char command = static_cast<char>(Serial.read());

    if (command >= 'a' && command <= 'z') {
      command -= ('a' - 'A');
    }

    if (command == 'T' || command == 'B' || command == 'S') {
      testMode = command;
      frameIndex = 0;

      if (command == 'S') {
        Serial.println("Stop requested.");
      } else {
        Serial.println("Playing test.");
      }
    } else if (command == 'H') {
      printHelp();
    }
  }

  // Generate the next block of audio.
  for (size_t i = 0; i < BLOCK_FRAMES; ++i) {
    bool soundOn = false;

    if (testMode == 'T') {
      soundOn = true;
    } else if (testMode == 'B') {
      // Each beep: 300 ms sound, followed by 700 ms silence.
      soundOn = (frameIndex % SAMPLE_RATE) < 4800;
    }

    int16_t value = 0;

    if (soundOn) {
      value = static_cast<int16_t>(
        static_cast<int32_t>(WAVE[frameIndex % 16])
        * AMPLITUDE / 1000
      );
    }

    // Send the same sound to both audio channels.
    samples[2 * i]     = value;
    samples[2 * i + 1] = value;

    if (testMode != 'S') {
      ++frameIndex;

      uint32_t totalFrames =
        (testMode == 'T') ? SAMPLE_RATE : 3 * SAMPLE_RATE;

      if (frameIndex >= totalFrames) {
        testMode = 'S';
      }
    }
  }

  // Send zeros when idle to keep the speaker silent.
  writeAudio();
}