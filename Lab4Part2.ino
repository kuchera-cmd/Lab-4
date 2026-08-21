/**
 * @file Lab4Part2.ino
 * @author Volodymyr Kuchera
 * @date 12-August-2026
 * @brief EE 474 Lab 4 Part II: dual-core light sensing and synchronization.
 *
 * This sketch uses ESP32-S3 FreeRTOS tasks on both CPU cores. Core 0 samples a
 * photoresistor, computes a five-sample simple moving average (SMA), and updates
 * an I2C LCD only when the displayed data changes. Core 1 monitors the SMA for
 * anomalies and calculates prime numbers through 5000 in the background.
 * Shared light data is protected with a binary semaphore.
 *
 * Hardware assumptions (change the constants below if your wiring differs):
 * - Photoresistor voltage-divider output to GPIO 4 (ADC capable).
 * - No separate alarm LED is required; the LCD backlight is used as the anomaly indicator.
 * - 16x2 I2C LCD at address 0x27 with SDA on GPIO 18 and SCL on GPIO 17.
 * - Serial Monitor at 115200 baud.
 */

#include <Arduino.h>
#include <Wire.h>

#define SDA_PIN 18
#define SCL_PIN 17


/**
 * @brief Minimal HD44780-over-PCF8574 I2C LCD driver.
 *
 * This small helper replaces the external LCD-library dependency. It uses
 * the Arduino Wire library directly and assumes the common PCF8574 backpack bit
 * mapping: P0=RS, P1=RW, P2=EN, P3=backlight, P4..P7=D4..D7.
 */
class SimpleI2CLcd {
 public:
  /**
   * @brief Constructs an LCD interface for a PCF8574 backpack.
   * @param address 7-bit I2C address of the backpack.
   * @param columns Number of LCD character columns.
   * @param rows Number of LCD character rows.
   */
  SimpleI2CLcd(uint8_t address, uint8_t columns, uint8_t rows)
      : address_(address), columns_(columns), rows_(rows), backlightMask_(0x08) {}

  /** @brief Initializes the LCD in 4-bit mode. */
  void init() {
    delay(50);
    write4Bits(0x30);
    delayMicroseconds(4500);
    write4Bits(0x30);
    delayMicroseconds(4500);
    write4Bits(0x30);
    delayMicroseconds(150);
    write4Bits(0x20);

    command(0x28);  // 4-bit, 2-line, 5x8 font
    command(0x08);  // display off
    clear();
    command(0x06);  // entry mode: increment, no shift
    command(0x0C);  // display on, cursor off, blink off
  }

  /** @brief Enables the LCD backpack backlight. */
  void backlight() {
    backlightMask_ = 0x08;
    expanderWrite(0x00);
  }

  /** @brief Disables the LCD backpack backlight. */
  void noBacklight() {
    backlightMask_ = 0x00;
    expanderWrite(0x00);
  }

  /** @brief Clears the LCD and returns the cursor home. */
  void clear() {
    command(0x01);
    delayMicroseconds(2000);
  }

  /**
   * @brief Positions the LCD cursor.
   * @param column Zero-based column index.
   * @param row Zero-based row index.
   */
  void setCursor(uint8_t column, uint8_t row) {
    static const uint8_t rowOffsets[] = {0x00, 0x40, 0x14, 0x54};
    if (row >= rows_) {
      row = rows_ - 1;
    }
    if (column >= columns_) {
      column = columns_ - 1;
    }
    command(0x80 | (column + rowOffsets[row]));
  }

  /** @brief Writes a null-terminated string to the LCD. */
  void print(const char *text) {
    while (*text != '\0') {
      write(static_cast<uint8_t>(*text++));
    }
  }

  /** @brief Writes one character to the LCD. */
  void print(char value) { write(static_cast<uint8_t>(value)); }

  /** @brief Writes a signed integer in decimal form to the LCD. */
  void print(int value) {
    char buffer[16];
    snprintf(buffer, sizeof(buffer), "%d", value);
    print(buffer);
  }

 private:
  static constexpr uint8_t LCD_RS = 0x01;
  static constexpr uint8_t LCD_EN = 0x04;

  uint8_t address_;
  uint8_t columns_;
  uint8_t rows_;
  uint8_t backlightMask_;

  /** @brief Sends an HD44780 instruction byte. */
  void command(uint8_t value) { send(value, 0x00); }

  /** @brief Sends one display-data byte. */
  void write(uint8_t value) { send(value, LCD_RS); }

  /** @brief Sends a complete byte as two 4-bit transfers. */
  void send(uint8_t value, uint8_t mode) {
    write4Bits((value & 0xF0) | mode);
    write4Bits(((value << 4) & 0xF0) | mode);
  }

  /** @brief Sends one 4-bit nibble and pulses the enable line. */
  void write4Bits(uint8_t value) {
    expanderWrite(value);
    pulseEnable(value);
  }

  /** @brief Writes one byte to the PCF8574 I2C expander. */
  void expanderWrite(uint8_t value) {
    Wire.beginTransmission(address_);
    Wire.write(value | backlightMask_);
    Wire.endTransmission();
  }

  /** @brief Generates the HD44780 enable pulse for the current nibble. */
  void pulseEnable(uint8_t value) {
    expanderWrite(value | LCD_EN);
    delayMicroseconds(1);
    expanderWrite(value & static_cast<uint8_t>(~LCD_EN));
    delayMicroseconds(50);
  }
};


/** @brief ADC pin connected to the photoresistor divider output. */
static constexpr uint8_t LIGHT_SENSOR_PIN = 4;
/** @brief I2C address of the LCD. */
static constexpr uint8_t LCD_ADDRESS = 0x27;
/** @brief Number of samples in the required SMA window. */
static constexpr size_t SMA_WINDOW = 5;
/** @brief High anomaly threshold from the lab specification. */
static constexpr float HIGH_ANOMALY_THRESHOLD = 3800.0f;
/** @brief Low anomaly threshold from the lab specification. */
static constexpr float LOW_ANOMALY_THRESHOLD = 300.0f;
/** @brief Light sensor sampling period. */
static constexpr TickType_t SAMPLE_PERIOD = pdMS_TO_TICKS(100);
/** @brief Prime output period: 200 ms = 5 prime numbers per second. */
static constexpr TickType_t PRIME_PRINT_PERIOD = pdMS_TO_TICKS(200);
/** @brief Time the LCD backlight is turned off for each anomaly flash. */
static constexpr TickType_t ANOMALY_DIM_TIME = pdMS_TO_TICKS(500);
/** @brief Pause between anomaly flashes required by the lab. */
static constexpr TickType_t ANOMALY_FLASH_PAUSE = pdMS_TO_TICKS(2000);

SimpleI2CLcd lcd(LCD_ADDRESS, 16, 2);
SemaphoreHandle_t lightSemaphore = nullptr;
SemaphoreHandle_t i2cMutex = nullptr;

// Shared data. Every multi-variable read/write is protected by lightSemaphore.
volatile int sharedLightLevel = 0;
volatile float sharedSma = 0.0f;
volatile uint8_t sharedSampleCount = 0;
volatile uint32_t sharedSequence = 0;

/**
 * @brief Determines whether an integer is prime.
 *
 * The divisor search stops once divisor*divisor exceeds @p value, which avoids
 * unnecessary checks while remaining correct for values through 5000.
 *
 * @param value Integer to test.
 * @return true if @p value is prime; otherwise false.
 */
bool isPrime(uint32_t value) {
  if (value < 2) {
    return false;
  }
  if (value == 2) {
    return true;
  }
  if ((value % 2U) == 0U) {
    return false;
  }

  for (uint32_t divisor = 3; divisor * divisor <= value; divisor += 2) {
    if ((value % divisor) == 0U) {
      return false;
    }
  }
  return true;
}

/**
 * @brief Samples the photoresistor and computes a five-sample SMA on core 0.
 *
 * A circular buffer stores the newest five ADC readings. The binary semaphore is
 * taken only while publishing the latest raw value, SMA, sample count, and update
 * sequence, keeping the critical section short.
 *
 * @param arg Unused FreeRTOS task argument.
 */
void lightDetectorTask(void *arg) {
  (void)arg;

  int samples[SMA_WINDOW] = {0, 0, 0, 0, 0};
  size_t nextIndex = 0;
  size_t validSamples = 0;
  long runningSum = 0;

  for (;;) {
    const int lightLevel = analogRead(LIGHT_SENSOR_PIN);

    if (validSamples < SMA_WINDOW) {
      samples[nextIndex] = lightLevel;
      runningSum += lightLevel;
      ++validSamples;
    } else {
      runningSum -= samples[nextIndex];
      samples[nextIndex] = lightLevel;
      runningSum += lightLevel;
    }

    nextIndex = (nextIndex + 1U) % SMA_WINDOW;
    const float sma = static_cast<float>(runningSum) /
                      static_cast<float>(validSamples);

    if (xSemaphoreTake(lightSemaphore, portMAX_DELAY) == pdTRUE) {
      sharedLightLevel = lightLevel;
      sharedSma = sma;
      sharedSampleCount = static_cast<uint8_t>(validSamples);
      ++sharedSequence;
      xSemaphoreGive(lightSemaphore);
    }

    vTaskDelay(SAMPLE_PERIOD);
  }
}

/**
 * @brief Displays changed light data and logs it to Serial on core 0.
 *
 * The task copies the shared data while holding the semaphore, immediately
 * releases it, and performs the slower LCD/Serial operations afterward. The LCD
 * is refreshed only when a new sample changes the raw value or rounded SMA.
 *
 * @param arg Unused FreeRTOS task argument.
 */
void lcdTask(void *arg) {
  (void)arg;

  int lastLight = -1;
  int lastRoundedSma = -1;
  uint32_t lastSequence = 0;

  for (;;) {
    int lightLevel = 0;
    float sma = 0.0f;
    uint8_t sampleCount = 0;
    uint32_t sequence = 0;

    if (xSemaphoreTake(lightSemaphore, portMAX_DELAY) == pdTRUE) {
      lightLevel = sharedLightLevel;
      sma = sharedSma;
      sampleCount = sharedSampleCount;
      sequence = sharedSequence;
      xSemaphoreGive(lightSemaphore);
    }

    const int roundedSma = static_cast<int>(sma + 0.5f);
    if (sequence != lastSequence &&
        (lightLevel != lastLight || roundedSma != lastRoundedSma)) {
      char row0[17];
      char row1[17];
      snprintf(row0, sizeof(row0), "Light:%4d      ", lightLevel);
      snprintf(row1, sizeof(row1), "SMA:%4d n:%u   ", roundedSma, sampleCount);

      if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
        lcd.setCursor(0, 0);
        lcd.print(row0);
        lcd.setCursor(0, 1);
        lcd.print(row1);
        xSemaphoreGive(i2cMutex);
      }

      Serial.printf("[LIGHT] raw=%d sma=%.1f samples=%u core=%d\n",
                    lightLevel, sma, sampleCount, xPortGetCoreID());

      lastLight = lightLevel;
      lastRoundedSma = roundedSma;
    }
    lastSequence = sequence;

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

/**
 * @brief Changes the LCD backlight brightness three times when the SMA is abnormal.
 *
 * The alarm is armed only after five valid samples exist. An anomaly is defined as
 * SMA > 3800 or SMA < 300. Because no separate alarm LED is wired, the task
 * uses the I2C LCD backlight as the visual alarm: backlight OFF (dim), then ON
 * (bright), three times with a two-second pause between flashes.
 * It triggers once per transition into the anomaly state and
 * rearms after the SMA returns to the normal range.
 *
 * @param arg Unused FreeRTOS task argument.
 */
void anomalyAlarmTask(void *arg) {
  (void)arg;
  bool anomalyWasActive = false;

  for (;;) {
    float sma = 0.0f;
    uint8_t sampleCount = 0;

    if (xSemaphoreTake(lightSemaphore, portMAX_DELAY) == pdTRUE) {
      sma = sharedSma;
      sampleCount = sharedSampleCount;
      xSemaphoreGive(lightSemaphore);
    }

    const bool anomalyActive =
        (sampleCount >= SMA_WINDOW) &&
        (sma > HIGH_ANOMALY_THRESHOLD || sma < LOW_ANOMALY_THRESHOLD);

    if (anomalyActive && !anomalyWasActive) {
      Serial.printf("[ALARM] anomaly detected: SMA=%.1f core=%d\n",
                    sma, xPortGetCoreID());

      // No separate alarm LED is wired. Use LCD backlight brightness as alarm.
      for (int flash = 0; flash < 3; ++flash) {
        // DIM: switch the PCF8574-controlled LCD backlight off.
        if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
          lcd.noBacklight();
          xSemaphoreGive(i2cMutex);
        }
        Serial.printf("[ALARM] backlight DIM %d/3\n", flash + 1);
        vTaskDelay(ANOMALY_DIM_TIME);

        // BRIGHT: restore the LCD backlight.
        if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
          lcd.backlight();
          xSemaphoreGive(i2cMutex);
        }
        Serial.printf("[ALARM] backlight BRIGHT %d/3\n", flash + 1);

        if (flash < 2) {
          vTaskDelay(ANOMALY_FLASH_PAUSE);
        }
      }
    }

    if (!anomalyActive && anomalyWasActive) {
      Serial.println("[ALARM] light returned to normal range; alarm re-armed");
    }

    anomalyWasActive = anomalyActive;
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

/**
 * @brief Calculates and prints every prime number from 2 through 5000 on core 1.
 *
 * This lower-priority background task simulates a compute-heavy workload while the
 * higher-priority anomaly task remains responsive. A short yield delay is inserted
 * periodically so other ready tasks are not starved by Serial output or computation.
 *
 * @param arg Unused FreeRTOS task argument.
 */
void primeCalculationTask(void *arg) {
  (void)arg;

  Serial.println("[BUILD 5PPS] PRIME TASK = 200 ms BETWEEN PRINTS");
  Serial.printf("[PRIME] calculation started on core %d\n", xPortGetCoreID());

  for (uint32_t value = 2; value <= 5000; ++value) {
    if (isPrime(value)) {
      Serial.printf("[PRIME t=%lu ms] %lu\n",
                    static_cast<unsigned long>(millis()),
                    static_cast<unsigned long>(value));

      // 200 ms between printed primes = 5 primes per second.
      vTaskDelay(pdMS_TO_TICKS(200));
    }
  }

  Serial.println("[PRIME] calculation complete through 5000");
  vTaskDelete(nullptr);
}

/**
 * @brief Initializes hardware, semaphore synchronization, and dual-core tasks.
 */
void setup() {
  Serial.begin(115200);
  delay(500);

  analogReadResolution(12);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.beginTransmission(LCD_ADDRESS);
  if (Wire.endTransmission() == 0) {
    Serial.printf("I2C LCD found at 0x%02X on SDA=%d, SCL=%d\n",
                  LCD_ADDRESS, SDA_PIN, SCL_PIN);
  } else {
    Serial.printf("WARNING: no I2C response at 0x%02X on SDA=%d, SCL=%d\n",
                  LCD_ADDRESS, SDA_PIN, SCL_PIN);
  }
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Lab 4 Part II");

  lightSemaphore = xSemaphoreCreateBinary();
  i2cMutex = xSemaphoreCreateMutex();

  if (lightSemaphore == nullptr || i2cMutex == nullptr) {
    Serial.println("FATAL: failed to create synchronization object");
    while (true) {
      delay(1000);
    }
  }

  // A binary semaphore is created empty; give it once so it can guard shared data.
  xSemaphoreGive(lightSemaphore);

  // Core 0: sensing and display.
  xTaskCreatePinnedToCore(lightDetectorTask, "Light Detector", 3072, nullptr, 2,
                          nullptr, 0);
  xTaskCreatePinnedToCore(lcdTask, "LCD Display", 4096, nullptr, 1,
                          nullptr, 0);

  // Core 1: anomaly detection is higher priority than background prime calculation.
  xTaskCreatePinnedToCore(anomalyAlarmTask, "Anomaly Alarm", 3072, nullptr, 2,
                          nullptr, 1);
  xTaskCreatePinnedToCore(primeCalculationTask, "Prime Calculation", 4096, nullptr, 1,
                          nullptr, 1);

  Serial.println("[BUILD] ANOMALY INDICATOR = I2C LCD BACKLIGHT BRIGHTNESS");
  Serial.println("[BUILD 5PPS] Lab4Part2_FINAL_5PPS uploaded");
  Serial.println("Lab 4 Part II started: dual-core light monitor");
}

/**
 * @brief Arduino loop is intentionally idle because FreeRTOS tasks do all work.
 */
void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}