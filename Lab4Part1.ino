/**
 * @file Lab4Part1.ino
 * @author Volodymyr Kuchera
 * @date 12-August-2026
 * @brief EE 474 Lab 4 Part I: simulated Shortest Remaining Time First scheduling.
 *
 * This sketch creates three equal-priority worker tasks and one higher-priority
 * scheduler task on ESP32-S3 core 0. The scheduler simulates SRTF by suspending
 * every worker except the unfinished task with the smallest remaining execution
 * time. Worker priorities are never changed to imitate SRTF.
 *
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
    write4Bits(0x03);
    delayMicroseconds(4500);
    write4Bits(0x03);
    delayMicroseconds(4500);
    write4Bits(0x03);
    delayMicroseconds(150);
    write4Bits(0x02);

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


/** @brief GPIO connected to the external LED. */
static constexpr uint8_t LED_PIN = 5;
/** @brief I2C address used by the 16x2 LCD. */
static constexpr uint8_t LCD_ADDRESS = 0x27;
/** @brief LCD width in characters. */
static constexpr uint8_t LCD_COLUMNS = 16;
/** @brief LCD height in characters. */
static constexpr uint8_t LCD_ROWS = 2;

SimpleI2CLcd lcd(LCD_ADDRESS, LCD_COLUMNS, LCD_ROWS);

// Total simulated execution times required by the lab.
const TickType_t ledTaskExecutionTime = pdMS_TO_TICKS(500);
const TickType_t counterTaskExecutionTime = pdMS_TO_TICKS(2000);
const TickType_t alphabetTaskExecutionTime = pdMS_TO_TICKS(13000);

// Per-step simulated execution quanta. These divide the required totals exactly.
static const TickType_t LED_STEP_TIME = pdMS_TO_TICKS(50);       // 10 LED steps
static const TickType_t COUNTER_STEP_TIME = pdMS_TO_TICKS(100); // 20 counter steps
static const TickType_t ALPHABET_STEP_TIME = pdMS_TO_TICKS(500); // 26 letters

// Remaining execution time used by the SRTF scheduler.
volatile TickType_t remainingLedTime = ledTaskExecutionTime;
volatile TickType_t remainingCounterTime = counterTaskExecutionTime;
volatile TickType_t remainingAlphabetTime = alphabetTaskExecutionTime;

// A completed task is excluded until every task has completed the current round.
volatile bool ledComplete = false;
volatile bool counterComplete = false;
volatile bool alphabetComplete = false;

TaskHandle_t ledTaskHandle = nullptr;
TaskHandle_t counterTaskHandle = nullptr;
TaskHandle_t alphabetTaskHandle = nullptr;
TaskHandle_t schedulerTaskHandle = nullptr;

/**
 * @brief Subtracts one simulated execution quantum without underflow.
 *
 * @param remaining Reference to the task's remaining execution time in ticks.
 * @param quantum Amount of simulated execution time consumed by this step.
 * @return The new remaining execution time in ticks.
 */
static TickType_t consumeTime(volatile TickType_t &remaining, TickType_t quantum) {
  if (remaining > quantum) {
    remaining -= quantum;
  } else {
    remaining = 0;
  }
  return remaining;
}

/**
 * @brief Worker task that blinks the external LED in a 500 ms pattern.
 *
 * Each time the SRTF scheduler resumes this task, the task toggles the LED once,
 * consumes 50 ms of simulated execution time, then suspends itself. Ten steps
 * represent the specified 500 ms total execution time.
 *
 * @param arg Unused FreeRTOS task argument.
 */
void ledTask(void *arg) {
  (void)arg;
  bool ledState = false;

  for (;;) {
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState ? HIGH : LOW);

    if (consumeTime(remainingLedTime, LED_STEP_TIME) == 0) {
      digitalWrite(LED_PIN, LOW);
      ledState = false;
      ledComplete = true;
      remainingLedTime = ledTaskExecutionTime;
      Serial.println("[LED] complete; remaining time reset");
    }

    vTaskSuspend(nullptr);
  }
}

/**
 * @brief Worker task that counts from 1 through 20 on the I2C LCD.
 *
 * Each scheduler resume displays one count value and consumes 100 ms of simulated
 * execution time. Twenty steps represent the specified 2 s total execution time.
 *
 * @param arg Unused FreeRTOS task argument.
 */
void counterTask(void *arg) {
  (void)arg;
  int count = 1;

  for (;;) {
    lcd.setCursor(0, 0);
    lcd.print("Counter:        ");
    lcd.setCursor(9, 0);
    if (count < 10) {
      lcd.print(' ');
    }
    lcd.print(count);

    if (consumeTime(remainingCounterTime, COUNTER_STEP_TIME) == 0) {
      counterComplete = true;
      remainingCounterTime = counterTaskExecutionTime;
      count = 1;
      Serial.println("[COUNTER] complete; remaining time reset");
    } else {
      ++count;
    }

    vTaskSuspend(nullptr);
  }
}

/**
 * @brief Worker task that prints A through Z to the Serial Monitor.
 *
 * Each scheduler resume prints one letter and consumes 500 ms of simulated
 * execution time. Twenty-six steps represent the specified 13 s total time.
 *
 * @param arg Unused FreeRTOS task argument.
 */
void alphabetTask(void *arg) {
  (void)arg;
  char letter = 'A';

  for (;;) {
    Serial.printf("[ALPHABET] %c\n", letter);

    if (consumeTime(remainingAlphabetTime, ALPHABET_STEP_TIME) == 0) {
      alphabetComplete = true;
      remainingAlphabetTime = alphabetTaskExecutionTime;
      letter = 'A';
      Serial.println("[ALPHABET] complete; remaining time reset");
    } else {
      ++letter;
    }

    vTaskSuspend(nullptr);
  }
}

/**
 * @brief Selects and runs the unfinished task with the shortest remaining time.
 *
 * The scheduler has a higher FreeRTOS priority than all three workers. It does
 * not change worker priorities. Instead, it suspends all workers, resumes only
 * the task with the minimum remaining execution time, and delays for that task's
 * simulated quantum. A completed task is excluded for the rest of the round;
 * when all three have completed, a new round begins.
 *
 * @param arg Unused FreeRTOS task argument.
 */
void scheduleTasks(void *arg) {
  (void)arg;

  TaskHandle_t lastSelected = nullptr;
  uint32_t roundNumber = 1;

  for (;;) {
    if (ledComplete && counterComplete && alphabetComplete) {
      Serial.printf("[SRTF] round %lu complete\n\n", static_cast<unsigned long>(roundNumber));
      ++roundNumber;
      ledComplete = false;
      counterComplete = false;
      alphabetComplete = false;
      lastSelected = nullptr;
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    // Enforce the lab rule: all non-selected workers stay suspended.
    vTaskSuspend(ledTaskHandle);
    vTaskSuspend(counterTaskHandle);
    vTaskSuspend(alphabetTaskHandle);

    TaskHandle_t selected = nullptr;
    TickType_t selectedRemaining = portMAX_DELAY;
    TickType_t selectedQuantum = pdMS_TO_TICKS(1);
    const char *selectedName = "NONE";

    if (!ledComplete && remainingLedTime < selectedRemaining) {
      selected = ledTaskHandle;
      selectedRemaining = remainingLedTime;
      selectedQuantum = LED_STEP_TIME;
      selectedName = "LED";
    }

    if (!counterComplete && remainingCounterTime < selectedRemaining) {
      selected = counterTaskHandle;
      selectedRemaining = remainingCounterTime;
      selectedQuantum = COUNTER_STEP_TIME;
      selectedName = "COUNTER";
    }

    if (!alphabetComplete && remainingAlphabetTime < selectedRemaining) {
      selected = alphabetTaskHandle;
      selectedRemaining = remainingAlphabetTime;
      selectedQuantum = ALPHABET_STEP_TIME;
      selectedName = "ALPHABET";
    }

    if (selected != nullptr) {
      if (selected != lastSelected) {
        const unsigned long remainingMs =
            static_cast<unsigned long>(selectedRemaining * portTICK_PERIOD_MS);
        Serial.printf("[SRTF] selected %s, remaining=%lu ms\n", selectedName, remainingMs);
        lastSelected = selected;
      }

      vTaskResume(selected);
      // This delay represents the selected task's execution quantum and gives the
      // lower-priority worker time to execute one step and suspend itself.
      vTaskDelay(selectedQuantum);
    } else {
      // Defensive fallback. This should only occur during a state transition.
      vTaskDelay(pdMS_TO_TICKS(1));
    }
  }
}

/**
 * @brief Initializes hardware and creates all Part I FreeRTOS tasks on core 0.
 */
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Lab 4 Part I");

  // All worker tasks use the same priority. The scheduler alone is higher.
  xTaskCreatePinnedToCore(ledTask, "LED Blinker", 2048, nullptr, 1,
                          &ledTaskHandle, 0);
  xTaskCreatePinnedToCore(counterTask, "Counter", 3072, nullptr, 1,
                          &counterTaskHandle, 0);
  xTaskCreatePinnedToCore(alphabetTask, "Alphabet", 2048, nullptr, 1,
                          &alphabetTaskHandle, 0);

  // Prevent workers from starting until the scheduler selects them.
  vTaskSuspend(ledTaskHandle);
  vTaskSuspend(counterTaskHandle);
  vTaskSuspend(alphabetTaskHandle);

  xTaskCreatePinnedToCore(scheduleTasks, "SRTF Scheduler", 4096, nullptr, 2,
                          &schedulerTaskHandle, 0);

  Serial.println("Lab 4 Part I started: SRTF simulation on core 0");
}

/**
 * @brief Arduino loop is unused because FreeRTOS tasks perform all application work.
 */
void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}