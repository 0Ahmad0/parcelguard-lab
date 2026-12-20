#include <Arduino_FreeRTOS.h>
#include <task.h>
#include <util/atomic.h>

// ParcelGuard / classroom model: LED = motor command, not mechanical motion.
constexpr uint8_t JAM_IN = 2, RESET_BTN = 3, REPLAY_BTN = 4;
constexpr uint8_t MOTOR = 5, JAM_LED = 6, INJECT = 7, LOAD = 8, MISS_LED = 12;
constexpr uint32_t LIMIT_US = 100000UL, LOAD_US = 320000UL;
constexpr uint32_t PHASE_US[] = {30000UL, 55000UL, 80000UL, 105000UL};
constexpr uint8_t CASES = sizeof(PHASE_US) / sizeof(PHASE_US[0]);
TaskHandle_t monitorTask;
volatile bool armed = false, edgeSeen = false, resultReady = false, resetAllowed = false;
volatile uint32_t edgeUs, latencyUs;

// INT0 timestamps the input only. It never touches the motor output.
void captureJam() {
  if (armed && !edgeSeen) {
    edgeUs = micros();
    edgeSeen = true;
  }
}

// Called with active RTOS scheduler. Reset never starts the belt if jam is low.
bool armConveyor() {
  bool started = false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (digitalRead(JAM_IN) == HIGH) {
      edgeSeen = false;
      resultReady = false;
      digitalWrite(JAM_LED, LOW);
      digitalWrite(MISS_LED, LOW);
      digitalWrite(MOTOR, HIGH);
      armed = true;
      started = true;
    }
  }
  return started;
}

void watchJam(void *) {
  TickType_t next = xTaskGetTickCount();
  bool prevReset = false;
  for (;;) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      // Also recognize a held-low input if an edge timestamp is unavailable.
      if (armed && (edgeSeen || digitalRead(JAM_IN) == LOW)) {
        digitalWrite(MOTOR, LOW);  // action first; reporting is done elsewhere
        const uint32_t stopped = micros();
        armed = false;
        digitalWrite(JAM_LED, HIGH);
        if (edgeSeen) {
          latencyUs = stopped - edgeUs;
          resultReady = true;
          digitalWrite(MISS_LED, latencyUs > LIMIT_US);
        }
      }
    }
    const bool reset = digitalRead(RESET_BTN) == LOW;
    if (resetAllowed && reset && !prevReset && !armed) armConveyor();
    prevReset = reset;
    xTaskDelayUntil(&next, 2);  // two WDT ticks; deadline judged in microseconds
  }
}

bool takeResult(uint32_t &us) {
  bool found = false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (resultReady) {
      us = latencyUs;
      resultReady = false;
      found = true;
    }
  }
  return found;
}

// INJECT uses open-drain behavior (only LOW or high impedance), so the JAM
// button can safely share the input in the diagram. D2 pull-up supplies HIGH.
void injectJam(bool active) { pinMode(INJECT, active ? OUTPUT : INPUT); }

void runPhase(bool inverted) {
  // Same code, pins, release offsets and CPU work. Only priorities change.
  if (inverted) {
    vTaskPrioritySet(nullptr, 2);
    vTaskPrioritySet(monitorTask, 1);
  } else {
    vTaskPrioritySet(monitorTask, 2);
    vTaskPrioritySet(nullptr, 1);
  }
  if (inverted) Serial.println(F("B | LOAD FIRST | monitor=1, load=2"));
  else Serial.println(F("A | JAM FIRST  | monitor=2, load=1"));
  uint32_t worst = 0;
  uint8_t notes = 0, misses = 0;
  for (uint8_t i = 0; i < CASES; ++i) {
    if (!armConveyor()) {
      Serial.println(F("INVALID | release JAM and press REPLAY"));
      return;
    }
    vTaskDelay(12);  // visible idle gap before the next load pulse
    digitalWrite(LOAD, HIGH);
    const uint32_t start = micros();
    bool fired = false;
    // Bounded CPU work, no delay/yield here, but interrupts remain on.
    while (true) {
      const uint32_t elapsed = micros() - start;
      if (!fired && elapsed >= PHASE_US[i]) {
        injectJam(true);
        fired = true;
      }
      if (elapsed >= LOAD_US) break;
    }
    digitalWrite(LOAD, LOW);
    // JAM stays active after the burst to allow B's monitor to run.
    vTaskDelay(8);
    injectJam(false);
    uint32_t us;
    Serial.print(F("Trial ")); Serial.print(i + 1);
    Serial.print(F(" | inject at +")); Serial.print(PHASE_US[i] / 1000UL);
    if (takeResult(us)) {
      ++notes;
      if (us > worst) worst = us;
      if (us > LIMIT_US) ++misses;
      Serial.print(F(" ms | stop in ")); Serial.print(us); Serial.print(F(" us | "));
      Serial.println(us > LIMIT_US ? F("MISS") : F("PASS"));
    } else {
      Serial.println(F(" ms | INVALID: missing stop measurement"));
    }
    vTaskDelay(20);
  }
  Serial.print(F("RESULT | worst=")); Serial.print(worst);
  Serial.print(F(" us | misses=")); Serial.print(misses); Serial.print('/');
  Serial.print(notes); Serial.print(F(" | invalid=")); Serial.println(CASES - notes);
}

void demo(void *) {
  for (;;) {
    resetAllowed = false;
    vTaskDelay(80);
    Serial.println(F("\nPARCELGUARD / 100 ms DEADLINE / Hands off buttons during AUTO"));
    runPhase(false);
    runPhase(true);
    vTaskPrioritySet(monitorTask, 2);
    vTaskPrioritySet(nullptr, 1);
    armConveyor();
    resetAllowed = true;
    Serial.println(F("MANUAL READY | J = jam | R = reset after release | A = replay"));
    bool released = false;
    for (;;) {
      uint32_t us;
      if (takeResult(us)) {
        Serial.print(F("MANUAL stop in us: ")); Serial.println(us);
      }
      if (digitalRead(REPLAY_BTN) == HIGH) released = true;
      else if (released) break;
      vTaskDelay(2);
    }
  }
}

void setup() {
  pinMode(JAM_IN, INPUT_PULLUP);
  pinMode(RESET_BTN, INPUT_PULLUP);
  pinMode(REPLAY_BTN, INPUT_PULLUP);
  digitalWrite(INJECT, LOW);
  injectJam(false);
  pinMode(MOTOR, OUTPUT);
  pinMode(JAM_LED, OUTPUT);
  pinMode(LOAD, OUTPUT);
  pinMode(MISS_LED, OUTPUT);
  Serial.begin(115200);
  attachInterrupt(digitalPinToInterrupt(JAM_IN), captureJam, FALLING);
  if (xTaskCreate(watchJam, "Jam", 160, nullptr, 2, &monitorTask) != pdPASS ||
      xTaskCreate(demo, "Bench", 240, nullptr, 1, nullptr) != pdPASS) {
    digitalWrite(MOTOR, LOW);
    digitalWrite(JAM_LED, HIGH);
    Serial.println(F("FAULT: task creation failed")); Serial.flush();
    for (;;) {}
  }
}
void loop() {}
