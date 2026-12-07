#include "position.h"
#include "config.h"
#include "runtime.h"

void encoderInit() {
  ESP32Encoder::useInternalWeakPullResistors = puType::up;   // ESP32Encoder เวอร์ชันเก่าใช้ UP
  encoder.attachFullQuad(PIN_ENC_A, PIN_ENC_B);
  encoder.clearCount();
}

long mmToSteps(float mm) {
  return lround(mm * STEPS_PER_MM);
}

float stepsToMM(long steps) {
  return steps / STEPS_PER_MM;
}

float positionMM() {
  return stepsToMM(stepper->getCurrentPosition());
}

long encCount() {
  return (long)encoder.getCount() * ENC_SIGN;
}

float encoderMM() {
  return encCount() / ENC_COUNTS_PER_MM;
}

long encSteps() {
  return lround(encCount() * STEPS_PER_MM / ENC_COUNTS_PER_MM);
}

void syncIfIdle() {
  if (stepper->isRunning()) return;
  stepper->setCurrentPosition(encSteps());
}

long stepsToCount(long steps) {    // 800 steps/rev → 3 count/step
  return lround(steps * ENC_COUNTS_PER_MM / STEPS_PER_MM);
}

long floorDiv(long a, long b) {    // หารปัดลง (ใช้ได้กับค่าติดลบ)
  long q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) q--;
  return q;
}

void waitEncoderSettle() {
  unsigned long t0 = millis();
  unsigned long lastChange = millis();
  long last = encCount();
  while (millis() - t0 < SETTLE_TIMEOUT_MS) {
    long now = encCount();
    if (now != last) { last = now; lastChange = millis(); }
    if (millis() - lastChange >= SETTLE_STABLE_MS) return;
    delay(1);
  }
}
