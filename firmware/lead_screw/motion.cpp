#include "motion.h"
#include "config.h"
#include "runtime.h"
#include "position.h"
#include "sensors.h"
#include "storage.h"
#include "report.h"
#include "state_machine.h"

void motionInit() {
  engine.init();
  stepper = engine.stepperConnectToPin(PIN_PUL);
  if (stepper == nullptr) {
    Serial.println("ERROR: เชื่อม stepper ไม่ได้ — เช็คขา PUL");
    while (true) delay(1000);
  }
  stepper->setDirectionPin(PIN_DIR);     // DIR = HIGH → ตำแหน่งเพิ่ม (ไปทาง PX3)
  stepper->setEnablePin(PIN_ENA, ENA_ACTIVE_LOW);
  stepper->setAutoEnable(false);         // คุม Enable เอง (มอเตอร์มีแรงยึดตลอดตอนหยุด)
  setMotorEnabled(ENABLE_ON_BOOT && !stopRequested);   // ปุ่ม STOP กดค้างตอนเปิดเครื่อง → ไม่ Enable
}

// ตั้งความเร็ว/ความเร่ง (หน่วย mm) ให้ library
void applySpeed(float mmPerSec, float mmPerSec2) {
  stepper->setSpeedInHz(lround(mmPerSec * STEPS_PER_MM));
  stepper->setAcceleration(lround(mmPerSec2 * STEPS_PER_MM));
  stepper->applySpeedAcceleration();     // มีผลทันทีแม้กำลังหมุนอยู่
}

void setMotorEnabled(bool on) {
  if (on) stepper->enableOutputs();
  else    stepper->disableOutputs();
  motorEnabled = on;
}

// ใช้ก่อนทุกคำสั่งเคลื่อนที่: ถ้า disable อยู่ จะส่ง pulse ไปแต่มอเตอร์ไม่หมุน → ตำแหน่งเพี้ยน
bool requireEnabled() {
  if (motorEnabled) return true;
  Serial.println("มอเตอร์ถูก Disable อยู่ → สั่ง H (home) หรือ N เพื่อ Enable ก่อน");
  return false;
}

// ---------------------------------------------------------------
//  ปุ่ม STOP
// ---------------------------------------------------------------
void reportStop(const char* where) {
  if (stopReported) return;
  stopReported = true;
  Serial.printf("[STOP] %s → หยุด %s ที่ pos_step %ld | มอเตอร์ Disable (ไม่มีไฟเข้า stepper)\n",
                stopFromRadio ? "E-STOP จาก Master" : "กดปุ่ม STOP", where, (long)stepper->getCurrentPosition());
  Serial.println("       ปล่อยปุ่ม แล้วสั่ง H เพื่อ home ใหม่ (H จะ Enable มอเตอร์ให้เอง)");
}

// ถ้า STOP ถูกกด → หยุดมอเตอร์ทันที + Disable + FAULT  คืนค่า true ถ้า STOP ทำงานอยู่
bool serviceStop() {
  if (!stopRequested) return false;
  if (stepper->isRunning()) {
    stepper->forceStop();
    while (stepper->isRunning()) delay(1);
  }
  if (motorEnabled) setMotorEnabled(false);   // ให้ library รู้ว่า Disable แล้ว (ขา ENA ถูกตัดใน interrupt แล้ว)
  enterFault(stopFromRadio ? "E-STOP จาก Master" : "กดปุ่ม STOP");
  return true;
}

// ---------------------------------------------------------------
//  คำสั่งเคลื่อนที่
// ---------------------------------------------------------------
void logBegin() {
  logStarted = logEnabled;
  if (!logStarted) return;
  long pos = stepper->getCurrentPosition();
  lastMark = floorDiv(pos, reportStep);
  Serial.printf("----- Position log (ทุก %.2f cm = %ld steps จาก home) -----\n", REPORT_EVERY_CM, reportStep);
  Serial.print("[เริ่ม] ");
  printReport(pos, encCount());
}

bool startMoveTo(long target) {
  if (!requireEnabled()) return false;
  if (!homed) {
    Serial.println("ปฏิเสธ: ยังไม่ได้ home (หรืออยู่ในสถานะ FAULT) → สั่ง H ก่อน");
    return false;
  }
  if (target < mmToSteps(SOFT_LIMIT_MIN_MM) || target > mmToSteps(SOFT_LIMIT_MAX_MM)) {
    Serial.printf("ปฏิเสธ: เป้าหมาย %.3f mm เกิน soft limit [%.1f, %.1f] mm\n",
                  stepsToMM(target), SOFT_LIMIT_MIN_MM, SOFT_LIMIT_MAX_MM);
    return false;
  }
  syncIfIdle();                    // เริ่มจากตำแหน่งจริงตาม encoder
  long now = stepper->getCurrentPosition();
  if (target == now) { Serial.println("อยู่ที่ตำแหน่งนั้นแล้ว"); return false; }

  bool positive = (target > now);
  if (limitAhead(positive)) {
    Serial.println("ไม่เลื่อน: limit ฝั่งนั้นทำงานอยู่");
    return false;
  }
  bool alreadyMoving = stepper->isRunning();
  movingPositive = positive;
  moveTarget = target;
  haveTarget = true;
  if (!alreadyMoving) logBegin();
  setState(SystemState::MOVING);
  stepper->moveTo(target);
  return true;
}

bool goToMM(float targetMM) {
  return startMoveTo(mmToSteps(targetMM));
}

bool moveByMM(float deltaMM) {
  syncIfIdle();
  return goToMM(positionMM() + deltaMM);
}

// รอจนมอเตอร์หยุดสนิท (เช็คปุ่ม STOP ระหว่างรอ)  คืนค่า false ถ้าถูก STOP
bool waitUntilStopped() {
  while (stepper->isRunning()) {
    if (serviceStop()) return false;
    delay(1);
  }
  return !stopRequested;
}

// ---------------------------------------------------------------
//  Limit switch + สเต็ปหาย — เรียกใน loop() ตลอดเวลา
// ---------------------------------------------------------------
// คืนค่า true ถ้าชน limit (หยุด ถอยออก และเข้า FAULT แล้ว)
bool checkLimits() {
  if (!stepper->isRunning()) return false;
  if (!limitAhead(movingPositive)) return false;

  bool hitPositive = movingPositive;
  // ชน limit → หยุดทันที แล้วถอยออก
  stepper->forceStop();
  while (stepper->isRunning()) delay(1);

  applySpeed(HOME_FAST_MM, accelMM);
  movingPositive = !movingPositive;
  stepper->move(movingPositive ? mmToSteps(LIMIT_BACKOFF_MM) : -mmToSteps(LIMIT_BACKOFF_MM));
  waitUntilStopped();
  applySpeed(speedMM, accelMM);
  enterFault(hitPositive ? "ชน limit PX3 (ฝั่งบวก)" : "ชน limit PX1 (ฝั่งลบ)");
  return true;
}

bool checkStepLoss() {
  if (!homed || getState() != SystemState::MOVING || !stepper->isRunning()) return false;
  float diff = encoderMM() - positionMM();
  if (fabsf(diff) <= STEP_LOSS_ALERT_MM) return false;

  stepper->forceStop();
  while (stepper->isRunning()) delay(1);
  stepLossAlert = true;
  Serial.printf("[ALERT] สเต็ปหาย: ตำแหน่งที่สั่ง %.3f mm | encoder %.3f mm | ต่างกัน %+.3f mm (เกณฑ์ %.2f mm)\n",
                positionMM(), encoderMM(), diff, STEP_LOSS_ALERT_MM);
  enterFault("ตรวจพบสเต็ปหาย");
  return true;
}

// รอการเคลื่อนที่แบบ block (ใช้กับ T และการชดเชย) — เช็คทั้ง STOP และ limit  คืนค่า true ถ้าไปถึงปกติ
bool waitMove() {
  while (stepper->isRunning()) {
    if (serviceStop()) { reportStop("move"); return false; }
    if (checkLimits()) return false;
    delay(1);
  }
  return true;
}

// ---------------------------------------------------------------
//  ทดสอบ 1 รอบมอเตอร์ (คำสั่ง T)
// ---------------------------------------------------------------
void testMove(long steps) {
  syncIfIdle();
  long c0 = encCount();
  movingPositive = steps > 0;
  if (limitAhead(movingPositive)) { Serial.println("  ไม่เลื่อน: limit ฝั่งนั้นทำงานอยู่"); return; }
  stepper->move(steps);
  waitMove();
  waitEncoderSettle();
  long  d = encCount() - c0;
  float expected = steps * ENC_COUNTS_PER_MM / STEPS_PER_MM;
  Serial.printf("  %+ld steps → encoder %ld count (ควรได้ %.0f) อัตราส่วน = %.3f\n",
                steps, d, expected, d / expected);
}

void testOneRev() {
  if (!requireEnabled()) return;
  Serial.printf("[TEST] หมุน 1 รอบมอเตอร์ = %ld steps\n", MOTOR_STEPS_PER_REV);
  long c0 = encCount();
  testMove(MOTOR_STEPS_PER_REV);
  if (!stopRequested) testMove(-MOTOR_STEPS_PER_REV);
  Serial.printf("  กลับมาคลาดจากจุดเริ่ม %ld count\n", encCount() - c0);
  Serial.println("  อัตราส่วน ≈ 1.000 = ตั้งค่าถูก | ≈ 0.5 หรือ 2 = MICROSTEP ไม่ตรง DIP | ค่าแปลก ๆ = มีทดรอบหรือสัญญาณรบกวน");
}

// ---------------------------------------------------------------
//  ชดเชยตำแหน่งตาม encoder และสรุปผลหลังเคลื่อนที่
// ---------------------------------------------------------------
void correctToTarget() {
  for (int i = 0; i < CORR_MAX_TRIES; i++) {
    long e   = encSteps();
    long err = moveTarget - e;
    if (labs(err) <= POS_TOL_STEPS) return;
    if (labs(err) > mmToSteps(CORR_MAX_MM)) {
      Serial.printf("  เตือน: encoder ห่างเป้า %+.3f mm มากเกินไป → ไม่ชดเชยเอง (เช็ค ENC_SIGN / สเกล / คัปปลิ้ง encoder)\n",
                    stepsToMM(err));
      return;
    }
    Serial.printf("  [ชดเชย] encoder ห่างเป้า %+ld steps (%+.4f mm) → ขยับแก้\n", err, stepsToMM(err));
    stepper->setCurrentPosition(e);
    movingPositive = (err > 0);
    if (limitAhead(movingPositive)) return;
    applySpeed(CORR_SPEED_MM, accelMM);
    stepper->moveTo(moveTarget);
    bool ok = waitMove();
    applySpeed(speedMM, accelMM);
    if (!ok) return;
    waitEncoderSettle();
  }
}

void finishMove() {
  waitEncoderSettle();
  long pos = stepper->getCurrentPosition();      // step ที่สั่งไปจริง
  long cnt = encCount();

  if (logStarted) {
    Serial.print("[จุดสุดท้าย] ");
    printReport(pos, cnt);                        // err ตรงนี้ = step ที่หลุด/คลาดก่อนชดเชย
    Serial.println("-------------------");
    logStarted = false;
  }
  Serial.println("เสร็จ");

  bool reachedCmd = haveTarget && (pos == moveTarget);   // สั่งครบ ไม่โดน X / STOP / limit ขัด
  if (CLOSED_LOOP && reachedCmd && motorEnabled && !stopRequested && getState() == SystemState::MOVING) {
    correctToTarget();
  }

  syncIfIdle();                                   // ตำแหน่ง stepper = encoder
  pos = stepper->getCurrentPosition();
  cnt = encCount();

  if (getState() == SystemState::MOVING) setState(SystemState::READY);

  if (haveTarget) {
    float tgtMM = stepsToMM(moveTarget);
    float encMM = cnt / ENC_COUNTS_PER_MM;
    Serial.printf("  เป้า: %.3f mm | ถึงจริง (encoder): %.3f mm | step error: %ld | count error: %ld | error: %+.4f mm\n",
                  tgtMM, encMM, pos - moveTarget, cnt - stepsToCount(moveTarget), encMM - tgtMM);
    if (!reachedCmd) Serial.println("  → ไปไม่ถึงเป้า (X / STOP / limit / สเต็ปหาย)");
    haveTarget = false;
  }
  printPosition();
  lastCount = cnt;
  saveState(false);
}
