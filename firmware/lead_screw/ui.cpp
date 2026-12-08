#include "ui.h"
#include "config.h"
#include "runtime.h"
#include "position.h"
#include "sensors.h"
#include "motion.h"
#include "homing.h"
#include "storage.h"
#include "report.h"
#include "state_machine.h"

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  // ----- ปุ่ม STOP: ไม่รับคำสั่งใหม่ระหว่างที่ยังกดค้าง -----
  if (stopPressedNow()) {
    Serial.println("[STOP] ปุ่มยังถูกกดอยู่ → ปล่อยปุ่มก่อน");
    return;
  }
  if (stopRequested) {             // STOP ที่ยังไม่ถูกประมวลผล (กดแล้วปล่อยเร็ว) → หยุดและเข้า FAULT ก่อนรับคำสั่งใหม่
    bool moving = stepper->isRunning();
    serviceStop();
    reportStop(moving ? "move" : "(idle)");
  }
  stopRequested = false;           // ล้างธง STOP สำหรับคำสั่งใหม่ (สถานะ FAULT ยังอยู่จนกว่าจะ home)
  stopReported  = false;
  stopFromRadio = false;

  // ----- ชื่อคำสั่งแบบเต็ม → แปลงเป็นคำสั่งตัวอักษรเดียว -----
  int w = 0;
  while (w < (int)line.length() && isAlpha(line.charAt(w))) w++;
  if (w > 1) {
    String word = line.substring(0, w);
    word.toLowerCase();
    String rest = line.substring(w);
    rest.trim();
    if      (word == "home")    line = "H";
    else if (word == "move")    line = "G " + rest;
    else if (word == "speed")   line = "V " + rest;
    else if (word == "accel")   line = "A " + rest;
    else if (word == "stop")    line = "X";
    else if (word == "status")  line = "S";
    else if (word == "sensors") { printSensors(); return; }
    else if (word == "help")    { printHelp(); return; }
    else { Serial.println("ไม่รู้จักคำสั่ง"); printHelp(); return; }
  }

  char cmd = toupper(line.charAt(0));
  String argText = line.substring(1);
  argText.trim();
  float value = argText.toFloat();
  bool hasValue = argText.length() > 0;

  switch (cmd) {
    case 'G':
      if (!hasValue) { Serial.println("ใส่ตำแหน่งด้วย เช่น move 25"); break; }
      if (goToMM(value)) Serial.printf("ไปที่ %.3f mm\n", value);
      break;

    case 'M':
      if (!hasValue) { Serial.println("ใส่ระยะด้วย เช่น M -5"); break; }
      if (moveByMM(value)) Serial.printf("เลื่อน %+.3f mm\n", value);
      break;

    case 'P': {
      long steps = argText.toInt();
      if (steps == 0) { Serial.println("ใส่จำนวน step ด้วย เช่น P200 หรือ P-200"); break; }
      syncIfIdle();
      if (startMoveTo(stepper->getCurrentPosition() + steps))
        Serial.printf("เลื่อน %+ld steps (%+.3f mm)\n", steps, stepsToMM(steps));
      break;
    }

    case 'V':
      if (hasValue) {
        if (value <= 0 || value > MAX_SPEED_MM) {
          Serial.printf("ความเร็วต้องอยู่ระหว่าง 0 – %.0f mm/s\n", MAX_SPEED_MM); break;
        }
        speedMM = value;
        applySpeed(speedMM, accelMM);
        prefs.putFloat("spd", speedMM);
      }
      Serial.printf("ความเร็ว = %.2f mm/s (%ld steps/s = %.2f rev/s)\n",
                    speedMM, mmToSteps(speedMM), speedMM / MM_PER_REV);
      break;

    case 'A':
      if (hasValue) {
        if (value <= 0 || value > MAX_ACCEL_MM) {
          Serial.printf("ความเร่งต้องอยู่ระหว่าง 0 – %.0f mm/s²\n", MAX_ACCEL_MM); break;
        }
        accelMM = value;
        applySpeed(speedMM, accelMM);
        prefs.putFloat("acc", accelMM);
      }
      Serial.printf("ความเร่ง = %.1f mm/s² (ถึงความเร็วเต็มใน %.2f s, ระยะ %.3f mm)\n",
                    accelMM, speedMM / accelMM, speedMM * speedMM / (2.0 * accelMM));
      break;

    case 'H':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (stop)"); break; }
      homePX2();
      printStatus();
      break;

    case 'X':
      stepper->stopMove();
      Serial.println("หยุด");
      break;

    case 'Z':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (stop)"); break; }
      stepper->setCurrentPosition(0);
      encoder.clearCount();
      lastCount = 0;
      Serial.println("ตั้งตำแหน่งนี้เป็น 0 mm");
      saveState(true);
      break;

    case 'S':
      printStatus();
      break;

    case 'L':
      logEnabled = !logEnabled;
      Serial.printf("Position log: %s\n", logEnabled ? "ทุก 0.5 cm" : "ปิด (แสดงทุก 200 ms แทน)");
      break;

    case 'O': {
      if (!homed) { Serial.println("สั่ง H ก่อน แล้วขยับไปจุด 0 จริงด้วย P/M แล้วค่อยส่ง O"); break; }
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (stop)"); break; }
      // homing ตั้งจุด PX2 ติด = -HOME_OFFSET_MM  → จุด 0 ใหม่อยู่ห่างจาก PX2 = offset + ตำแหน่งตอนนี้
      syncIfIdle();
      float now = positionMM();
      float suggested = HOME_OFFSET_MM + now;
      Serial.printf("ตำแหน่งตอนนี้จากจุด 0: %ld steps (%.3f mm)\n",
                    (long)stepper->getCurrentPosition(), now);
      Serial.printf("ตั้ง  const float HOME_OFFSET_MM = %.3f;  ใน config.h แล้ว upload และสั่ง home\n", suggested);
      break;
    }

    case 'W':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (stop)"); break; }
      saveState(true);
      break;

    case 'R':
      printSaved();
      break;

    case 'C':
      clearSaved();
      break;

    case 'T':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (stop)"); break; }
      testOneRev();
      printStatus();
      saveState(false);
      break;

    case 'N':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (stop)"); break; }
      syncIfIdle();                // ตำแหน่ง stepper = encoder ก่อนเปลี่ยนสถานะ
      setMotorEnabled(!motorEnabled);
      if (motorEnabled) {
        Serial.printf("มอเตอร์ Enable แล้ว — ตำแหน่งตาม encoder = %.3f mm\n", positionMM());
        if (!homed) Serial.println("  ยังไม่ได้ home → สั่ง H ก่อนเคลื่อนที่");
      } else {
        Serial.println("มอเตอร์ Disable แล้ว (ปล่อยฟรี หมุนด้วยมือได้)");
      }
      break;

    default:
      Serial.println("ไม่รู้จักคำสั่ง");
      printHelp();
  }
}
