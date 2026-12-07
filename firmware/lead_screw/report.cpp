#include "report.h"
#include "config.h"
#include "runtime.h"
#include "position.h"
#include "sensors.h"
#include "state_machine.h"

// ตำแหน่ง        = ตำแหน่งจริงจาก encoder (cm)
// expected_step  = step ที่ตรงกับตำแหน่ง encoder นั้น
// expected_count = count ที่ตรงกับ step ที่ส่งไป
// err_*          = pos − expected
void printReport(long posStep, long posCount) {
  float cm       = posCount / ENC_COUNTS_PER_MM / 10.0;
  long  expStep  = lround(posCount * STEPS_PER_MM / ENC_COUNTS_PER_MM);
  long  expCount = stepsToCount(posStep);
  Serial.printf("ตำแหน่ง : %.4f cm || pos_step : %ld | expected_step : %ld | err_step : %ld"
                "  ||  pos_count : %ld || expected_count : %ld ||  err_count : %ld\n",
                cm, posStep, expStep, posStep - expStep,
                posCount, expCount, posCount - expCount);
}

void printPosition() {
  float cmd = positionMM();
  float enc = encoderMM();
  Serial.printf("  ตำแหน่ง: %8.3f mm | encoder: %8.3f mm | ต่างกัน: %+.3f mm\n",
                cmd, enc, enc - cmd);
}

void printSensors() {
  Serial.printf("  Sensor:  PX1=%s  PX2=%s  PX3=%s",
                isOn(PIN_PX1) ? "ON" : "off",
                isOn(PIN_PX2) ? "ON" : "off",
                isOn(PIN_PX3) ? "ON" : "off");
  if (USE_STOP_BTN) Serial.printf("  STOP=%s", stopPressedNow() ? "PRESSED" : "off");
  Serial.println();
}

void printStatus() {
  long pos = stepper->getCurrentPosition();
  long cnt = encCount();
  Serial.println("----------- สถานะ -----------");
  Serial.printf("  State:   %s%s\n", stateName(getState()), stepLossAlert ? "  (พบสเต็ปหาย)" : "");
  Serial.printf("  Motor:   %s\n", motorEnabled ? "Enabled" : "DISABLED (ปล่อยฟรี)");
  Serial.printf("  Homed:   %s\n", homed ? "yes" : "NO");
  printPosition();
  Serial.print("  ");
  printReport(pos, cnt);
  if (pos != 0) Serial.printf("  → %.2f count/step (ควรได้ %.2f)\n", (float)cnt / pos, ENC_COUNTS_PER_MM / STEPS_PER_MM);
  Serial.printf("  ความเร็ว: %.2f mm/s | ความเร่ง: %.1f mm/s²\n", speedMM, accelMM);
  Serial.printf("  สเกล:    %.1f steps/mm (microstep 1/%.0f)\n", STEPS_PER_MM, MICROSTEP);
  Serial.printf("  Soft limit: [%.1f, %.1f] mm | เกณฑ์สเต็ปหาย: %.2f mm\n", SOFT_LIMIT_MIN_MM, SOFT_LIMIT_MAX_MM, STEP_LOSS_ALERT_MM);
  Serial.printf("  Log:     %s\n", logEnabled ? "ทุก 0.5 cm" : "ทุก 200 ms");
  printSensors();
  Serial.println("-----------------------------");
  lastCount = cnt;                 // กันพิมพ์ซ้ำใน loop
}

void printHelp() {
  Serial.println();
  Serial.println("คำสั่ง (ชื่อเต็ม หรือตัวอักษรเดียว):");
  Serial.println("  home  | H          homing ไป PX2 (จำเป็นก่อนเคลื่อนที่ และหลัง STOP / FAULT ทุกครั้ง)");
  Serial.println("  move <mm> | G <mm> ไปที่ตำแหน่ง (mm)      เช่น move 25");
  Serial.println("  M <mm>             เลื่อนจากที่เดิม (mm)   เช่น M -5");
  Serial.println("  P <steps>          เลื่อนตาม step ดิบ      เช่น P200, P-200");
  Serial.println("  speed <mm/s> | V   ตั้งความเร็ว   เช่น speed 10  (เปล่า = แสดง)");
  Serial.println("  accel <mm/s²> | A  ตั้งความเร่ง   เช่น A 50     (เปล่า = แสดง)");
  Serial.println("  stop  | X          หยุดตามทางลาดความเร็ว");
  Serial.println("  status | S         สถานะ");
  Serial.println("  sensors            ค่า sensor PX1/PX2/PX3 และปุ่ม STOP");
  Serial.println("  Z          ตั้งตรงนี้เป็น 0");
  Serial.println("  L          เปิด/ปิด log ทุก 0.5 cm");
  Serial.println("  O          คาลิเบรตจุด 0 (หลัง H)");
  Serial.println("  W / R / C  บันทึก / ดู / ลบ ค่าใน flash");
  Serial.println("  T          ทดสอบ ±1 รอบมอเตอร์");
  Serial.println("  N          Enable / Disable มอเตอร์");
  Serial.println("  help       แสดงรายการนี้");
  Serial.println("  ปุ่ม STOP (ฮาร์ดแวร์): หยุดทันทีทุกสถานะ ตัด ENA แล้วเข้า FAULT ต้อง home ใหม่");
  Serial.println();
}
