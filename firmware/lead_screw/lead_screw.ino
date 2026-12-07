/*
  ================================================================
   Lead Screw Linear Stage — Cucumber RS (ESP32-S2) + TB6600 + NEMA17 + Encoder HN3806-AB-600N
   ไฟล์หลักมีเฉพาะ setup() / loop() — logic ทั้งหมดอยู่ในโมดูลข้างเคียง:
     config.h          pin map, ค่าสอบเทียบ, ค่าคงที่
     runtime.*         ตัวแปรสถานะที่ใช้ร่วมกัน
     position.*        แปลงหน่วย + อ่าน encoder (PCNT)
     sensors.*         proximity sensor + ปุ่ม STOP (interrupt)
     motion.*          พัลส์ฮาร์ดแวร์/ทางลาด, soft limit, limit, สเต็ปหาย, ชดเชยตำแหน่ง
     homing.*          homing (R1)
     storage.*         เก็บค่าลง flash
     state_machine.*   IDLE / HOMING / READY / MOVING / FAULT
     report.*          พิมพ์ตำแหน่ง/สถานะ/รายการคำสั่ง
     ui.*              ตัวแปลคำสั่ง (R6)
     espnow_link.*     ESP-NOW (X3) + telemetry ทุก 10 ms (X5)
     protocol.h        รูปแบบข้อมูล ESP-NOW (ไฟล์เดียวกับ firmware/master/protocol.h)

  Library: FastAccelStepper (gin66), ESP32Encoder (Kevin Harrington); Preferences มากับ ESP32 core
  Serial Monitor: 115200 baud, line ending = Newline — พิมพ์ help เพื่อดูคำสั่ง
  ================================================================
*/
#include <Arduino.h>
#include "config.h"
#include "runtime.h"
#include "position.h"
#include "sensors.h"
#include "motion.h"
#include "homing.h"
#include "storage.h"
#include "report.h"
#include "state_machine.h"
#include "ui.h"
#include "espnow_link.h"

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(50);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}   // รอ USB ของ ESP32-S2
  delay(200);

  sensorsInit();                               // sensor + ปุ่ม STOP
  encoderInit();                               // PCNT นับ encoder
  motionInit();                                // stepper (PUL/DIR/ENA)

  reportStep = lround(REPORT_EVERY_CM * 10.0 * STEPS_PER_MM);   // 0.5 cm → 1000 steps
  if (reportStep < 1) reportStep = 1;

  storageInit();                               // โหลดตำแหน่ง/ความเร็ว/ความเร่งจาก flash
  applySpeed(speedMM, accelMM);
  stateInit();

  Serial.println("=== Lead screw controller ===");
  printStatus();
  printHelp();
  linkBegin();                                 // ESP-NOW
}

void loop() {
  linkPoll();                                  // คำสั่งไร้สายจาก Master

  // 1) รับคำสั่ง
  if (Serial.available() > 0) {
    handleCommand(Serial.readStringUntil('\n'));
  }

  // 2) ปุ่ม STOP
  if (stopRequested) {
    bool moving = stepper->isRunning();
    serviceStop();
    reportStop(moving ? "move" : "(idle)");
  }

  // 3) เช็ค limit และสเต็ปหาย ตลอดเวลาที่มอเตอร์หมุน
  checkLimits();
  checkStepLoss();

  // 4) แสดงตำแหน่งระหว่างหมุน และสรุปตอนหมุนเสร็จ
  static unsigned long lastPrint = 0;
  bool running = stepper->isRunning();

  if (running) {
    if (logStarted) {
      // log ทุก 0.5 cm: พิมพ์เมื่อข้ามจุด 0, 0.5, 1.0 ... cm จาก home
      long pos = stepper->getCurrentPosition();
      long mark = floorDiv(pos, reportStep);
      if (mark != lastMark) {
        lastMark = mark;
        printReport(pos, encCount());
      }
    } else if (millis() - lastPrint >= 200) {
      lastPrint = millis();
      printPosition();
    }
  }
  if (wasRunning && !running) {
    finishMove();
  }
  wasRunning = running;

  // 5) หมุนด้วยมือ: แสดงค่า encoder ทุก 100 ms เมื่อมีการเปลี่ยนแปลง
  static unsigned long lastManual = 0;
  if (!running && millis() - lastManual >= 100) {
    lastManual = millis();
    long current = encCount();
    if (current != lastCount) {
      syncIfIdle();                // หมุนด้วยมือ → ตำแหน่ง stepper ตาม encoder
      printReport(stepper->getCurrentPosition(), current);
      lastCount    = current;
      lastChangeMs = millis();
      pendingSave  = true;
    }
  }

  // 6) หมุนด้วยมือแล้วนิ่ง IDLE_SAVE_MS → บันทึกลง flash
  if (!running && pendingSave && millis() - lastChangeMs >= IDLE_SAVE_MS) {
    saveState(false);
  }
}
