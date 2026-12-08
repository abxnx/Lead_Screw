#pragma once
// =====================================================================
// runtime.h — ตัวแปรสถานะที่ทุกโมดูลใช้ร่วมกัน (นิยามจริงอยู่ที่ runtime.cpp)
// =====================================================================
#include <Arduino.h>
#include <FastAccelStepper.h>
#include <ESP32Encoder.h>
#include <Preferences.h>

extern FastAccelStepperEngine engine;
extern FastAccelStepper *stepper;
extern ESP32Encoder encoder;
extern Preferences prefs;

extern float speedMM;            // ความเร็วที่ใช้กับคำสั่งเคลื่อนที่ (mm/s)
extern float accelMM;            // ความเร่ง (mm/s²)

extern bool motorEnabled;        // สถานะขา ENA
extern bool homed;               // true = home สำเร็จและยังไม่ถูกล้างจาก STOP / limit / สเต็ปหาย
extern bool movingPositive;      // ทิศที่กำลังวิ่ง (ใช้เช็ค limit ฝั่งที่ถูก)
extern bool wasRunning;          // ใช้จับจังหวะ "เพิ่งหมุนเสร็จ"

extern long moveTarget;          // เป้าหมายของการเคลื่อนที่ล่าสุด (steps)
extern bool haveTarget;

extern bool logEnabled;          // สลับด้วยคำสั่ง L
extern bool logStarted;
extern long reportStep;          // REPORT_EVERY_CM แปลงเป็น steps
extern long lastMark;
extern long lastCount;           // encoder ครั้งล่าสุดที่พิมพ์ (ตอนหมุนด้วยมือ)

extern long savedEnc;            // ค่าที่บันทึกใน flash
extern long savedPos;
extern bool savedHomed;
extern bool pendingSave;
extern unsigned long lastChangeMs;

extern volatile bool stopRequested;   // ตั้งโดย interrupt ของปุ่ม STOP
extern bool stopReported;
extern volatile bool stopFromRadio;   // STOP ครั้งล่าสุดมาจาก Master (ESP-NOW) ไม่ใช่ปุ่ม
extern bool stepLossAlert;            // true = เคยตรวจพบสเต็ปหายตั้งแต่ home ครั้งล่าสุด
