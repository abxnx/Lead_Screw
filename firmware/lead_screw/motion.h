#pragma once
// =====================================================================
// motion.h — สั่งมอเตอร์: พัลส์ฮาร์ดแวร์ + ทางลาดเร่ง/ลด (FastAccelStepper), soft limit,
// limit sensor, ปุ่ม STOP, ชดเชยตำแหน่งตาม encoder และตรวจจับสเต็ปหาย
// ผู้รับผิดชอบหลัก: Jirayu (stepper), Chayapat (รวม encoder + stepper)
// =====================================================================
#include <Arduino.h>

void motionInit();                       // เชื่อม stepper (PUL/DIR/ENA) + enable ตอนเปิดเครื่อง

void applySpeed(float mmPerSec, float mmPerSec2);
void setMotorEnabled(bool on);
bool requireEnabled();

bool startMoveTo(long target);           // ไปตำแหน่ง absolute (steps) — ใช้ร่วมกันโดย G, M, P
bool goToMM(float targetMM);
bool moveByMM(float deltaMM);
bool waitUntilStopped();                 // false ถ้าถูก STOP
bool waitMove();                         // block จนเคลื่อนที่เสร็จ (เช็ค STOP และ limit)

bool serviceStop();                      // ถ้า STOP ถูกกด → หยุดมอเตอร์ + Disable + FAULT
void reportStop(const char* where);
bool checkLimits();                      // ชน limit → หยุด ถอยออก และเข้า FAULT
bool checkStepLoss();                    // |encoder - ตำแหน่งสั่ง| เกินเกณฑ์ → หยุดและเข้า FAULT

void logBegin();
void correctToTarget();                  // ชดเชยตำแหน่งตาม encoder ให้ถึง moveTarget
void finishMove();                       // สรุปผลตอนมอเตอร์เพิ่งหยุด

void testMove(long steps);
void testOneRev();                       // คำสั่ง T
