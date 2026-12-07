#pragma once
// =====================================================================
// position.h — แปลงหน่วย mm <-> steps <-> encoder count และอ่านตำแหน่งจริง
// ผู้รับผิดชอบหลัก: Nattanon, Chayapat (encoder)
// =====================================================================
#include <Arduino.h>

void encoderInit();                 // เริ่ม PCNT นับ encoder แบบ 4x (เฟส A/B)

long  mmToSteps(float mm);
float stepsToMM(long steps);
float positionMM();                 // ตำแหน่งที่สั่ง (นับจาก step)
long  encCount();                   // count ของ encoder (คูณ ENC_SIGN แล้ว)
float encoderMM();                  // ตำแหน่งจริงจาก encoder
long  encSteps();                   // ตำแหน่งจาก encoder แปลงเป็นหน่วย step
long  stepsToCount(long steps);
long  floorDiv(long a, long b);
void  syncIfIdle();                 // ตั้งตำแหน่ง stepper ให้ตรงกับ encoder (เฉพาะตอนมอเตอร์หยุด)
void  waitEncoderSettle();          // รอให้ encoder นิ่งหลังมอเตอร์หยุด
