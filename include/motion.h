#pragma once
#include <stdint.h>
// =====================================================================
// motion.h
// ผู้รับผิดชอบหลัก: บทบาท 4 (Firmware การเคลื่อนที่)
// สร้างพัลส์ PUL/DIR/ENA, ทางลาดความเร็ว (accel/decel ramp), homing
// ใช้วิธีที่เหมาะสม เช่น hardware timer / RMT / LEDC แทน digitalWrite ใน loop()
// (ดูคำถามออกแบบข้อ 6 ในหัวข้อ 3.1)
// =====================================================================

void motionInit();

// เริ่ม homing ตามข้อกำหนด R1: เคลื่อนเข้าหาเซนเซอร์ home แล้วตั้งตำแหน่งเป็น 0 mm
// หมายเหตุ: เป็น blocking call (รอจนจบขั้นตอน homing ทั้งหมดก่อนคืนค่า) ตรงกับ
// arduino_code/Leadscrew_Final.ino ที่ทดสอบฮาร์ดแวร์จริงแล้ว — ดูหมายเหตุใน motion.cpp
void motionStartHoming();

// true ถ้า home แล้วและยังไม่โดนล้างสถานะ (เช่นโดน E-stop) — ต้อง home ใหม่ก่อนสั่งเคลื่อนที่ถ้า false
bool motionIsHomed();

// สั่งไปตำแหน่งเป้าหมาย (mm) ด้วยความเร็วที่ตั้งไว้ล่าสุด (R3)
void motionMoveTo(float targetMm);

// ตั้งความเร็วเป้าหมาย mm/s (R4)
void motionSetSpeed(float speedMmS);

// หยุดทันที (ใช้ตอน soft/hard limit หรือ E-stop ตาม R2, R7)
void motionEmergencyStop();

// ปลด ENA (ตัดไฟ driver จริงทาง PIN_ENA) + ล้างสถานะ homed
// (หลัง E-stop/FAULT ต้อง home ใหม่ก่อนทำงานต่อ ตาม R7)
void motionDisableDriver();

// สั่ง ENA กลับมา Enable (ใช้ตอนเริ่ม homing ใหม่ หลังเคยโดน motionDisableDriver() มา)
void motionEnableDriver();

// ต้องเรียกถี่ ๆ ใน loop() เพื่อเดินทางลาดความเร็วและตรวจสถานะการเคลื่อนที่
void motionUpdate();

bool motionIsMoving();
float motionGetCommandedPositionMm();
