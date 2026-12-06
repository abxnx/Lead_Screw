#pragma once
// =====================================================================
// sensors.h
// ผู้รับผิดชอบหลัก: บทบาท 5 (Firmware การตรวจวัด)
// อ่าน proximity sensor 3 ตัว (SN04-N ผ่าน DST-1R4P-N, active-high) และปุ่มหยุดฉุกเฉิน
// (NC switch บน GPIO9, interrupt-latched) — logic ตรงกับ arduino_code/Leadscrew_Final.ino
// ที่ผ่านการทดสอบฮาร์ดแวร์จริงแล้ว ห้ามเปลี่ยนจังหวะ/เงื่อนไขโดยไม่ทดสอบซ้ำ
// =====================================================================

void sensorsInit();

// เรียกทุกรอบ loop() ไว้เผื่อขยายอนาคต (ปัจจุบัน sensor ลิมิตอ่านตรงไม่ผ่าน debounce
// และปุ่ม STOP ใช้ interrupt latch ตามของจริงที่ทดสอบผ่านแล้ว)
void sensorsUpdate();

bool sensorHomeTriggered();
bool sensorLeftLimitTriggered();
bool sensorRightLimitTriggered();

// true ถ้าปุ่มหยุดฉุกเฉินเคยถูกกด (latched) และยังไม่ถูก clear — ใช้ gate การเคลื่อนที่ทุกจุดตาม R7
bool eStopTriggered();

// อ่านระดับสัญญาณดิบของปุ่ม STOP ตอนนี้ (ไม่ผ่าน latch) — ใช้เช็คว่า "ปล่อยปุ่มหรือยัง"
// ก่อนจะยอมรับคำสั่งใหม่ (ต้องปล่อยปุ่มก่อนถึงจะสั่งเคลื่อนที่ต่อได้)
bool eStopPressedNow();

// clear latch ของปุ่ม STOP — เรียกเฉพาะตอนรับคำสั่งใหม่ "หลัง" เช็คแล้วว่า eStopPressedNow()
// เป็น false (ปล่อยปุ่มแล้ว) เท่านั้น ตาม state_machine.cpp (ต้อง home ใหม่หลัง STOP ทุกครั้ง)
void eStopClearLatch();
