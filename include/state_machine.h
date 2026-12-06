#pragma once
// =====================================================================
// state_machine.h
// ผู้รับผิดชอบหลัก: บทบาท 4 (Firmware การเคลื่อนที่)
// ตามหัวข้อ 3.1 ข้อ 7: ต้องมีแผนภาพ state machine และเงื่อนไขเปลี่ยนสถานะ
// ตัวอย่าง state: IDLE, HOMING, READY, MOVING, FAULT
// =====================================================================

enum class SystemState {
    IDLE,
    HOMING,
    READY,
    MOVING,
    FAULT
};

// คืนชื่อ state เป็น string สำหรับรายงานสถานะทาง Serial (R6)
const char* stateToString(SystemState state);

// เรียกทุกรอบ loop() เพื่ออัปเดต state machine
void stateMachineUpdate();

// ขอเปลี่ยน state (ฟังก์ชันควรตรวจเงื่อนไขก่อนเปลี่ยนจริง เช่น FAULT ต้อง home ใหม่ก่อนเสมอ ตาม R7)
void requestState(SystemState next);

SystemState getCurrentState();

// true ถ้าพร้อมรับคำสั่งใหม่ (ปุ่ม STOP ต้องถูกปล่อยก่อนเสมอ ตรงกับของจริงที่ทดสอบผ่านแล้ว)
// เรียกจาก ui.cpp ก่อนประมวลผลคำสั่ง Serial ทุกครั้ง
bool stateMachineCanAcceptNewCommand();

// ให้ ui.cpp เรียกแทนการเรียก motion.cpp ตรง ๆ — ฟังก์ชันนี้คุมลำดับ state ให้ถูกต้อง
// (IDLE/READY/FAULT -> HOMING -> READY หรือ FAULT) คืน true ถ้า home สำเร็จ
bool stateMachineRequestHoming();

// ให้ ui.cpp เรียกแทนการเรียก motion.cpp ตรง ๆ — ต้องอยู่ READY (home แล้ว) เท่านั้นถึงจะสั่งได้
// ถ้าเคลื่อนที่ไม่ถึงเป้าหมาย (โดน E-stop หรือชน limit) จะบังคับเข้า FAULT และล้างสถานะ homed
// ตาม R7 (ต้อง home ใหม่เสมอหลังเหตุฉุกเฉิน ไม่ว่าจะเกิดระหว่าง homing หรือเคลื่อนที่ปกติ)
bool stateMachineRequestMoveTo(float targetMm);
