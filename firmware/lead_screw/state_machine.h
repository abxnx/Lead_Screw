#pragma once
// =====================================================================
// state_machine.h — สถานะของระบบ: IDLE, HOMING, READY, MOVING, FAULT
//   IDLE   ยังไม่ได้ home
//   HOMING กำลังค้นหาจุดอ้างอิง
//   READY  home แล้ว พร้อมรับคำสั่งเคลื่อนที่
//   MOVING กำลังเคลื่อนที่
//   FAULT  STOP / ชน limit / สเต็ปหาย / homing ล้มเหลว → ล้าง homed ออกได้ทางเดียวคือสั่ง H
// =====================================================================
enum class SystemState { IDLE, HOMING, READY, MOVING, FAULT };

void stateInit();                       // เรียกหลังโหลดค่าจาก flash
SystemState getState();
void setState(SystemState next);
const char* stateName(SystemState s);

// เข้าสถานะ FAULT: ล้าง homed (ต้อง home ใหม่ก่อนเคลื่อนที่) และบันทึกลง flash
void enterFault(const char* reason);
