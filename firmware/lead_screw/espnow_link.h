#pragma once
// =====================================================================
// espnow_link.h — ชั้นสื่อสารไร้สาย ESP-NOW ฝั่งแกน (Slave) — ส่วนขยาย X3 และ X5
// ผู้รับผิดชอบหลัก: Metheewat และ Matawin (ทำร่วมกัน)
//
//   - คำสั่งจาก Master เป็นข้อความเดียวกับที่พิมพ์ใน Serial ("move 25", "home", "stop", ...)
//     → ตอบ ACK แล้วส่งเข้า handleCommand() ตัวเดียวกับ Serial
//   - telemetry ทุก 10 ms ส่งจาก FreeRTOS task แยก → ส่งต่อเนื่องแม้ loop ถูก block ตอน homing
//   - ถ้างานที่สั่งจาก Master กำลังวิ่งอยู่แล้วไม่ได้ยิน Master เกิน LINK_TIMEOUT_MS → สั่ง stop
// =====================================================================
void linkBegin();   // เรียกท้าย setup()
void linkPoll();    // เรียกต้น loop()
