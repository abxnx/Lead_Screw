#pragma once
// =====================================================================
// config.h
// รวม pin map, ค่าคาลิเบรต และค่าคงที่ของระบบไว้ที่เดียว
// ผู้รับผิดชอบหลัก: บทบาท 2 (ฮาร์ดแวร์และการต่อสาย) + บทบาท 6 (การสอบเทียบ)
//
// ***สำคัญ*** ห้ามใช้ขา GPIO0, GPIO45, GPIO46 (strapping),
// GPIO19/GPIO20 (USB D-/D+), GPIO26 (flash CS), GPIO18 (RGB LED),
// GPIO40/GPIO41 (I2C เซนเซอร์บนบอร์ด) เว้นแต่เข้าใจผลกระทบแล้ว (ดูหัวข้อ 2.3)
// =====================================================================

// ---------- Pin map: TB6600 (PUL/DIR/ENA) ----------
#define PIN_PUL 10 // PUL+
#define PIN_DIR 11 // DIR+
#define PIN_ENA 14 // TB6600 ENA+ (ENA- ต่อลง GND) — ยืนยันจาก arduino_code/Final_stepper_encoder.ino
                   // LOW = Enable (มอเตอร์ทำงาน/ยึดแกน), HIGH = Disable (ปล่อยอิสระ หมุนด้วยมือได้)

// ---------- Pin map: Proximity sensor (ผ่าน DST-1R4P-N) ----------
#define PIN_SENSOR_LEFT 37  // เซนเซอร์ซ้ายสุด (Left End-Stop)
#define PIN_SENSOR_HOME 38  // เซนเซอร์ตรงกลาง = HOME (0.00 cm)
#define PIN_SENSOR_RIGHT 39 // เซนเซอร์ขวาสุด (Right End-Stop)

// ---------- Pin map: ปุ่มหยุดฉุกเฉิน ----------
#define PIN_ESTOP 9 // STOP button: ขาหนึ่ง -> GPIO9, อีกขา -> GND (internal pull-up, NC switch)

// ---------- Pin map: Encoder A/B (ผ่าน optocoupler PC817/EL817) ----------
#define PIN_ENCODER_A 12 // OUTA (สีขาว)
#define PIN_ENCODER_B 13 // OUTB (สีเขียว)

// ---------- ค่าจากการสอบเทียบ (บทบาท 6 ต้องวัดจากชุดจริง) ----------
#define LEAD_MM_PER_REV 4.0 // วัดจริง 23/11/2026: หมุน 10 รอบ ได้ 4 cm (ยืนยันแล้ว)
#define MICROSTEP 4         // แก้ไข 06/12/2026: ยืนยันจากภาพถ่าย DIP switch จริง S1=OFF,S2=ON,S3=OFF = 800 pulse/rev (ค่าเดิม m=1 ที่บันทึกไว้ก่อนหน้าอ่านผิด)
#define ENCODER_PPR 600 // HN3806-AB600N: 600 พัลส์ต่อรอบ (x4 ถ้า decode แบบ 4 เท่า)
#define ENCODER_DECODE_X4 true

// ---------- ค่าที่คำนวณอัตโนมัติ (ห้ามแก้ตรงนี้ ให้ไปแก้ MICROSTEP/LEAD_MM_PER_REV ด้านบนแทน) ----------
#define STEPS_PER_REV  (200 * MICROSTEP)             // = 800
#define COUNTS_PER_REV (ENCODER_PPR * 4)             // = 2400
#define STEPS_PER_MM   (STEPS_PER_REV / LEAD_MM_PER_REV)   // = 200
#define COUNTS_PER_MM  (COUNTS_PER_REV / LEAD_MM_PER_REV)  // = 600
// Peak current: S4=ON,S5=OFF,S6=ON -> 1.2A (ตรงพิกัดมอเตอร์ 17HS3401-A พอดี ไม่เกิน)

// ---------- ขีดจำกัดการเคลื่อนที่ (soft limit, นอกเหนือจาก hardware limit sensor)
// ----------
#define SOFT_LIMIT_MIN_MM -100.0
#define SOFT_LIMIT_MAX_MM 120.0

// ---------- ความเร็ว/ความเร่งเริ่มต้น ----------
#define DEFAULT_SPEED_MM_S 5.0
#define DEFAULT_ACCEL_MM_S2 20.0

// ---------- Serial ----------
#define SERIAL_BAUD 115200
