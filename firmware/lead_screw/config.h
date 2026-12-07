#pragma once
// =====================================================================
// config.h — pin map, ค่าสอบเทียบ และค่าคงที่ของระบบทั้งหมดอยู่ที่ไฟล์นี้ไฟล์เดียว
// ผู้รับผิดชอบหลัก: Nattanon (ต่อสาย/pin map), Jirayu (สอบเทียบ stepper/encoder)
//
// ห้ามใช้ขา GPIO0, GPIO45, GPIO46 (strapping), GPIO19/GPIO20 (USB D-/D+),
// GPIO26 (flash CS), GPIO18 (RGB LED), GPIO40/GPIO41 (I2C เซนเซอร์บนบอร์ด)
// =====================================================================
#include <Arduino.h>
#include <math.h>

// ----- ขา -----
const int PIN_PUL = 10;
const int PIN_DIR = 11;
const int PIN_ENA = 14;      // TB6600 ENA+
const int PIN_PX1 = 37;      // limit ฝั่งลบ
const int PIN_PX2 = 38;      // จุด home (อยู่ระหว่าง PX1 กับ PX3)
const int PIN_PX3 = 39;      // limit ฝั่งบวก
const int PIN_ENC_A = 13;
const int PIN_ENC_B = 12;
const int PIN_STOP  = 9;     // ปุ่ม STOP: ขาหนึ่ง → GPIO 9, อีกขา → GND (ใช้ pull-up ภายใน)

// ----- ปุ่ม STOP -----
const bool USE_STOP_BTN   = true;   // false = ไม่ใช้ปุ่ม STOP
//   true  = NC (ปกติปิด): ปกติขาเป็น LOW, กดแล้ววงจรเปิด → HIGH → STOP (สายขาดก็หยุด = ปลอดภัยกว่า)
//   false = NO (ปกติเปิด): ปกติขาเป็น HIGH, กดแล้ววงจรปิด → LOW → STOP
const bool STOP_SWITCH_NC = true;

// ----- Enable (TB6600) -----
//   true  = ขา ENA เป็น LOW → มอเตอร์ทำงาน  (ต่อ ENA- ลง GND, ENA+ เข้าขา 14: ENA+ HIGH = ปล่อยมอเตอร์)
//   false = ขา ENA เป็น HIGH → มอเตอร์ทำงาน (ต่อแบบ common-anode: ENA+ ไป 3.3V/5V, ENA- เข้าขา 14)
const bool ENA_ACTIVE_LOW = true;
const bool ENABLE_ON_BOOT = true;  // true = enable มอเตอร์ทันทีตอนเปิดเครื่อง

// ----- Sensor -----
const int SENSOR_ON = HIGH;  // ระดับสัญญาณตอน sensor เจอวัตถุ (NPN ส่วนใหญ่เป็น LOW)

// ----- มอเตอร์ + lead screw -----
const float STEPS_PER_REV = 200;   // มอเตอร์ 1.8° = 200 steps/รอบ
const float MICROSTEP     = 4;     // ตั้งให้ตรงกับ DIP switch ของ TB6600
const float MM_PER_REV    = 4.0;   // lead screw 4 mm ต่อรอบ
const float STEPS_PER_MM  = STEPS_PER_REV * MICROSTEP / MM_PER_REV;
const long  MOTOR_STEPS_PER_REV = lround(STEPS_PER_REV * MICROSTEP);   // 800 (ใช้กับคำสั่ง T)

// ----- Encoder -----
const float ENC_PPR         = 600;                           // HN3806-600N
const float ENC_COUNTS_PER_REV = ENC_PPR * 4;                // นับทุกขอบ A+B = 2400 counts/รอบ
const float ENC_MM_PER_REV  = 4.0;                           // ระยะต่อรอบของแกนที่ encoder ติดอยู่
const float ENC_COUNTS_PER_MM = ENC_COUNTS_PER_REV / ENC_MM_PER_REV;
const int   ENC_SIGN        = 1;    // ถ้า stepper ไปทางบวกแต่ encoder ติดลบ → เปลี่ยนเป็น -1

// ----- ความเร็ว (หน่วย mm/s และ mm/s²) -----
const float DEFAULT_SPEED_MM = 30.0;   // ความเร็วเริ่มต้น (ถ้ามีค่าใน flash จะใช้ค่านั้นแทน)
const float DEFAULT_ACCEL_MM = 50.0;   // ความเร่งเริ่มต้น
const float MAX_SPEED_MM = 30.0;   // กันพิมพ์ค่าเกิน
const float MAX_ACCEL_MM = 500.0;

// ----- Homing -----
const float HOME_FAST_MM   = 30.0;   // ความเร็วตอนค้นหา / วิ่งเข้าหา PX2
const float HOME_SLOW_MM   = 2;      // ความเร็วตอนแตะขอบ PX2 (ช้า = แม่น)
const float HOME_ACCEL_MM  = 200.0;  // ความเร่ง/ลดความเร็วตอน homing (mm/s²) — น้อยลง = นุ่มขึ้น
const float HOME_SLOW_ZONE_MM  = 1.0;  // ระยะที่วิ่งด้วยความเร็วช้าก่อนถึงขอบ PX2
const float HOME_EST_MARGIN_MM = 1.0;  // (กรณีเคย homed) ต้องอยู่ห่างขอบอย่างน้อยเท่านี้ถึงจะข้ามขั้นค้นหา
const float HOME_OFFSET_MM = 1.7;    // จุด 0 อยู่ห่างจากขอบ PX2 เท่านี้ (ทางบวก) — ใช้คำสั่ง O ช่วยหาค่าใหม่
const bool  HOME_FROM_PX1_SIDE = true;   // true = เข้าหา PX2 จากฝั่ง PX1 ทุกครั้ง
//   วิ่งเลยหลังเจอขอบตอนค้นหา ≈ v²/(2a) = 30²/(2×200) ≈ 2.3 mm  (ต้องมีที่ว่างก่อนถึง limit)


// ----- Limit -----
const float LIMIT_BACKOFF_MM = 1.0;  // ชน limit แล้วถอยออกเท่านี้

// ----- ยึดตำแหน่งตาม encoder -----
const bool  CLOSED_LOOP    = true;  // true = ชดเชยตำแหน่งตาม encoder หลังเคลื่อนที่เสร็จ
const long  POS_TOL_STEPS  = 1;     // ยอมให้คลาดจากเป้าได้ ±1 step (= 0.005 mm)
const int   CORR_MAX_TRIES = 3;     // ชดเชยได้สูงสุดกี่รอบต่อการเคลื่อนที่
const float CORR_MAX_MM    = 2.0;   // ต่างเกินนี้ไม่ชดเชยเอง (กันกรณีตั้ง ENC_SIGN / สเกลผิด)
const float CORR_SPEED_MM  = 2.0;   // ความเร็วตอนชดเชย (mm/s)

// ----- Position log -----
const float REPORT_EVERY_CM = 0.5;   // พิมพ์ log ทุกกี่ cm จาก home (เช่น 0.1, 1.0)

// ----- รอ encoder นิ่งหลังมอเตอร์หยุด -----
const unsigned long SETTLE_STABLE_MS  = 50;
const unsigned long SETTLE_TIMEOUT_MS = 500;

// ----- บันทึก flash ตอนหมุนด้วยมือ -----
const unsigned long IDLE_SAVE_MS = 1000;   // หมุนด้วยมือแล้วนิ่งนานเท่านี้ค่อยบันทึก


// ----- ขอบเขตการเคลื่อนที่ด้วยซอฟต์แวร์ (R2) -----
// คำสั่ง G / M / P ที่เป้าหมายเกินช่วงนี้จะถูกปฏิเสธ (อยู่ภายในตำแหน่งของ PX1 / PX3)
const float SOFT_LIMIT_MIN_MM = -80.0;
const float SOFT_LIMIT_MAX_MM = 80.0;

// ----- ตรวจจับสเต็ปหาย (R5) -----
// ระหว่างเคลื่อนที่ ถ้า |encoder - ตำแหน่งที่สั่ง| เกินค่านี้ → แจ้งเตือน หยุด และเข้า FAULT
const float STEP_LOSS_ALERT_MM = 0.5;
const unsigned long SERIAL_BAUD = 115200;
