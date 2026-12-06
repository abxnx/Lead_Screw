#include "sensors.h"
#include "config.h"
#include <Arduino.h>

// =====================================================================
// sensors.cpp
// พอร์ตจาก arduino_code/Leadscrew_Final.ino (ไฟล์ที่ผ่านการทดสอบฮาร์ดแวร์จริงแล้ว)
// คงพฤติกรรม/จังหวะเดิมทุกจุด — ดูต้นฉบับที่ onStopButton() / isActive() / stopPressedNow()
// =====================================================================

#if defined(ESP32)
  #define ISR_ATTR IRAM_ATTR
#else
  #define ISR_ATTR
#endif

// ยืนยันแล้วจากของจริง: PX1/PX2/PX3 (SN04-N ผ่าน DST-1R4P-N) เป็น active-high
// เจอโลหะ/ทริกเกอร์ = HIGH, ไม่เจอ = LOW — อ่านตรงทุกรอบ ไม่ใส่ debounce ซอฟต์แวร์
// (ของจริงที่ทดสอบผ่าน M2 ไม่มี debounce ตรงนี้ ใส่เพิ่มจะทำให้จังหวะ homing ต่างจากที่ทดสอบจริง)
static const int LIMIT_ACTIVE_LEVEL = HIGH;

// ปุ่ม STOP ต่อแบบ NC (Normally Closed): ขาหนึ่ง -> GPIO9 (PIN_ESTOP), อีกขา -> GND, ใช้ internal pull-up
// ปกติ (ไม่กด) วงจรต่อกันอยู่ -> อ่านได้ LOW; กดแล้ววงจรขาด -> pull-up ดึงขึ้น -> อ่านได้ HIGH
static const bool STOP_SWITCH_NC = true;

// ---------- STOP button: latch ผ่าน interrupt เพื่อหยุดพัลส์ภายใน ~1ms ไม่ต้องรอ loop ----------
static volatile bool stopLatched = false;

static bool rawStopPressed() {
    return digitalRead(PIN_ESTOP) == (STOP_SWITCH_NC ? HIGH : LOW);
}

static void ISR_ATTR onStopButton() {
    stopLatched = true;        // บอกทุก motion loop ให้หยุดทันที
    digitalWrite(PIN_PUL, LOW); // ตัดพัลส์ภายใน interrupt เลย ไม่รอรอบ loop ถัดไป
}

void sensorsInit() {
    pinMode(PIN_SENSOR_LEFT, INPUT);
    pinMode(PIN_SENSOR_HOME, INPUT);
    pinMode(PIN_SENSOR_RIGHT, INPUT);

    pinMode(PIN_ESTOP, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_ESTOP), onStopButton,
                     STOP_SWITCH_NC ? RISING : FALLING);

    // ถ้าตอนเปิดเครื่องปุ่มถูกกดค้างอยู่แล้ว (หรือสวิตช์ NC ค้างเปิด/สายหลุด) ให้ latch ไว้ก่อนเลย
    if (rawStopPressed()) stopLatched = true;
}

void sensorsUpdate() {
    // ไม่มีการ polling เพิ่มเติม: เซนเซอร์ลิมิตอ่านตรง (digitalRead) ทุกครั้งที่ถูกเรียกใช้งาน
    // และปุ่ม STOP ใช้ interrupt latch อยู่แล้ว — เก็บฟังก์ชันนี้ไว้เผื่อขยายในอนาคต
}

bool sensorHomeTriggered() {
    return digitalRead(PIN_SENSOR_HOME) == LIMIT_ACTIVE_LEVEL;
}

bool sensorLeftLimitTriggered() {
    return digitalRead(PIN_SENSOR_LEFT) == LIMIT_ACTIVE_LEVEL;
}

bool sensorRightLimitTriggered() {
    return digitalRead(PIN_SENSOR_RIGHT) == LIMIT_ACTIVE_LEVEL;
}

bool eStopPressedNow() {
    return rawStopPressed();
}

bool eStopTriggered() {
    return stopLatched;
}

void eStopClearLatch() {
    stopLatched = false;
}
