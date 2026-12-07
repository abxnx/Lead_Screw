#include "motion.h"
#include "config.h"
#include "sensors.h"
#include "encoder.h"
#include <Arduino.h>
#include <math.h>

// =====================================================================
// motion.cpp
// พอร์ตจาก arduino_code/Leadscrew_Final.ino (ทดสอบฮาร์ดแวร์จริงแล้ว บน M2)
//
// หมายเหตุสถาปัตยกรรมสำคัญ: ของจริงที่ทดสอบผ่านใช้ "blocking loop" ระหว่างเคลื่อนที่
// (ฟังก์ชันจะรอจนเคลื่อนที่เสร็จทั้งก้อนก่อนคืนค่า) ไม่ใช่ non-blocking ramp ที่เดินทีละ
// step ผ่าน motionUpdate() ตามที่ motion.h ร่างไว้ตอนแรก เพื่อคงจังหวะ/พฤติกรรมที่ทดสอบ
// บนฮาร์ดแวร์จริงแล้วไว้เป๊ะ (ตามที่ตกลงกันไว้ว่าห้ามเปลี่ยน timing โดยไม่ทดสอบซ้ำ)
// ดังนั้น motionUpdate() ในไฟล์นี้แทบไม่ต้องทำอะไร (ดู comment ที่ตัวฟังก์ชัน)
// ถ้าในอนาคตอยากได้ non-blocking จริง (เช่นให้รับคำสั่ง Serial ระหว่างเคลื่อนที่ได้) ต้อง
// ออกแบบ/ทดสอบใหม่บนฮาร์ดแวร์จริงก่อน ไม่ใช่แก้เฉย ๆ ในนี้
// =====================================================================

static const int  STEP_HALF_US   = 250;    // ความเร็ว homing ปกติ (~1000 steps/s)
static const int  SLOW_HALF_US   = 2000;   // ความเร็ว homing ช้าตอนเข้าหา PX2 รอบสุดท้าย
static const int  PULSE_HIGH_US  = 5;      // ความกว้างพัลส์ตอนเคลื่อนที่แบบ ramp (TB6600 ต้องการ >= 2.5us)
static const long  BACKOFF_STEPS = 200;
static const long  MAX_TRAVEL    = 300000; // กันวิ่งไม่หยุดถ้า sensor เสีย

// ทิศเข้าหา PX2 รอบสุดท้ายตอน homing (ให้เข้าทางเดียวกันทุกครั้ง จุด 0 จะตรงเดิม)
static const bool HOME_APPROACH_POSITIVE = true;

// ค่าที่ปรับจากของจริง (ดู docs/05_calibration.md) — ระยะหลัง PX2 ติดก่อนตั้งเป็น 0
static const long HOME_OFFSET_STEPS = 372;

static const float START_SPEED_MM = 0.5f;   // ความเร็วก้าวแรกของทางลาด (mm/s)

// ขา ENA ของ TB6600 (ยืนยันจริงแล้วว่าต่อที่ PIN_ENA = GPIO14 — ดู config.h)
// ENA- ต่อลง GND, ENA+ เข้า GPIO14 → ตาม arduino_code/Final_stepper_encoder.ino: LOW = Enable
static const bool ENA_ACTIVE_LOW = true;

static long  position    = 0;      // ตำแหน่ง stepper ปัจจุบัน (steps), 0 = home
static bool  homedFlag   = false;
static bool  movingFlag  = false;
static float speedMmS    = DEFAULT_SPEED_MM_S;
static float accelMmS2   = DEFAULT_ACCEL_MM_S2;

enum StopReason { M_DONE, M_HIT_SENSOR, M_HIT_LIMIT, M_STOPPED };
typedef bool (*SensorFn)();

static void setDir(bool positive) {
    digitalWrite(PIN_DIR, positive ? HIGH : LOW);
    delayMicroseconds(10); // TB6600: DIR ต้องตั้งก่อน PUL ล่วงหน้า > 5 µs
}

// พัลส์แบบความเร็วคงที่ (ใช้ตอน homing เท่านั้น) — คืน false ถ้า E-stop ทำงานอยู่
static bool pulseFixed(int halfUs) {
    if (eStopTriggered()) return false;
    digitalWrite(PIN_PUL, HIGH);
    delayMicroseconds(halfUs);
    digitalWrite(PIN_PUL, LOW);
    delayMicroseconds(halfUs);
    return true;
}

// พัลส์แบบความกว้างคงที่ (ใช้ตอนเคลื่อนที่แบบ ramp — จังหวะคุมด้วย tNext ข้างนอกแล้ว)
static bool stepPulse() {
    if (eStopTriggered()) return false;
    digitalWrite(PIN_PUL, HIGH);
    delayMicroseconds(PULSE_HIGH_US);
    digitalWrite(PIN_PUL, LOW);
    return true;
}

static bool limitHit(bool positive) {
    return positive ? sensorRightLimitTriggered() : sensorLeftLimitTriggered();
}

// หมุนไปทิศ positive จนกว่า sensorFn() จะได้ค่า wantActive, หยุดก่อนถ้าชน limit ฝั่งที่วิ่งไป
// หรือ E-stop ทำงาน หรือครบ maxSteps (ใช้เฉพาะตอน homing)
static StopReason moveUntil(bool positive, SensorFn sensorFn, bool wantActive,
                             long maxSteps, int halfUs) {
    setDir(positive);
    for (long i = 0; i < maxSteps; i++) {
        if (eStopTriggered())            return M_STOPPED;
        if (sensorFn() == wantActive)    return M_HIT_SENSOR;
        if (limitHit(positive))          return M_HIT_LIMIT;
        if (!pulseFixed(halfUs))         return M_STOPPED;
        position += positive ? 1 : -1;
        if (i % 1000 == 999) delay(1);   // กัน watchdog ของ ESP32-S2
    }
    return (sensorFn() == wantActive) ? M_HIT_SENSOR : M_DONE;
}

// เคลื่อนที่ตามจำนวน step (บวก/ลบ) ด้วยทางลาดเร่ง/ลด (trapezoidal ramp)
// ถ้าชน limit ฝั่งที่วิ่งไปจะถอยออก BACKOFF_STEPS แล้วหยุด (เข้าสถานะ FAULT ให้ state_machine ดูต่อ)
static void moveStepsRelative(long steps) {
    bool positive = steps > 0;
    long n = labs(steps);
    if (n == 0) return;
    setDir(positive);

    const float vMax = speedMmS * STEPS_PER_MM;               // steps/s
    const float acc2 = 2.0f * accelMmS2 * STEPS_PER_MM;       // 2a ในหน่วย steps/s^2
    float v0 = START_SPEED_MM * STEPS_PER_MM;
    if (v0 > vMax) v0 = vMax;
    const float v0sq = v0 * v0;

    unsigned long tNext     = micros();  // เวลาที่ step ถัดไปควรเกิด
    unsigned long lastYield = millis();

    for (long i = 0; i < n; i++) {
        if (eStopTriggered()) return;

        if (limitHit(positive)) {
            // ชน limit ระหว่างทาง → ถอยออก BACKOFF_STEPS แล้วหยุด (FAULT)
            setDir(!positive);
            for (long j = 0; j < BACKOFF_STEPS; j++) {
                if (!pulseFixed(STEP_HALF_US)) return;
                position += positive ? -1 : 1;
            }
            return;
        }

        // ความเร็วของ step นี้ = ค่าต่ำสุดจาก 3 ทาง: ไต่ขึ้นจากจุดเริ่ม, ไต่ลงก่อนถึงปลาย, ความเร็วสูงสุด
        float vUp   = sqrtf(v0sq + acc2 * (float)i);
        float vDown = sqrtf(v0sq + acc2 * (float)(n - 1 - i));
        float v = vMax;
        if (vUp   < v) v = vUp;
        if (vDown < v) v = vDown;
        unsigned long period = (unsigned long)(1000000.0f / v); // µs ระหว่าง step

        while ((long)(micros() - tNext) < 0) { } // รอจนถึงเวลา step นี้
        tNext += period;

        if (!stepPulse()) return;
        position += positive ? 1 : -1;

        // ให้ idle task ทำงานประมาณวินาทีละครั้ง (ESP32-S2 watchdog) โดยไม่เสียจังหวะ
        if (millis() - lastYield >= 1000) {
            delay(1);
            tNext = micros();
            lastYield = millis();
        }
    }
}

void motionInit() {
    pinMode(PIN_PUL, OUTPUT);
    pinMode(PIN_DIR, OUTPUT);
    digitalWrite(PIN_PUL, LOW);

    pinMode(PIN_ENA, OUTPUT);
    motionEnableDriver(); // enable ตั้งแต่เปิดเครื่อง (ตรงกับ ENABLE_ON_BOOT=true ของ Final_stepper_encoder.ino)
}

bool motionIsHomed() { return homedFlag; }

void motionStartHoming() {
    motionEnableDriver(); // เผื่อเคยโดน motionDisableDriver() จาก FAULT ครั้งก่อน ต้อง Enable ก่อนขยับ
    movingFlag = true;
    homedFlag  = false;
    const bool toward = HOME_APPROACH_POSITIVE;
    StopReason r;

    // 1) พาไปอยู่ฝั่ง "ก่อนถึง" PX2 (ฝั่งตรงข้ามกับทิศเข้าหา)
    if (sensorHomeTriggered()) {
        r = moveUntil(!toward, sensorHomeTriggered, false, MAX_TRAVEL, STEP_HALF_US);
        if (r != M_HIT_SENSOR) { movingFlag = false; return; }
    } else {
        r = moveUntil(!toward, sensorHomeTriggered, true, MAX_TRAVEL, STEP_HALF_US);
        if (r == M_STOPPED) { movingFlag = false; return; }
        if (r == M_HIT_SENSOR) {
            r = moveUntil(!toward, sensorHomeTriggered, false, MAX_TRAVEL, STEP_HALF_US);
            if (r != M_HIT_SENSOR) { movingFlag = false; return; }
        } else if (r == M_DONE) {
            movingFlag = false; return; // ไม่เจอ PX2 หรือ limit เลย — เช็ค sensor/สาย
        }
        // r == M_HIT_LIMIT → ชน limit ฝั่งถอย แปลว่า PX2 อยู่ข้างหน้า อยู่ถูกฝั่งแล้ว
    }

    // 2) วิ่งเร็วเข้าหา PX2
    r = moveUntil(toward, sensorHomeTriggered, true, MAX_TRAVEL, STEP_HALF_US);
    if (r != M_HIT_SENSOR) { movingFlag = false; return; }

    // 3) ถอยออกจน PX2 ดับ แล้วถอยเพิ่มอีก BACKOFF_STEPS
    r = moveUntil(!toward, sensorHomeTriggered, false, MAX_TRAVEL, STEP_HALF_US);
    if (r != M_HIT_SENSOR) { movingFlag = false; return; }
    if (moveUntil(!toward, sensorHomeTriggered, true, BACKOFF_STEPS, STEP_HALF_US) == M_STOPPED) {
        movingFlag = false; return;
    }

    // 4) เข้าหาช้า ๆ เพื่อให้จุด 0 แม่นและตรงเดิมทุกครั้ง
    r = moveUntil(toward, sensorHomeTriggered, true, BACKOFF_STEPS * 3, SLOW_HALF_US);
    if (r != M_HIT_SENSOR) { movingFlag = false; return; }

    // 4.1) ขยับจากจุดที่ PX2 ติด ไปยังจุด 0 จริง (HOME_OFFSET_STEPS)
    if (HOME_OFFSET_STEPS != 0) {
        bool dir = (HOME_OFFSET_STEPS > 0) ? toward : !toward;
        setDir(dir);
        for (long i = 0; i < labs(HOME_OFFSET_STEPS); i++) {
            if (eStopTriggered()) { movingFlag = false; return; }
            if (limitHit(dir))     { movingFlag = false; return; }
            if (!pulseFixed(SLOW_HALF_US)) { movingFlag = false; return; }
        }
    }

    // 5) ตั้งจุด 0 ทั้ง stepper และ encoder
    position  = 0;
    encoderResetZero();
    homedFlag = true;
    movingFlag = false;
}

void motionSetSpeed(float speedMmSIn) {
    if (speedMmSIn < 0.1f) speedMmSIn = 0.1f;
    if (speedMmSIn > 30.0f) speedMmSIn = 30.0f; // MAX_SPEED_MM ของจริง
    speedMmS = speedMmSIn;
}

void motionMoveTo(float targetMm) {
    // กันไม่ให้สั่งเคลื่อนที่เกินขอบเขตที่ตั้งไว้ใน config.h (R2: travel bounds)
    if (targetMm < SOFT_LIMIT_MIN_MM) targetMm = SOFT_LIMIT_MIN_MM;
    if (targetMm > SOFT_LIMIT_MAX_MM) targetMm = SOFT_LIMIT_MAX_MM;

    long targetSteps = lround(targetMm * STEPS_PER_MM);
    long deltaSteps  = targetSteps - position;

    movingFlag = true;
    moveStepsRelative(deltaSteps);
    movingFlag = false;
}

void motionEmergencyStop() {
    // ปกติพัลส์จะถูกตัดไปแล้วภายใน interrupt ของปุ่ม STOP (ดู sensors.cpp)
    // ฟังก์ชันนี้ไว้เผื่อ state_machine สั่งหยุดจากเหตุผลอื่น (เช่น soft-limit fault)
    digitalWrite(PIN_PUL, LOW);
    movingFlag = false;
}

void motionDisableDriver() {
    // ตัดไฟ driver จริงทาง ENA (ปล่อยแกนอิสระ) + ล้างสถานะ homed เพื่อบังคับให้ home ใหม่ก่อน
    // เคลื่อนที่ต่อ ตาม R7
    digitalWrite(PIN_ENA, ENA_ACTIVE_LOW ? HIGH : LOW); // HIGH (เมื่อ ACTIVE_LOW) = Disable
    homedFlag = false;
}

void motionEnableDriver() {
    digitalWrite(PIN_ENA, ENA_ACTIVE_LOW ? LOW : HIGH); // LOW (เมื่อ ACTIVE_LOW) = Enable
}

void motionUpdate() {
    // เคลื่อนที่ทั้งหมดในไฟล์นี้เป็นแบบ blocking (ตรงกับของจริงที่ทดสอบผ่านบนฮาร์ดแวร์แล้ว)
    // จึงไม่มีทางลาดที่ต้องเดินต่อทีละ step ใน loop() — เก็บฟังก์ชันนี้ไว้ให้ตรง interface เดิม
}

bool motionIsMoving() { return movingFlag; }

float motionGetCommandedPositionMm() {
    return (float)position / STEPS_PER_MM;
}
