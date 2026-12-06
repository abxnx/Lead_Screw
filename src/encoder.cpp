#include "encoder.h"
#include "config.h"
#include <Arduino.h>

// =====================================================================
// encoder.cpp
// พอร์ตจาก arduino_code/Leadscrew_Final.ino (ทดสอบฮาร์ดแวร์จริงแล้ว)
//
// หมายเหตุ: ใช้วิธี interrupt-driven quadrature state-table decode (x4) แทน
// ESP32 PCNT (hardware pulse counter) ที่ encoder.h ร่างไว้ตอนแรก เพราะของจริง
// ที่ทดสอบผ่านบนฮาร์ดแวร์ใช้วิธีนี้ ไม่ใช่ PCNT — ถ้าจะเปลี่ยนไปใช้ PCNT จริงต้อง
// ทดสอบความแม่นยำซ้ำบนฮาร์ดแวร์ก่อน (ให้บันทึกเหตุผลนี้ไว้ในคำตอบข้อ 6 ของ Design Review)
// =====================================================================

#if defined(ESP32)
  #define ISR_ATTR IRAM_ATTR
  #define ENC_TABLE_ATTR DRAM_ATTR
#else
  #define ISR_ATTR
  #define ENC_TABLE_ATTR
#endif

// ตาราง quadrature decode: index = (prevA prevB currA currB), value = -1/0/+1
ENC_TABLE_ATTR static const int8_t QUAD_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static volatile uint8_t encState = 0;
static volatile long    counter  = 0;

// ยืนยันแล้วจากของจริง: stepper หมุนบวก → encoder นับบวกตรงกัน (ไม่ต้องกลับเครื่องหมาย)
static const int ENC_SIGN = 1;

static void ISR_ATTR decodeQuad() {
    uint8_t ab = (digitalRead(PIN_ENCODER_A) << 1) | digitalRead(PIN_ENCODER_B);
    encState = ((encState << 2) | ab) & 0x0F;
    counter += QUAD_TABLE[encState];
}
static void ISR_ATTR onEncoderA() { decodeQuad(); }
static void ISR_ATTR onEncoderB() { decodeQuad(); }

static long getCounterRaw() {
    noInterrupts();
    long val = counter;
    interrupts();
    return val;
}

static void setCounterRaw(long val) {
    noInterrupts();
    counter = val;
    interrupts();
}

void encoderInit() {
    pinMode(PIN_ENCODER_A, INPUT_PULLUP);
    pinMode(PIN_ENCODER_B, INPUT_PULLUP);
    encState = (digitalRead(PIN_ENCODER_A) << 1) | digitalRead(PIN_ENCODER_B);
    attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), onEncoderA, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_B), onEncoderB, CHANGE);
}

long encoderGetRawCounts() {
    return getCounterRaw() * ENC_SIGN;
}

float encoderGetPositionMm() {
    return (float)encoderGetRawCounts() / (float)COUNTS_PER_MM;
}

void encoderResetZero() {
    setCounterRaw(0);
}

bool encoderDetectStepLoss(float commandedMm, float thresholdMm) {
    float actual = encoderGetPositionMm();
    float diff = actual - commandedMm;
    if (diff < 0) diff = -diff;
    return diff > thresholdMm;
}
