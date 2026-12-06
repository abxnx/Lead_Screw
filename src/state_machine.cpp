#include "state_machine.h"
#include "config.h"
#include "motion.h"
#include "sensors.h"
#include <math.h>

// =====================================================================
// state_machine.cpp
// อิงจากพฤติกรรมจริงใน arduino_code/Leadscrew_Final.ino:
//   - ปุ่ม STOP (E-stop) ต้อง "ปล่อย" ก่อนถึงจะรับคำสั่งใหม่ได้เสมอ
//   - Homing ที่โดน STOP ขัดจังหวะ จะทิ้งแกนไว้ในสถานะ "not homed" ต้องสั่ง home ใหม่
//
// **แก้ gap R7 ที่พบจากการ audit**: ของเดิม (โค้ดเดี่ยว) จะกลายเป็น "not homed" เฉพาะตอน
// homing เองโดน STOP เท่านั้น — แต่ถ้า STOP/ชน limit เกิดระหว่างการเคลื่อนที่ปกติ (M/P/<number>)
// ตัวแปร homed จะไม่ถูกล้าง ทำให้สั่งเคลื่อนที่ต่อได้ทั้งที่ตำแหน่งอาจไม่ตรงจริงแล้ว ไฟล์นี้
// บังคับให้ทุกการเคลื่อนที่ที่ไปไม่ถึงเป้าหมาย (ไม่ว่าจะระหว่าง HOMING หรือ MOVING) ต้องเข้า FAULT
// และ "ล้างสถานะ homed" เสมอ ตามข้อกำหนด R7 ("หยุดฉุกเฉินต้อง home ใหม่ก่อนทำงานต่อ") ให้ครบถ้วน
// =====================================================================

static SystemState currentState = SystemState::IDLE;

static void setState(SystemState next) { currentState = next; }

const char* stateToString(SystemState state) {
    switch (state) {
        case SystemState::IDLE:   return "IDLE";
        case SystemState::HOMING: return "HOMING";
        case SystemState::READY:  return "READY";
        case SystemState::MOVING: return "MOVING";
        case SystemState::FAULT:  return "FAULT";
    }
    return "UNKNOWN";
}

SystemState getCurrentState() { return currentState; }

void requestState(SystemState next) {
    // ห้ามออกจาก FAULT ไปไหนนอกจาก HOMING และต้องปล่อยปุ่ม STOP แล้วเท่านั้น (R7)
    if (currentState == SystemState::FAULT) {
        if (next == SystemState::HOMING && !eStopPressedNow()) {
            setState(SystemState::HOMING);
        }
        return; // คำขออื่น ๆ ขณะ FAULT ถูกเพิกเฉยทั้งหมด
    }

    // ห้ามเข้า MOVING ถ้ายังไม่เคย home สำเร็จ (ต้องผ่าน READY ก่อนเสมอ ตาม R1/R3)
    if (next == SystemState::MOVING && !motionIsHomed()) {
        return;
    }

    setState(next);
}

void stateMachineUpdate() {
    // E-stop ถูกเช็คที่ main.cpp ก่อนเรียกไฟล์นี้ทุกรอบ loop() อยู่แล้ว
    // ฟังก์ชันนี้เก็บไว้ให้ตรง interface เดิม เผื่อมี transition ที่ไม่ผูกกับ action ในอนาคต
}

bool stateMachineCanAcceptNewCommand() {
    if (eStopPressedNow()) return false; // ต้องปล่อยปุ่มก่อนเสมอ (ตรงกับของจริง)

    // ปล่อยปุ่มแล้ว แต่ latch จากครั้งก่อนยังค้างอยู่ (และไม่ใช่ FAULT ที่เพิ่งเกิดเดี๋ยวนี้) → เคลียร์ได้
    if (eStopTriggered()) {
        eStopClearLatch();
    }
    return true;
}

bool stateMachineRequestHoming() {
    if (!stateMachineCanAcceptNewCommand()) return false;

    requestState(SystemState::HOMING);
    if (getCurrentState() != SystemState::HOMING) return false; // ถูกปฏิเสธ (ไม่ควรเกิดถ้าเช็คด้านบนผ่าน)

    motionStartHoming(); // blocking — รอจนจบขั้นตอน homing ทั้งหมด (ดู motion.cpp)

    if (eStopTriggered() || !motionIsHomed()) {
        setState(SystemState::FAULT);
        return false;
    }
    setState(SystemState::READY);
    return true;
}

bool stateMachineRequestMoveTo(float targetMm) {
    if (!stateMachineCanAcceptNewCommand()) return false;
    if (currentState != SystemState::READY) return false; // ต้อง home แล้วอยู่ READY ก่อนเท่านั้น

    // คำนวณเป้าหมายหลัง clamp ด้วยกฎเดียวกับใน motion.cpp เพื่อเทียบว่าไปถึงจริงหรือไม่
    float clampedTarget = targetMm;
    if (clampedTarget < SOFT_LIMIT_MIN_MM) clampedTarget = SOFT_LIMIT_MIN_MM;
    if (clampedTarget > SOFT_LIMIT_MAX_MM) clampedTarget = SOFT_LIMIT_MAX_MM;

    requestState(SystemState::MOVING);
    if (getCurrentState() != SystemState::MOVING) return false;

    motionMoveTo(targetMm); // blocking — รอจนจบการเคลื่อนที่

    bool reachedTarget = fabsf(motionGetCommandedPositionMm() - clampedTarget) < 0.01f;

    if (eStopTriggered() || !reachedTarget) {
        // ไปไม่ถึงเป้าหมาย (โดน E-stop หรือชน limit ระหว่างทาง) → บังคับ re-home ตาม R7
        motionDisableDriver(); // ล้างสถานะ homed ใน motion.cpp
        setState(SystemState::FAULT);
        return false;
    }

    setState(SystemState::READY);
    return true;
}
