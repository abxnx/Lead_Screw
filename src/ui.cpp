#include "ui.h"
#include "config.h"
#include "motion.h"
#include "encoder.h"
#include "sensors.h"
#include "state_machine.h"
#include <Arduino.h>

// ===================================================================
// ui.cpp
// ตัวแปลคำสั่ง Serial ตาม R6 (บังคับ 5 คำสั่ง): home, move, speed, stop, status
//
// แก้ไข: ทุกคำสั่งที่มีผลต่อการเคลื่อนที่ (home, move) ต้องเรียกผ่าน state_machine.cpp
// (stateMachineRequestHoming / stateMachineRequestMoveTo) เสมอ ห้ามเรียก motion.cpp ตรง ๆ
// เพื่อให้กติกา R7 ที่แก้ไว้ใน state_machine.cpp (ต้อง home ใหม่หลังเหตุฉุกเฉินทุกครั้ง) มีผล
// กับคำสั่งที่มาทาง Serial ด้วย ไม่ใช่แค่ตอนโดนปุ่ม STOP ฮาร์ดแวร์เท่านั้น
//
// หมายเหตุสถาปัตยกรรม: motionStartHoming()/motionMoveTo() เป็น blocking call (ตรงกับของจริง
// ที่ทดสอบฮาร์ดแวร์แล้ว — ดู motion.cpp) ดังนั้นคำสั่ง "stop" ที่พิมพ์เข้ามาทาง Serial จะมีผล
// "ก่อน" หรือ "หลัง" การเคลื่อนที่เท่านั้น แทรกกลางการเคลื่อนที่ไม่ได้ — ตัวที่หยุดกลางคันได้จริง
// คือปุ่มฮาร์ดแวร์ (GPIO9) ผ่าน interrupt ใน sensors.cpp เท่านั้น
// ===================================================================

static bool parseFloatStrict(const String &text, float &outValue) {
    // ตรวจว่า argument เป็นตัวเลขจริง ไม่ใช่ค่าว่างหรือข้อความมั่ว
    // (toFloat() ของ Arduino คืน 0.0 ทั้งกรณี "0" และกรณี parse ไม่ได้ ต้องกันเองตรงนี้)
    if (text.length() == 0) return false;
    bool hasDigit = false;
    for (size_t i = 0; i < text.length(); i++) {
        char c = text[i];
        if (isDigit(c)) hasDigit = true;
        else if (c != '.' && c != '-' && c != '+') return false;
    }
    if (!hasDigit) return false;
    outValue = text.toFloat();
    return true;
}

static void printHelp() {
    Serial.println(F("commands: home | move <mm> | speed <mm/s> | stop | status | sensors | help"));
}

void uiInit() {
    Serial.begin(SERIAL_BAUD);
}

void uiUpdate() {
    if (!Serial.available()) return;
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) return;

    // ต้องปล่อยปุ่ม STOP ก่อนเสมอถึงจะรับคำสั่งใหม่ได้ (ตรงกับของจริงที่ทดสอบผ่านแล้ว)
    if (!stateMachineCanAcceptNewCommand()) {
        Serial.println(F("ERR STOP button still pressed, release it first"));
        return;
    }

    if (line == "home") {
        if (stateMachineRequestHoming()) {
            Serial.println(F("OK homed"));
        } else {
            Serial.println(F("ERR homing failed, check sensors/wiring (state=FAULT)"));
        }

    } else if (line.startsWith("move ")) {
        float target;
        if (!parseFloatStrict(line.substring(5), target)) {
            Serial.println(F("ERR invalid argument, usage: move <mm>"));
            return;
        }
        if (getCurrentState() != SystemState::READY) {
            Serial.println(F("ERR not homed (or in FAULT), run 'home' first"));
            return;
        }
        if (stateMachineRequestMoveTo(target)) {
            Serial.print(F("OK move "));
            Serial.println(target);
        } else {
            Serial.println(F("ERR move interrupted (limit/E-stop), state=FAULT, run 'home' again"));
        }

    } else if (line.startsWith("speed ")) {
        float spd;
        if (!parseFloatStrict(line.substring(6), spd) || spd <= 0) {
            Serial.println(F("ERR invalid argument, usage: speed <mm/s> (must be > 0)"));
            return;
        }
        motionSetSpeed(spd);
        Serial.print(F("OK speed "));
        Serial.println(spd);

    } else if (line == "stop") {
        // "stop" ทาง Serial = หยุดเชิงซอฟต์แวร์ (ใช้ได้ก่อน/หลังการเคลื่อนที่เท่านั้น ดู comment ด้านบน)
        motionEmergencyStop();
        motionDisableDriver();          // ล้างสถานะ homed ตาม R7
        requestState(SystemState::FAULT);
        Serial.println(F("OK stopped (state=FAULT, run 'home' again)"));

    } else if (line == "status") {
        uiReportStatus();

    } else if (line == "sensors") {
        Serial.print(F("home="));
        Serial.print(sensorHomeTriggered());
        Serial.print(F(" left="));
        Serial.print(sensorLeftLimitTriggered());
        Serial.print(F(" right="));
        Serial.print(sensorRightLimitTriggered());
        Serial.print(F(" estop="));
        Serial.println(eStopTriggered());

    } else if (line == "help") {
        printHelp();

    } else {
        Serial.println(F("ERR unknown command, type 'help'"));
    }
}

void uiReportStatus() {
    Serial.print(F("state="));
    Serial.print(stateToString(getCurrentState()));
    Serial.print(F(" cmd_mm="));
    Serial.print(motionGetCommandedPositionMm());
    Serial.print(F(" enc_mm="));
    Serial.print(encoderGetPositionMm());
    Serial.print(F(" moving="));
    Serial.println(motionIsMoving());
}
