#include "state_machine.h"
#include "runtime.h"
#include "storage.h"

static SystemState currentState = SystemState::IDLE;

void stateInit() {
  currentState = homed ? SystemState::READY : SystemState::IDLE;
}

SystemState getState() { return currentState; }

void setState(SystemState next) {
  // ออกจาก FAULT ได้ทางเดียวคือเข้า HOMING (คำสั่ง H)
  if (currentState == SystemState::FAULT && next != SystemState::HOMING) return;
  currentState = next;
}

const char* stateName(SystemState s) {
  switch (s) {
    case SystemState::IDLE:   return "IDLE";
    case SystemState::HOMING: return "HOMING";
    case SystemState::READY:  return "READY";
    case SystemState::MOVING: return "MOVING";
    case SystemState::FAULT:  return "FAULT";
  }
  return "UNKNOWN";
}

void enterFault(const char* reason) {
  homed = false;
  if (currentState != SystemState::FAULT) {
    currentState = SystemState::FAULT;
    Serial.printf("[FAULT] %s → ล้างสถานะ homed ต้องสั่ง H ใหม่ก่อนเคลื่อนที่\n", reason);
  }
  saveState(false);
}
