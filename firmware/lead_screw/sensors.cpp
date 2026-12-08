#include "sensors.h"
#include "config.h"
#include "runtime.h"
#include "soc/gpio_reg.h"    // เขียนขา ENA ตรงจาก register ใน interrupt ของปุ่ม STOP

bool isOn(int pin) {
  return digitalRead(pin) == SENSOR_ON;
}

bool limitAhead(bool positive) {
  return positive ? isOn(PIN_PX3) : isOn(PIN_PX1);
}

void IRAM_ATTR triggerEmergencyStop() {
  stopRequested = true;            // บอกทุก loop ให้หยุด (สั่ง forceStop นอก interrupt)
  // ตัดไฟเข้า stepper ทันที: ตั้งขา ENA เป็นระดับ "Disable"
  // (เขียน register ตรง ๆ เพื่อให้ปลอดภัยแม้ interrupt เกิดตอนกำลังเขียน flash)
  if (ENA_ACTIVE_LOW) REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << PIN_ENA);   // HIGH = Disable
  else                REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_ENA);   // LOW  = Disable
}

void IRAM_ATTR onStopButton() {
  stopFromRadio = false;
  triggerEmergencyStop();
}

bool stopPressedNow() {
  if (!USE_STOP_BTN) return false;
  return digitalRead(PIN_STOP) == (STOP_SWITCH_NC ? HIGH : LOW);
}

void sensorsInit() {
  pinMode(PIN_PX1, INPUT);
  pinMode(PIN_PX2, INPUT);
  pinMode(PIN_PX3, INPUT);

  if (USE_STOP_BTN) {
    pinMode(PIN_STOP, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_STOP), onStopButton, STOP_SWITCH_NC ? RISING : FALLING);
    if (stopPressedNow()) stopRequested = true;   // กดค้าง/สายขาดตั้งแต่เปิดเครื่อง
  }
}
