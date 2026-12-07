#include "storage.h"
#include "config.h"
#include "runtime.h"
#include "position.h"

void saveState(bool force) {
  long raw = (long)encoder.getCount();
  long pos = stepper->getCurrentPosition();
  pendingSave = false;
  if (!force && raw == savedEnc && pos == savedPos && homed == savedHomed) return;
  prefs.putLong("enc", raw);
  prefs.putLong("pos", pos);
  prefs.putBool("homed", homed);
  savedEnc   = raw;
  savedPos   = pos;
  savedHomed = homed;
  Serial.printf("[SAVED] encoder = %ld count | stepper = %ld steps\n", raw * ENC_SIGN, pos);
}

void loadState() {
  if (!prefs.isKey("enc")) {
    Serial.println("[LOAD] ยังไม่มีค่าที่บันทึกไว้ → เริ่มที่ 0");
    return;
  }
  savedEnc   = prefs.getLong("enc", 0);
  savedPos   = prefs.getLong("pos", 0);
  savedHomed = prefs.getBool("homed", false);

  encoder.setCount(savedEnc);
  syncIfIdle();                    // ตำแหน่ง stepper ยึดตาม encoder
  homed     = savedHomed;
  lastCount = encCount();

  Serial.printf("[LOAD] encoder = %ld count | stepper = %ld steps | %s\n",
                savedEnc * ENC_SIGN, savedPos, savedHomed ? "homed" : "not homed");
  Serial.println("       ถ้าแกนถูกขยับตอนปิดเครื่อง ค่านี้จะไม่ตรง → สั่ง H ใหม่");
}

void printSaved() {
  if (!prefs.isKey("enc")) {
    Serial.println("[FLASH] ไม่มีค่าที่บันทึกไว้");
    return;
  }
  Serial.printf("[FLASH] encoder = %ld count | stepper = %ld steps | %s | speed = %.2f mm/s | accel = %.1f mm/s²\n",
                prefs.getLong("enc", 0) * ENC_SIGN,
                prefs.getLong("pos", 0),
                prefs.getBool("homed", false) ? "homed" : "not homed",
                prefs.getFloat("spd", speedMM),
                prefs.getFloat("acc", accelMM));
}

void clearSaved() {
  prefs.clear();
  savedEnc = 0; savedPos = 0; savedHomed = false;
  pendingSave = false;
  Serial.println("[FLASH] ลบค่าที่บันทึกไว้แล้ว (ค่าปัจจุบันใน RAM ยังอยู่)");
}

void storageInit() {
  // namespace ใหม่ — ขา encoder A/B สลับกับ Leadscrew_Final ค่าเดิมจึงใช้ไม่ได้
  prefs.begin("censtep", false);
  loadState();
  float v = prefs.getFloat("spd", speedMM);
  float a = prefs.getFloat("acc", accelMM);
  if (v > 0 && v <= MAX_SPEED_MM) speedMM = v;
  if (a > 0 && a <= MAX_ACCEL_MM) accelMM = a;
}
