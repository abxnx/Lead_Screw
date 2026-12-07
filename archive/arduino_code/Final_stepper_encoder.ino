/*
  ================================================================
   Lead screw controller  —  ESP32-S2 + TB6600 + Encoder HN3806-600N
   โค้ดหลัก: Cen_stepper_encoder  +  คำสั่งเพิ่มจาก Leadscrew_Final
  ================================================================

  Library ที่ต้องติดตั้ง (Arduino IDE → Library Manager):
    1. FastAccelStepper   (by gin66)        — สร้าง pulse ด้วยฮาร์ดแวร์ + ทางลาดเร่ง/ลด
    2. ESP32Encoder       (by Kevin Harrington) — นับ encoder ด้วยฮาร์ดแวร์ PCNT
    (Preferences มากับ ESP32 core อยู่แล้ว ไม่ต้องติดตั้ง)

  Serial Monitor: 115200 baud, line ending = "Newline"

  ---------------- คำสั่ง ----------------
    G 25      ไปที่ตำแหน่ง 25 mm (นับจากจุด 0)
    M -5      เลื่อนจากตำแหน่งปัจจุบัน -5 mm
    P 200     เลื่อนตามจำนวน step ดิบ เช่น P200 หรือ P-200
    V 10      ตั้งความเร็ว 10 mm/s   (V เปล่า = แสดงค่า)  บันทึกลง flash
    A 50      ตั้งความเร่ง 50 mm/s²  (A เปล่า = แสดงค่า)  บันทึกลง flash
    H         Homing → เลื่อนไปจน PX2 ON แล้วตั้งเป็น 0
    X         หยุด (ค่อย ๆ ลดความเร็วตามทางลาด)
    Z         ตั้งตำแหน่งปัจจุบันเป็น 0 (stepper + encoder)
    S         แสดงสถานะ
    L         เปิด/ปิด log ทุก 0.5 cm  (ปิด = แสดงตำแหน่งทุก 200 ms แบบเดิม)
    O         คาลิเบรตจุด 0: หลัง H ขยับไปจุด 0 จริงด้วย P/M แล้วส่ง O → บอกค่า HOME_OFFSET_MM ใหม่
    W         บันทึกค่า encoder + ตำแหน่ง stepper ลง flash ทันที
    R         แสดงค่าที่บันทึกไว้ใน flash
    C         ลบค่าที่บันทึกไว้ใน flash
    T         ทดสอบ: หมุน +1 รอบมอเตอร์ แล้ว −1 รอบ เทียบ count ที่ได้กับที่ควรได้
    N         สลับ Enable / Disable มอเตอร์ (ENA ขา 14)  Disable = มอเตอร์ปล่อยฟรี หมุนด้วยมือได้
              ระหว่าง Disable จะไม่รับคำสั่งเคลื่อนที่ (G, M, cm, P, H, T)

  Position log (L เปิด): ระหว่างเคลื่อนที่ พิมพ์ 1 บรรทัดทุกครั้งที่ผ่านจุด 0.5 cm จาก home
  + บรรทัด [เริ่ม] และ [จุดสุดท้าย]:
    ตำแหน่ง : _ cm || pos_step : _ | expected_step : _ | err_step : _  ||  pos_count : _ || expected_count : _ ||  err_count : _
  หมุนแกนด้วยมือ (ไม่ได้สั่ง stepper) จะพิมพ์บรรทัดแบบเดียวกันทุก 100 ms เมื่อค่าเปลี่ยน

  ปุ่ม STOP (GPIO 9 → ปุ่ม → GND): หยุดทุกการเคลื่อนที่ / homing / test ทันที
  และ Disable มอเตอร์ (ENA) → ตัดไฟเข้า stepper ทันทีตั้งแต่ใน interrupt
  ระหว่างที่ยังกดค้าง จะไม่รับคำสั่งใหม่ ปล่อยปุ่มก่อน แล้วสั่ง N เพื่อ Enable มอเตอร์กลับ
  Homing ที่ถูก STOP ขัด → สถานะเป็น "ยังไม่ homed" ต้อง H ใหม่

  Homing (กลับทิศครั้งเดียว):
    1) วิ่งเร็วออกจาก PX2 (ทิศถอย) จนข้าม PX2 → จำตำแหน่ง "ขอบ" ที่ PX2 ดับ แล้วค่อย ๆ ลดความเร็ว
    2) กลับทิศ (ครั้งเดียว) วิ่งเร็วเข้าหาขอบ → ลดเป็นความเร็วช้าก่อนถึงขอบ HOME_SLOW_ZONE_MM
    3) PX2 ติด → จำค่า encoder ตรงนั้น แล้ววิ่งต่อทิศเดิมไปจุด 0 (= ขอบ + HOME_OFFSET_MM) แล้วหยุดนุ่ม ๆ
    ถ้าเคย homed แล้วและรู้ว่าอยู่ฝั่งก่อนถึง PX2 → ข้ามขั้น 1 (ไม่กลับทิศเลย)
  (ถ้ายังไม่ได้ต่อปุ่ม ให้ตั้ง USE_STOP_BTN = false)

  ตำแหน่งยึดตาม encoder เป็นหลัก:
    - encoder นับตลอดเวลาที่บอร์ดมีไฟ แม้มอเตอร์ Disable หรือถูกหมุนด้วยมือ
    - ทุกครั้งที่มอเตอร์หยุดนิ่ง ตำแหน่ง stepper จะถูกตั้งให้ตรงกับ encoder (ซิงค์)
      → Disable, หมุนด้วยมือ, Enable ใหม่ แล้วสั่ง G/M/P ได้แม่นเหมือนเดิม ไม่ต้อง H ใหม่
    - หลังเคลื่อนที่เสร็จ ถ้า encoder ยังห่างเป้าเกิน POS_TOL_STEPS จะขยับชดเชยช้า ๆ ให้ถึงเป้า
      (แก้กรณี step หลุดด้วย)  ต่างเกิน CORR_MAX_MM จะไม่แก้เอง แค่เตือน
    - ถ้าปิดไฟเลี้ยงบอร์ด encoder นับไม่ได้ → หมุนแกนตอนปิดเครื่องแล้วต้อง H ใหม่

  การเก็บค่าลง flash (Preferences):
    - บันทึกอัตโนมัติหลังหมุนเสร็จ, หลัง Homing, หลัง Z และเมื่อหมุนด้วยมือแล้วนิ่ง 1 วินาที
    - เปิดเครื่องใหม่จะโหลดค่าเดิมกลับมาเอง (ถ้าแกนถูกขยับตอนปิดเครื่อง ให้ H ใหม่)

  ลำดับ sensor บนแกน:   PX1 (ฝั่งลบ) ---- PX2 (home) ---- PX3 (ฝั่งบวก)
*/

#include <FastAccelStepper.h>
#include <ESP32Encoder.h>
#include <Preferences.h>
#include "soc/gpio_reg.h"    // เขียนขา ENA ตรงจาก register ใน interrupt ของปุ่ม STOP


// ================================================================
//  1) ตั้งค่าฮาร์ดแวร์  (แก้ตรงนี้ให้ตรงกับของจริง)
// ================================================================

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
float speedMM = 30.0;              // ความเร็วเริ่มต้น (ถ้ามีค่าใน flash จะใช้ค่านั้นแทน)
float accelMM = 50.0;              // ความเร่งเริ่มต้น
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


// ================================================================
//  2) ตัวแปรของโปรแกรม
// ================================================================

FastAccelStepperEngine engine;
FastAccelStepper *stepper = nullptr;
ESP32Encoder encoder;
Preferences prefs;

bool motorEnabled = false;         // สถานะขา ENA
bool homed  = false;
bool movingPositive = true;        // ทิศที่กำลังวิ่ง (ใช้เช็ค limit ฝั่งที่ถูก)
bool wasRunning = false;           // ใช้จับจังหวะ "เพิ่งหมุนเสร็จ"

// เป้าหมายของการเคลื่อนที่ล่าสุด (ใช้สรุปผลตอนจบ)
long moveTarget = 0;
bool haveTarget = false;

// position log
bool logEnabled = true;            // สลับด้วย L
bool logStarted = false;           // กำลัง log การเคลื่อนที่ครั้งนี้อยู่
long reportStep = 1;               // REPORT_EVERY_CM แปลงเป็น steps
long lastMark   = 0;

// encoder ตอนหมุนด้วยมือ
long lastCount = 0;

// flash
long savedEnc   = 0;               // ค่า encoder ดิบ (ยังไม่คูณ ENC_SIGN)
long savedPos   = 0;
bool savedHomed = false;
bool pendingSave = false;
unsigned long lastChangeMs = 0;

// ปุ่ม STOP
volatile bool stopRequested = false;
bool stopReported = false;

// ผลลัพธ์ของขั้นตอน homing — ต้องประกาศไว้ก่อนฟังก์ชันแรก (กัน error ของ Arduino IDE)
enum HomeResult { H_FOUND, H_LIMIT, H_TIMEOUT, H_STOPPED, H_NEED_SEARCH };


// ================================================================
//  3) แปลงหน่วย mm <-> steps
// ================================================================

long mmToSteps(float mm) {
  return lround(mm * STEPS_PER_MM);
}

float stepsToMM(long steps) {
  return steps / STEPS_PER_MM;
}

float positionMM() {
  return stepsToMM(stepper->getCurrentPosition());
}

long encCount() {                  // count ของ encoder (คูณ ENC_SIGN แล้ว)
  return (long)encoder.getCount() * ENC_SIGN;
}

float encoderMM() {
  return encCount() / ENC_COUNTS_PER_MM;
}

long encSteps() {                  // ตำแหน่งจาก encoder แปลงเป็นหน่วย step
  return lround(encCount() * STEPS_PER_MM / ENC_COUNTS_PER_MM);
}

// ตั้งตำแหน่ง stepper ให้ตรงกับ encoder (ทำได้เฉพาะตอนมอเตอร์หยุด)
void syncIfIdle() {
  if (stepper->isRunning()) return;
  stepper->setCurrentPosition(encSteps());
}

long stepsToCount(long steps) {    // count ที่ควรได้จากจำนวน step (800 steps/rev → 3 count/step)
  return lround(steps * ENC_COUNTS_PER_MM / STEPS_PER_MM);
}

long floorDiv(long a, long b) {    // หารปัดลง (ใช้ได้กับค่าติดลบ)
  long q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) q--;
  return q;
}


// ================================================================
//  4) Sensor + ปุ่ม STOP
// ================================================================

bool isOn(int pin) {
  return digitalRead(pin) == SENSOR_ON;
}

// เช็คเฉพาะ limit ฝั่งที่กำลังวิ่งไป
bool limitAhead(bool positive) {
  return positive ? isOn(PIN_PX3) : isOn(PIN_PX1);
}

void IRAM_ATTR onStopButton() {
  stopRequested = true;            // บอกทุก loop ให้หยุด (สั่ง forceStop นอก interrupt)
  // ตัดไฟเข้า stepper ทันที: ตั้งขา ENA เป็นระดับ "Disable"
  // (เขียน register ตรง ๆ เพื่อให้ปลอดภัยแม้ interrupt เกิดตอนกำลังเขียน flash)
  if (ENA_ACTIVE_LOW) REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << PIN_ENA);   // HIGH = Disable
  else                REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_ENA);   // LOW  = Disable
}

bool stopPressedNow() {
  if (!USE_STOP_BTN) return false;
  return digitalRead(PIN_STOP) == (STOP_SWITCH_NC ? HIGH : LOW);
}

void reportStop(const char* where) {
  if (stopReported) return;
  stopReported = true;
  Serial.printf("[STOP] กดปุ่ม STOP → หยุด %s ที่ pos_step %ld | มอเตอร์ Disable (ไม่มีไฟเข้า stepper)\n",
                where, (long)stepper->getCurrentPosition());
  Serial.println("       ปล่อยปุ่ม แล้วสั่ง N เพื่อ Enable มอเตอร์  (encoder ยังนับตำแหน่งอยู่ ไม่ต้อง H ใหม่)");
}

void setMotorEnabled(bool on);     // ประกาศล่วงหน้า (ตัวฟังก์ชันอยู่ในหัวข้อ 7)

// ถ้า STOP ถูกกด → หยุดมอเตอร์ทันที + Disable  คืนค่า true ถ้า STOP ทำงานอยู่
bool serviceStop() {
  if (!stopRequested) return false;
  if (stepper->isRunning()) {
    stepper->forceStop();
    while (stepper->isRunning()) delay(1);
  }
  if (motorEnabled) setMotorEnabled(false);   // ให้ library รู้ว่า Disable แล้ว (ขา ENA ถูกตัดใน interrupt แล้ว)
  return true;
}


// ================================================================
//  5) Report line (ใช้กับ log ทุก 0.5 cm, หมุนด้วยมือ, S, จุดสุดท้าย)
// ================================================================
// ตำแหน่ง        = ตำแหน่งจริงจาก encoder (cm)
// expected_step  = step ที่ตรงกับตำแหน่ง encoder นั้น
// expected_count = count ที่ตรงกับ step ที่ส่งไป
// err_*          = pos − expected

void printReport(long posStep, long posCount) {
  float cm       = posCount / ENC_COUNTS_PER_MM / 10.0;
  long  expStep  = lround(posCount * STEPS_PER_MM / ENC_COUNTS_PER_MM);
  long  expCount = stepsToCount(posStep);
  Serial.printf("ตำแหน่ง : %.4f cm || pos_step : %ld | expected_step : %ld | err_step : %ld"
                "  ||  pos_count : %ld || expected_count : %ld ||  err_count : %ld\n",
                cm, posStep, expStep, posStep - expStep,
                posCount, expCount, posCount - expCount);
}

// รอให้ encoder นิ่ง (ค่าไม่เปลี่ยน SETTLE_STABLE_MS) หลังมอเตอร์หยุด
void waitEncoderSettle() {
  unsigned long t0 = millis();
  unsigned long lastChange = millis();
  long last = encCount();
  while (millis() - t0 < SETTLE_TIMEOUT_MS) {
    long now = encCount();
    if (now != last) { last = now; lastChange = millis(); }
    if (millis() - lastChange >= SETTLE_STABLE_MS) return;
    delay(1);
  }
}


// ================================================================
//  6) เก็บค่าลง flash
// ================================================================

// force = true → เขียนแม้ค่าไม่เปลี่ยน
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


// ================================================================
//  7) สั่งมอเตอร์ (ไม่ block — มอเตอร์หมุนเองเบื้องหลัง)
// ================================================================

// ตั้งความเร็ว/ความเร่ง (หน่วย mm) ให้ library
void applySpeed(float mmPerSec, float mmPerSec2) {
  stepper->setSpeedInHz(lround(mmPerSec * STEPS_PER_MM));
  stepper->setAcceleration(lround(mmPerSec2 * STEPS_PER_MM));
  stepper->applySpeedAcceleration();     // มีผลทันทีแม้กำลังหมุนอยู่
}

// ----- Enable / Disable มอเตอร์ (ขา ENA) -----
void setMotorEnabled(bool on) {
  if (on) stepper->enableOutputs();
  else    stepper->disableOutputs();
  motorEnabled = on;
}

// ใช้ก่อนทุกคำสั่งเคลื่อนที่: ถ้า disable อยู่ จะส่ง pulse ไปแต่มอเตอร์ไม่หมุน → ตำแหน่งเพี้ยน
bool requireEnabled() {
  if (motorEnabled) return true;
  Serial.println("มอเตอร์ถูก Disable อยู่ (สั่ง N หรือหลังกด STOP) → สั่ง N เพื่อ Enable ก่อน");
  return false;
}

// เริ่ม log ของการเคลื่อนที่ครั้งใหม่
void logBegin() {
  logStarted = logEnabled;
  if (!logStarted) return;
  long pos = stepper->getCurrentPosition();
  lastMark = floorDiv(pos, reportStep);
  Serial.printf("----- Position log (ทุก %.2f cm = %ld steps จาก home) -----\n", REPORT_EVERY_CM, reportStep);
  Serial.print("[เริ่ม] ");
  printReport(pos, encCount());
}

// ไปตำแหน่ง absolute (steps) — ใช้ร่วมกันโดย G, M, P
bool startMoveTo(long target) {
  if (!requireEnabled()) return false;
  syncIfIdle();                    // เริ่มจากตำแหน่งจริงตาม encoder
  long now = stepper->getCurrentPosition();
  if (target == now) { Serial.println("อยู่ที่ตำแหน่งนั้นแล้ว"); return false; }

  bool positive = (target > now);
  if (limitAhead(positive)) {
    Serial.println("ไม่เลื่อน: limit ฝั่งนั้นทำงานอยู่");
    return false;
  }
  bool alreadyMoving = stepper->isRunning();
  movingPositive = positive;
  moveTarget = target;
  haveTarget = true;
  if (!alreadyMoving) logBegin();
  stepper->moveTo(target);
  return true;
}

// ไปตำแหน่ง absolute (mm)
void goToMM(float targetMM) {
  startMoveTo(mmToSteps(targetMM));
}

// เลื่อนแบบ relative (mm)
void moveByMM(float deltaMM) {
  syncIfIdle();
  goToMM(positionMM() + deltaMM);
}

// รอจนมอเตอร์หยุดสนิท (เช็คปุ่ม STOP ระหว่างรอ)  คืนค่า false ถ้าถูก STOP
bool waitUntilStopped() {
  while (stepper->isRunning()) {
    if (serviceStop()) return false;
    delay(1);
  }
  return !stopRequested;
}


// ================================================================
//  8) Limit switch — เรียกใน loop() ตลอดเวลา
// ================================================================

// คืนค่า true ถ้าชน limit (หยุดและถอยออกแล้ว)
bool checkLimits() {
  if (!stepper->isRunning()) return false;
  if (!limitAhead(movingPositive)) return false;

  // ชน limit → หยุดทันที แล้วถอยออก
  stepper->forceStop();
  while (stepper->isRunning()) delay(1);
  Serial.println(movingPositive ? "FAULT: ชน PX3" : "FAULT: ชน PX1");

  applySpeed(HOME_FAST_MM, accelMM);
  movingPositive = !movingPositive;
  stepper->move(movingPositive ? mmToSteps(LIMIT_BACKOFF_MM) : -mmToSteps(LIMIT_BACKOFF_MM));
  waitUntilStopped();
  applySpeed(speedMM, accelMM);
  return true;
}

// รอการเคลื่อนที่แบบ block (ใช้กับ T) — เช็คทั้ง STOP และ limit
//   คืนค่า true ถ้าไปถึงปกติ
bool waitMove() {
  while (stepper->isRunning()) {
    if (serviceStop()) { reportStop("move"); return false; }
    if (checkLimits()) return false;
    delay(1);
  }
  return true;
}


// ================================================================
//  9) Homing ไปที่ PX2
// ================================================================

void correctToTarget();            // ประกาศล่วงหน้า (ตัวฟังก์ชันอยู่ในหัวข้อ 11)

void runDir(bool positive) {
  movingPositive = positive;
  if (positive) stepper->runForward();
  else          stepper->runBackward();
}

void hardStop() {                  // หยุดทันที (ชน limit / STOP)
  stepper->forceStop();
  while (stepper->isRunning()) delay(1);
}

void smoothStop(bool dir) {        // ลดความเร็วตามทางลาด (ยังเช็ค STOP / limit ระหว่างลด)
  stepper->stopMove();
  while (stepper->isRunning()) {
    if (stopRequested || limitAhead(dir)) { hardStop(); return; }
    delay(1);
  }
}

// ขั้น 1: วิ่งเร็วไปทิศถอย จนข้าม PX2 → edgeStep = ตำแหน่งที่ PX2 ดับ (ขอบที่ขาเข้าหาจะชน)
HomeResult seekEdgeAway(long &edgeStep) {
  const bool away = !HOME_FROM_PX1_SIDE;
  if (stopRequested)    return H_STOPPED;
  if (limitAhead(away)) return H_LIMIT;

  bool seenOn = isOn(PIN_PX2);
  applySpeed(HOME_FAST_MM, HOME_ACCEL_MM);
  runDir(away);

  HomeResult r = H_TIMEOUT;
  unsigned long start = millis(), lastYield = millis();
  while (true) {
    if (stopRequested)    { r = H_STOPPED; break; }
    if (limitAhead(away)) { r = H_LIMIT;   break; }
    if (isOn(PIN_PX2)) seenOn = true;
    else if (seenOn) { edgeStep = stepper->getCurrentPosition(); r = H_FOUND; break; }
    if (millis() - start > 120000) break;                         // กันวิ่งไม่หยุด 2 นาที
    if (millis() - lastYield >= 50) { delay(1); lastYield = millis(); }
  }
  if (r == H_FOUND) smoothStop(away);
  else              hardStop();
  return stopRequested ? H_STOPPED : r;
}

// ขั้น 2–3: วิ่งเข้าหาขอบ (เร็ว → ช้าก่อนถึงขอบ) พอ PX2 ติดก็วิ่งต่อไปจุด 0 ทิศเดิม
//   haveEdge = false → ยังไม่รู้ตำแหน่งขอบ: วิ่งเร็วจนเจอ PX2 แล้วคืน H_NEED_SEARCH (ต้องค้นหาใหม่)
HomeResult approachEdge(bool haveEdge, long edgeStep, long &trigCount) {
  const bool toward = HOME_FROM_PX1_SIDE;
  const long sgn    = toward ? 1 : -1;
  if (stopRequested)      return H_STOPPED;
  if (isOn(PIN_PX2))      return H_NEED_SEARCH;    // อยู่บน PX2 → ต้องถอยออกก่อน
  if (limitAhead(toward)) return H_LIMIT;

  const float vf = HOME_FAST_MM, vs = HOME_SLOW_MM;
  const long slowZone = mmToSteps((vf * vf - vs * vs) / (2.0 * HOME_ACCEL_MM) + HOME_SLOW_ZONE_MM);
  bool fast = !haveEdge || sgn * (edgeStep - (long)stepper->getCurrentPosition()) > slowZone;
  applySpeed(fast ? vf : vs, HOME_ACCEL_MM);
  runDir(toward);

  HomeResult r = H_TIMEOUT;
  long trigStep = 0;
  unsigned long start = millis(), lastYield = millis();
  while (true) {
    if (stopRequested)      { r = H_STOPPED; break; }
    if (limitAhead(toward)) { r = H_LIMIT;   break; }
    long pos = stepper->getCurrentPosition();
    if (fast && haveEdge && sgn * (edgeStep - pos) <= slowZone) {
      applySpeed(vs, HOME_ACCEL_MM);              // ลดเป็นความเร็วช้าโดยไม่หยุด
      fast = false;
    }
    if (isOn(PIN_PX2)) {
      trigCount = encCount();                     // จำค่า encoder ณ จังหวะที่ PX2 ติดพอดี
      trigStep  = pos;
      r = (haveEdge && !fast) ? H_FOUND : H_NEED_SEARCH;   // เจอตอนยังเร็ว = ไม่แม่น → ค้นหาใหม่
      break;
    }
    if (millis() - start > 120000) break;
    if (millis() - lastYield >= 50) { delay(1); lastYield = millis(); }
  }

  if (r == H_NEED_SEARCH) { smoothStop(toward); return stopRequested ? H_STOPPED : r; }
  if (r != H_FOUND)       { hardStop();          return stopRequested ? H_STOPPED : r; }

  // วิ่งต่อทิศเดิมไปจุด 0 (= ขอบ + HOME_OFFSET_MM) แล้วหยุดนุ่ม ๆ — ไม่ต้องกลับทิศ
  long target = trigStep + mmToSteps(HOME_OFFSET_MM);
  applySpeed(HOME_FAST_MM, HOME_ACCEL_MM);
  movingPositive = (target > trigStep);
  stepper->moveTo(target);
  while (stepper->isRunning()) {
    if (stopRequested)              { hardStop(); return H_STOPPED; }
    if (limitAhead(movingPositive)) { hardStop(); return H_LIMIT; }
    delay(1);
  }
  return H_FOUND;
}

bool homeFail(const char* msg) {
  if (msg) Serial.println(msg);
  else     reportStop("homing");
  applySpeed(speedMM, accelMM);
  return false;
}

bool homePX2() {
  if (!requireEnabled()) return false;
  Serial.println("Homing ไป PX2...");
  syncIfIdle();
  const long sgn = HOME_FROM_PX1_SIDE ? 1 : -1;

  // เคย homed แล้ว → รู้ตำแหน่งขอบ PX2 โดยประมาณ (= -HOME_OFFSET_MM)
  // ถ้าอยู่ฝั่งก่อนถึง PX2 ชัดเจน → ไม่ต้องถอยค้นหา วิ่งเข้าหาได้เลย
  bool haveEdge = false, needSearch = true;
  long edgeStep = 0;
  if (homed && !isOn(PIN_PX2)) {
    long est = -mmToSteps(HOME_OFFSET_MM);
    if (sgn * (est - (long)stepper->getCurrentPosition()) > mmToSteps(HOME_EST_MARGIN_MM)) {
      haveEdge = true; edgeStep = est; needSearch = false;
    }
  }
  homed = false;
  haveTarget = false;

  long trigCount = 0;
  HomeResult r = H_TIMEOUT;
  for (int attempt = 0; attempt < 4; attempt++) {
    if (needSearch) {
      r = seekEdgeAway(edgeStep);
      if (r == H_STOPPED) return homeFail(nullptr);
      if (r == H_FOUND)      haveEdge = true;
      else if (r == H_LIMIT) haveEdge = false;   // ชน limit ฝั่งถอย = อยู่ฝั่งก่อนถึง PX2 แต่ยังไม่รู้ตำแหน่งขอบ
      else return homeFail("ERROR: ไม่เจอทั้ง PX2 และ limit");
    }
    r = approachEdge(haveEdge, edgeStep, trigCount);
    if (r == H_FOUND)   break;
    if (r == H_STOPPED) return homeFail(nullptr);
    if (r == H_TIMEOUT) return homeFail("ERROR: หา PX2 ไม่เจอ (หมดเวลา)");
    if (r == H_LIMIT && needSearch && haveEdge)
      return homeFail("ERROR: ไม่เจอ PX2 (ชน limit อีกฝั่ง) — เช็ค sensor หรือทิศมอเตอร์");
    needSearch = true;                           // ค่าประมาณผิด / ยังไม่รู้ขอบ → ค้นหาใหม่
    haveEdge   = false;
  }
  if (r != H_FOUND) return homeFail("ERROR: homing ไม่สำเร็จ");

  // ตั้งจุด 0: ตำแหน่ง encoder นับจาก "จุดที่ PX2 ติด + HOME_OFFSET_MM"
  waitEncoderSettle();
  long zeroCount = trigCount + lround(HOME_OFFSET_MM * ENC_COUNTS_PER_MM);
  encoder.setCount((encCount() - zeroCount) * ENC_SIGN);
  syncIfIdle();

  applySpeed(speedMM, accelMM);
  moveTarget = 0;
  correctToTarget();                             // เก็บเศษให้ตรง 0 ตาม encoder (ปกติแทบไม่ขยับ)
  syncIfIdle();

  homed = true;
  Serial.printf("Homed → ตำแหน่ง = 0 mm (ห่างจากขอบ PX2 %+.3f mm) | encoder = %ld count\n",
                HOME_OFFSET_MM, encCount());
  saveState(true);
  return true;
}


// ================================================================
//  10) ทดสอบ 1 รอบมอเตอร์ (คำสั่ง T)
// ================================================================

void testMove(long steps) {
  syncIfIdle();
  long c0 = encCount();
  movingPositive = steps > 0;
  if (limitAhead(movingPositive)) { Serial.println("  ไม่เลื่อน: limit ฝั่งนั้นทำงานอยู่"); return; }
  stepper->move(steps);
  waitMove();
  waitEncoderSettle();
  long  d = encCount() - c0;
  float expected = steps * ENC_COUNTS_PER_MM / STEPS_PER_MM;
  Serial.printf("  %+ld steps → encoder %ld count (ควรได้ %.0f) อัตราส่วน = %.3f\n",
                steps, d, expected, d / expected);
}

void testOneRev() {
  if (!requireEnabled()) return;
  Serial.printf("[TEST] หมุน 1 รอบมอเตอร์ = %ld steps\n", MOTOR_STEPS_PER_REV);
  long c0 = encCount();
  testMove(MOTOR_STEPS_PER_REV);
  if (!stopRequested) testMove(-MOTOR_STEPS_PER_REV);
  Serial.printf("  กลับมาคลาดจากจุดเริ่ม %ld count\n", encCount() - c0);
  Serial.println("  อัตราส่วน ≈ 1.000 = ตั้งค่าถูก | ≈ 0.5 หรือ 2 = MICROSTEP ไม่ตรง DIP | ค่าแปลก ๆ = มีทดรอบหรือสัญญาณรบกวน");
}


// ================================================================
//  11) แสดงผล
// ================================================================

void printSensors() {
  Serial.printf("  Sensor:  PX1=%s  PX2=%s  PX3=%s",
                isOn(PIN_PX1) ? "ON" : "off",
                isOn(PIN_PX2) ? "ON" : "off",
                isOn(PIN_PX3) ? "ON" : "off");
  if (USE_STOP_BTN) Serial.printf("  STOP=%s", stopPressedNow() ? "PRESSED" : "off");
  Serial.println();
}

void printPosition() {
  float cmd = positionMM();
  float enc = encoderMM();
  Serial.printf("  ตำแหน่ง: %8.3f mm | encoder: %8.3f mm | ต่างกัน: %+.3f mm\n",
                cmd, enc, enc - cmd);
}

void printStatus() {
  long pos = stepper->getCurrentPosition();
  long cnt = encCount();
  Serial.println("----------- สถานะ -----------");
  Serial.printf("  Motor:   %s\n", motorEnabled ? "Enabled" : "DISABLED (ปล่อยฟรี)");
  Serial.printf("  Homed:   %s\n", homed ? "yes" : "NO");
  printPosition();
  Serial.print("  ");
  printReport(pos, cnt);
  if (pos != 0) Serial.printf("  → %.2f count/step (ควรได้ %.2f)\n", (float)cnt / pos, ENC_COUNTS_PER_MM / STEPS_PER_MM);
  Serial.printf("  ความเร็ว: %.2f mm/s | ความเร่ง: %.1f mm/s²\n", speedMM, accelMM);
  Serial.printf("  สเกล:    %.1f steps/mm (microstep 1/%.0f)\n", STEPS_PER_MM, MICROSTEP);
  Serial.printf("  Log:     %s\n", logEnabled ? "ทุก 0.5 cm" : "ทุก 200 ms");
  printSensors();
  Serial.println("-----------------------------");
  lastCount = cnt;                 // กันพิมพ์ซ้ำใน loop
}

void printHelp() {
  Serial.println();
  Serial.println("คำสั่ง:");
  Serial.println("  G <mm>     ไปที่ตำแหน่ง (mm)      เช่น G 25");
  Serial.println("  M <mm>     เลื่อนจากที่เดิม (mm)   เช่น M -5");
  Serial.println("  P <steps>  เลื่อนตาม step ดิบ      เช่น P200, P-200");
  Serial.println("  V <mm/s>   ตั้งความเร็ว   เช่น V 10  (V เปล่า = แสดง)");
  Serial.println("  A <mm/s²>  ตั้งความเร่ง   เช่น A 50  (A เปล่า = แสดง)");
  Serial.println("  H          homing ไป PX2");
  Serial.println("  X          หยุด (ลดความเร็วตามทางลาด)");
  Serial.println("  Z          ตั้งตรงนี้เป็น 0");
  Serial.println("  S          สถานะ");
  Serial.println("  L          เปิด/ปิด log ทุก 0.5 cm");
  Serial.println("  O          คาลิเบรตจุด 0 (หลัง H)");
  Serial.println("  W / R / C  บันทึก / ดู / ลบ ค่าใน flash");
  Serial.println("  T          ทดสอบ ±1 รอบมอเตอร์");
  Serial.println("  N          Enable / Disable มอเตอร์");
  Serial.println();
}

// ชดเชยตำแหน่งตาม encoder ให้ถึง moveTarget (block จนเสร็จ)
void correctToTarget() {
  for (int i = 0; i < CORR_MAX_TRIES; i++) {
    long e   = encSteps();
    long err = moveTarget - e;
    if (labs(err) <= POS_TOL_STEPS) return;
    if (labs(err) > mmToSteps(CORR_MAX_MM)) {
      Serial.printf("  เตือน: encoder ห่างเป้า %+.3f mm มากเกินไป → ไม่ชดเชยเอง (เช็ค ENC_SIGN / สเกล / คัปปลิ้ง encoder)\n",
                    stepsToMM(err));
      return;
    }
    Serial.printf("  [ชดเชย] encoder ห่างเป้า %+ld steps (%+.4f mm) → ขยับแก้\n", err, stepsToMM(err));
    stepper->setCurrentPosition(e);
    movingPositive = (err > 0);
    if (limitAhead(movingPositive)) return;
    applySpeed(CORR_SPEED_MM, accelMM);
    stepper->moveTo(moveTarget);
    bool ok = waitMove();
    applySpeed(speedMM, accelMM);
    if (!ok) return;
    waitEncoderSettle();
  }
}

// สรุปผลตอนมอเตอร์เพิ่งหยุด (เรียกจาก loop)
void finishMove() {
  waitEncoderSettle();
  long pos = stepper->getCurrentPosition();      // step ที่สั่งไปจริง
  long cnt = encCount();

  if (logStarted) {
    Serial.print("[จุดสุดท้าย] ");
    printReport(pos, cnt);                        // err ตรงนี้ = step ที่หลุด/คลาดก่อนชดเชย
    Serial.println("-------------------");
    logStarted = false;
  }
  Serial.println("เสร็จ");

  bool reachedCmd = haveTarget && (pos == moveTarget);   // สั่งครบ ไม่โดน X / STOP / limit ขัด
  if (CLOSED_LOOP && reachedCmd && motorEnabled && !stopRequested) {
    correctToTarget();
  }

  syncIfIdle();                                   // ตำแหน่ง stepper = encoder
  pos = stepper->getCurrentPosition();
  cnt = encCount();

  if (haveTarget) {
    float tgtMM = stepsToMM(moveTarget);
    float encMM = cnt / ENC_COUNTS_PER_MM;
    Serial.printf("  เป้า: %.3f mm | ถึงจริง (encoder): %.3f mm | step error: %ld | count error: %ld | error: %+.4f mm\n",
                  tgtMM, encMM, pos - moveTarget, cnt - stepsToCount(moveTarget), encMM - tgtMM);
    if (!reachedCmd) Serial.println("  → ไปไม่ถึงเป้า (X / STOP / limit)");
    haveTarget = false;
  }
  printPosition();
  lastCount = cnt;
  saveState(false);
}


// ================================================================
//  12) รับคำสั่งจาก Serial
// ================================================================

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  // ----- ปุ่ม STOP: ไม่รับคำสั่งใหม่ระหว่างที่ยังกดค้าง -----
  if (stopPressedNow()) {
    Serial.println("[STOP] ปุ่มยังถูกกดอยู่ → ปล่อยปุ่มก่อน");
    return;
  }
  stopRequested = false;           // ล้าง STOP ที่ค้างไว้ สำหรับคำสั่งใหม่
  stopReported  = false;

  char cmd = toupper(line.charAt(0));
  String argText = line.substring(1);
  argText.trim();
  float value = argText.toFloat();
  bool hasValue = argText.length() > 0;

  switch (cmd) {
    case 'G':
      if (!hasValue) { Serial.println("ใส่ตำแหน่งด้วย เช่น G 25"); break; }
      if (!homed) Serial.println("(เตือน: ยังไม่ได้ homing — ตำแหน่ง 0 อาจไม่ตรง)");
      Serial.printf("ไปที่ %.3f mm\n", value);
      goToMM(value);
      break;

    case 'M':
      if (!hasValue) { Serial.println("ใส่ระยะด้วย เช่น M -5"); break; }
      Serial.printf("เลื่อน %+.3f mm\n", value);
      moveByMM(value);
      break;

    case 'P': {
      long steps = argText.toInt();
      if (steps == 0) { Serial.println("ใส่จำนวน step ด้วย เช่น P200 หรือ P-200"); break; }
      Serial.printf("เลื่อน %+ld steps (%+.3f mm)\n", steps, stepsToMM(steps));
      syncIfIdle();
      startMoveTo(stepper->getCurrentPosition() + steps);
      break;
    }

    case 'V':
      if (hasValue) {
        if (value <= 0 || value > MAX_SPEED_MM) {
          Serial.printf("ความเร็วต้องอยู่ระหว่าง 0 – %.0f mm/s\n", MAX_SPEED_MM); break;
        }
        speedMM = value;
        applySpeed(speedMM, accelMM);
        prefs.putFloat("spd", speedMM);
      }
      Serial.printf("ความเร็ว = %.2f mm/s (%ld steps/s = %.2f rev/s)\n",
                    speedMM, mmToSteps(speedMM), speedMM / MM_PER_REV);
      break;

    case 'A':
      if (hasValue) {
        if (value <= 0 || value > MAX_ACCEL_MM) {
          Serial.printf("ความเร่งต้องอยู่ระหว่าง 0 – %.0f mm/s²\n", MAX_ACCEL_MM); break;
        }
        accelMM = value;
        applySpeed(speedMM, accelMM);
        prefs.putFloat("acc", accelMM);
      }
      Serial.printf("ความเร่ง = %.1f mm/s² (ถึงความเร็วเต็มใน %.2f s, ระยะ %.3f mm)\n",
                    accelMM, speedMM / accelMM, speedMM * speedMM / (2.0 * accelMM));
      break;

    case 'H':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (X)"); break; }
      homePX2();
      printStatus();
      break;

    case 'X':
      stepper->stopMove();
      Serial.println("หยุด");
      break;

    case 'Z':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (X)"); break; }
      stepper->setCurrentPosition(0);
      encoder.clearCount();
      lastCount = 0;
      Serial.println("ตั้งตำแหน่งนี้เป็น 0 mm");
      saveState(true);
      break;

    case 'S':
      printStatus();
      break;

    case 'L':
      logEnabled = !logEnabled;
      Serial.printf("Position log: %s\n", logEnabled ? "ทุก 0.5 cm" : "ปิด (แสดงทุก 200 ms แทน)");
      break;

    case 'O': {
      if (!homed) { Serial.println("สั่ง H ก่อน แล้วขยับไปจุด 0 จริงด้วย P/M แล้วค่อยส่ง O"); break; }
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (X)"); break; }
      // homing ตั้งจุด PX2 ติด = -HOME_OFFSET_MM  → จุด 0 ใหม่อยู่ห่างจาก PX2 = offset + ตำแหน่งตอนนี้
      syncIfIdle();
      float now = positionMM();
      float suggested = HOME_OFFSET_MM + now;
      Serial.printf("ตำแหน่งตอนนี้จากจุด 0: %ld steps (%.3f mm)\n",
                    (long)stepper->getCurrentPosition(), now);
      Serial.printf("ตั้ง  const float HOME_OFFSET_MM = %.3f;  แล้ว upload และสั่ง H\n", suggested);
      break;
    }

    case 'W':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (X)"); break; }
      saveState(true);
      break;

    case 'R':
      printSaved();
      break;

    case 'C':
      clearSaved();
      break;

    case 'T':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (X)"); break; }
      testOneRev();
      printStatus();
      saveState(false);
      break;

    case 'N':
      if (stepper->isRunning()) { Serial.println("หยุดมอเตอร์ก่อน (X)"); break; }
      syncIfIdle();                // ตำแหน่ง stepper = encoder ก่อนเปลี่ยนสถานะ
      setMotorEnabled(!motorEnabled);
      if (motorEnabled) {
        Serial.printf("มอเตอร์ Enable แล้ว — ตำแหน่งตาม encoder = %.3f mm\n", positionMM());
      } else {
        Serial.println("มอเตอร์ Disable แล้ว (ปล่อยฟรี หมุนด้วยมือได้)");
        Serial.println("  encoder ยังนับตำแหน่งอยู่ → Enable ใหม่แล้วสั่งต่อได้เลย ไม่ต้อง H ใหม่");
      }
      break;

    default:
      Serial.println("ไม่รู้จักคำสั่ง");
      printHelp();
  }
}


// ================================================================
//  13) setup / loop
// ================================================================

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}   // รอ USB ของ ESP32-S2
  delay(200);

  // Sensor
  pinMode(PIN_PX1, INPUT);
  pinMode(PIN_PX2, INPUT);
  pinMode(PIN_PX3, INPUT);

  // ปุ่ม STOP
  if (USE_STOP_BTN) {
    pinMode(PIN_STOP, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_STOP), onStopButton, STOP_SWITCH_NC ? RISING : FALLING);
    if (stopPressedNow()) stopRequested = true;   // กดค้าง/สายขาดตั้งแต่เปิดเครื่อง
  }

  // Encoder (นับด้วยฮาร์ดแวร์ ไม่ต้องใช้ interrupt เอง)
  ESP32Encoder::useInternalWeakPullResistors = puType::up;   // ESP32Encoder เวอร์ชันเก่าใช้ UP
  encoder.attachFullQuad(PIN_ENC_A, PIN_ENC_B);
  encoder.clearCount();

  // Stepper
  engine.init();
  stepper = engine.stepperConnectToPin(PIN_PUL);
  if (stepper == nullptr) {
    Serial.println("ERROR: เชื่อม stepper ไม่ได้ — เช็คขา PUL");
    while (true) delay(1000);
  }
  stepper->setDirectionPin(PIN_DIR);     // DIR = HIGH → ตำแหน่งเพิ่ม (ไปทาง PX3)
  stepper->setEnablePin(PIN_ENA, ENA_ACTIVE_LOW);
  stepper->setAutoEnable(false);         // คุม Enable เองด้วยคำสั่ง N (มอเตอร์มีแรงยึดตลอดตอนหยุด)
  setMotorEnabled(ENABLE_ON_BOOT && !stopRequested);   // ปุ่ม STOP กดค้างตอนเปิดเครื่อง → ไม่ Enable

  reportStep = lround(REPORT_EVERY_CM * 10.0 * STEPS_PER_MM);   // 0.5 cm → 1000 steps
  if (reportStep < 1) reportStep = 1;

  // โหลดค่าจาก flash (namespace ใหม่ — ขา encoder A/B สลับกับ Leadscrew_Final ค่าเดิมจึงใช้ไม่ได้)
  prefs.begin("censtep", false);
  loadState();
  float v = prefs.getFloat("spd", speedMM);
  float a = prefs.getFloat("acc", accelMM);
  if (v > 0 && v <= MAX_SPEED_MM) speedMM = v;
  if (a > 0 && a <= MAX_ACCEL_MM) accelMM = a;
  applySpeed(speedMM, accelMM);

  Serial.println("=== Lead screw controller ===");
  printStatus();
  printHelp();
}

void loop() {
  // 1) รับคำสั่ง
  if (Serial.available() > 0) {
    handleCommand(Serial.readStringUntil('\n'));
  }

  // 2) ปุ่ม STOP
  if (stopRequested) {
    bool moving = stepper->isRunning();
    serviceStop();
    reportStop(moving ? "move" : "(idle)");
  }

  // 3) เช็ค limit ตลอดเวลาที่มอเตอร์หมุน
  checkLimits();

  // 4) แสดงตำแหน่งระหว่างหมุน และสรุปตอนหมุนเสร็จ
  static unsigned long lastPrint = 0;
  bool running = stepper->isRunning();

  if (running) {
    if (logStarted) {
      // log ทุก 0.5 cm: พิมพ์เมื่อข้ามจุด 0, 0.5, 1.0 ... cm จาก home
      long pos = stepper->getCurrentPosition();
      long mark = floorDiv(pos, reportStep);
      if (mark != lastMark) {
        lastMark = mark;
        printReport(pos, encCount());
      }
    } else if (millis() - lastPrint >= 200) {
      lastPrint = millis();
      printPosition();
    }
  }
  if (wasRunning && !running) {
    finishMove();
  }
  wasRunning = running;

  // 5) หมุนด้วยมือ: แสดงค่า encoder ทุก 100 ms เมื่อมีการเปลี่ยนแปลง
  static unsigned long lastManual = 0;
  if (!running && millis() - lastManual >= 100) {
    lastManual = millis();
    long current = encCount();
    if (current != lastCount) {
      syncIfIdle();                // หมุนด้วยมือ → ตำแหน่ง stepper ตาม encoder
      printReport(stepper->getCurrentPosition(), current);
      lastCount    = current;
      lastChangeMs = millis();
      pendingSave  = true;
    }
  }

  // 6) หมุนด้วยมือแล้วนิ่ง IDLE_SAVE_MS → บันทึกลง flash
  if (!running && pendingSave && millis() - lastChangeMs >= IDLE_SAVE_MS) {
    saveState(false);
  }
}