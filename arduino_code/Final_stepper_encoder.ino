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
    2.5       (ตัวเลขล้วน) ไปที่ตำแหน่ง 2.5 cm จากจุด home  — ต้อง H หรือ Z ก่อน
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
    E         ตรวจสาย encoder: ครั้งแรก = เริ่มนับขอบ A/B, ครั้งต่อไป = แสดงผลแล้วเริ่มนับใหม่

  Position log (L เปิด): ระหว่างเคลื่อนที่ พิมพ์ 1 บรรทัดทุกครั้งที่ผ่านจุด 0.5 cm จาก home
  + บรรทัด [เริ่ม] และ [จุดสุดท้าย]:
    ตำแหน่ง : _ cm || pos_step : _ | expected_step : _ | err_step : _  ||  pos_count : _ || expected_count : _ ||  err_count : _
  หมุนแกนด้วยมือ (ไม่ได้สั่ง stepper) จะพิมพ์บรรทัดแบบเดียวกันทุก 100 ms เมื่อค่าเปลี่ยน

  ปุ่ม STOP (GPIO 9 → ปุ่ม → GND): หยุดทุกการเคลื่อนที่ / homing / test ทันที
  ระหว่างที่ยังกดค้าง จะไม่รับคำสั่งใหม่ ปล่อยปุ่มก่อนแล้วค่อยส่งคำสั่ง
  Homing ที่ถูก STOP ขัด → สถานะเป็น "ยังไม่ homed" ต้อง H ใหม่
  (ถ้ายังไม่ได้ต่อปุ่ม ให้ตั้ง USE_STOP_BTN = false)

  การเก็บค่าลง flash (Preferences):
    - บันทึกอัตโนมัติหลังหมุนเสร็จ, หลัง Homing, หลัง Z และเมื่อหมุนด้วยมือแล้วนิ่ง 1 วินาที
    - เปิดเครื่องใหม่จะโหลดค่าเดิมกลับมาเอง (ถ้าแกนถูกขยับตอนปิดเครื่อง ให้ H ใหม่)

  ลำดับ sensor บนแกน:   PX1 (ฝั่งลบ) ---- PX2 (home) ---- PX3 (ฝั่งบวก)
*/

#include <FastAccelStepper.h>
#include <ESP32Encoder.h>
#include <Preferences.h>


// ================================================================
//  1) ตั้งค่าฮาร์ดแวร์  (แก้ตรงนี้ให้ตรงกับของจริง)
// ================================================================

// ----- ขา -----
const int PIN_PUL = 10;
const int PIN_DIR = 11;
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
const float HOME_FAST_MM   = 30.0;   // ความเร็วตอนค้นหา PX2
const float HOME_SLOW_MM   = 0.5;   // ความเร็วตอนเข้าหา PX2 รอบสุดท้าย (ช้า = แม่น)
const float HOME_BACKOFF_MM = 1.0;  // ถอยออกจาก PX2 ก่อนเข้าหาช้า
const float HOME_OFFSET_MM = 1.9;   // ใช้คำสั่ง O ช่วยหาค่าใหม่
const bool  HOME_FROM_PX1_SIDE = true;   // true = เข้าหา PX2 จากฝั่ง PX1 ทุกครั้ง


// ----- Limit -----
const float LIMIT_BACKOFF_MM = 1.0;  // ชน limit แล้วถอยออกเท่านี้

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

bool homed  = false;
bool zeroed = false;               // ตั้ง 0 ด้วย Z แล้ว (ใช้กับคำสั่งตัวเลข cm)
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

// ตรวจสาย encoder (คำสั่ง E)
volatile unsigned long edgesA = 0;
volatile unsigned long edgesB = 0;
bool edgeCountOn = false;

// ผลลัพธ์ของ runUntil() — ต้องประกาศไว้ก่อนฟังก์ชันแรก (กัน error ของ Arduino IDE)
enum RunResult { FOUND, HIT_LIMIT, TIMEOUT, STOPPED };


// ================================================================
//  3) แปลงหน่วย mm <-> steps
// ================================================================

long mmToSteps(float mm) {
  return lround(mm * STEPS_PER_MM);
}

float stepsToMM(long steps) {
  return steps / STEPS_PER_MM;
}

long cmToSteps(float cm) {
  return lround(cm * 10.0 * STEPS_PER_MM);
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
}

bool stopPressedNow() {
  if (!USE_STOP_BTN) return false;
  return digitalRead(PIN_STOP) == (STOP_SWITCH_NC ? HIGH : LOW);
}

void reportStop(const char* where) {
  if (stopReported) return;
  stopReported = true;
  Serial.printf("[STOP] กดปุ่ม STOP → หยุด %s ที่ pos_step %ld\n",
                where, (long)stepper->getCurrentPosition());
}

// ถ้า STOP ถูกกด → หยุดมอเตอร์ทันที  คืนค่า true ถ้า STOP ทำงานอยู่
bool serviceStop() {
  if (!stopRequested) return false;
  if (stepper->isRunning()) {
    stepper->forceStop();
    while (stepper->isRunning()) delay(1);
  }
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

  stepper->setCurrentPosition(savedPos);
  encoder.setCount(savedEnc);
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

// ไปตำแหน่ง absolute (steps) — ใช้ร่วมกันโดย G, M, P และตัวเลข cm
bool startMoveTo(long target) {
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
  goToMM(positionMM() + deltaMM);
}

// ไปตำแหน่ง absolute (cm จาก home)
void gotoCm(float cm) {
  if (!homed && !zeroed) {
    Serial.println("ยังไม่ได้ homing → ไม่รู้ว่าจุด 0 อยู่ไหน  สั่ง H ก่อน (หรือ Z เพื่อใช้ตรงนี้เป็น 0)");
    return;
  }
  long target = cmToSteps(cm);
  Serial.printf("ไปที่ %.4f cm จาก home → target pos_step %ld (ตอนนี้ %ld, เลื่อน %ld steps)\n",
                cm, target, (long)stepper->getCurrentPosition(),
                target - (long)stepper->getCurrentPosition());
  startMoveTo(target);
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

// วิ่งไปทิศ positive ที่ความเร็ว mmPerSec จนกว่า sensorPin จะเป็น wantOn
// หยุดถ้าชน limit ฝั่งที่วิ่งไป หรือกด STOP  (ฟังก์ชันนี้ block จนหยุด)
RunResult runUntil(bool positive, int sensorPin, bool wantOn, float mmPerSec) {
  if (stopRequested)             return STOPPED;
  if (isOn(sensorPin) == wantOn) return FOUND;
  if (limitAhead(positive))      return HIT_LIMIT;

  applySpeed(mmPerSec, accelMM);
  movingPositive = positive;
  if (positive) stepper->runForward();
  else          stepper->runBackward();

  RunResult result = TIMEOUT;
  unsigned long start = millis();
  while (true) {
    if (stopRequested)             { result = STOPPED;   break; }
    if (isOn(sensorPin) == wantOn) { result = FOUND;     break; }
    if (limitAhead(positive))      { result = HIT_LIMIT; break; }
    if (millis() - start > 120000) { result = TIMEOUT;   break; }   // กันวิ่งไม่หยุด 2 นาที
    delay(1);
  }

  stepper->forceStop();
  while (stepper->isRunning()) delay(1);
  return result;
}

bool homePX2() {
  Serial.println("Homing ไป PX2...");
  homed  = false;
  zeroed = false;
  haveTarget = false;
  const bool toward = HOME_FROM_PX1_SIDE;   // ทิศสุดท้ายที่เข้าหา PX2 (true = ทางบวก)
  const bool away   = !toward;
  RunResult r;

  // ขั้น 1: พาไปอยู่ฝั่ง "ก่อนถึง" PX2
  if (isOn(PIN_PX2)) {
    r = runUntil(away, PIN_PX2, false, HOME_FAST_MM);          // อยู่บน PX2 → ถอยจนดับ
    if (r == STOPPED) { reportStop("homing"); return false; }
    if (r != FOUND) { Serial.println("ERROR: ถอยออกจาก PX2 ไม่ได้"); return false; }
  } else {
    r = runUntil(away, PIN_PX2, true, HOME_FAST_MM);           // ไม่รู้อยู่ฝั่งไหน → วิ่งไปทางถอยก่อน
    if (r == STOPPED) { reportStop("homing"); return false; }
    if (r == FOUND) {
      r = runUntil(away, PIN_PX2, false, HOME_FAST_MM);        // เจอ PX2 = เดิมอยู่อีกฝั่ง → วิ่งผ่านไป
      if (r == STOPPED) { reportStop("homing"); return false; }
      if (r != FOUND) { Serial.println("ERROR: ผ่าน PX2 ไม่ได้"); return false; }
    } else if (r == TIMEOUT) {
      Serial.println("ERROR: ไม่เจอทั้ง PX2 และ limit"); return false;
    }
    // r == HIT_LIMIT → ชน limit ฝั่งถอย = อยู่ถูกฝั่งแล้ว
  }

  // ขั้น 2: วิ่งเข้าหา PX2 (เร็ว)
  r = runUntil(toward, PIN_PX2, true, HOME_FAST_MM);
  if (r == STOPPED) { reportStop("homing"); return false; }
  if (r != FOUND) { Serial.println("ERROR: ไม่เจอ PX2 — เช็ค sensor หรือทิศมอเตอร์"); return false; }

  // ขั้น 3: ถอยออกจน PX2 ดับ แล้วถอยเพิ่มอีกนิด
  r = runUntil(away, PIN_PX2, false, HOME_SLOW_MM);
  if (r == STOPPED) { reportStop("homing"); return false; }
  if (r != FOUND) { Serial.println("ERROR: PX2 ไม่ดับตอนถอย"); return false; }
  applySpeed(HOME_FAST_MM, accelMM);
  movingPositive = away;
  stepper->move(away ? mmToSteps(HOME_BACKOFF_MM) : -mmToSteps(HOME_BACKOFF_MM));
  if (!waitUntilStopped()) { reportStop("homing"); return false; }

  // ขั้น 4: เข้าหา PX2 ช้า ๆ → ได้จุด 0 ที่ตรงเดิมทุกครั้ง
  r = runUntil(toward, PIN_PX2, true, HOME_SLOW_MM);
  if (r == STOPPED) { reportStop("homing"); return false; }
  if (r != FOUND) { Serial.println("ERROR: หา PX2 ไม่เจอตอนเข้าช้า"); return false; }

  // ขั้น 5: ตอนนี้อยู่ตรงจุดที่ PX2 ติด
  //   จุดนี้อยู่ห่างจากจุด 0 ที่ต้องการ = -HOME_OFFSET_MM
  //   → บอก library ว่า "ตอนนี้อยู่ที่ -offset" แล้วสั่งไปที่ 0
  waitEncoderSettle();
  stepper->setCurrentPosition(mmToSteps(-HOME_OFFSET_MM));
  encoder.setCount(lround(-HOME_OFFSET_MM * ENC_COUNTS_PER_MM) * ENC_SIGN);

  // ขั้น 6: เลื่อนไปจุด 0 จริง (ถ้า offset = 0 จะไม่ขยับ)
  applySpeed(HOME_FAST_MM, accelMM);
  movingPositive = (HOME_OFFSET_MM > 0);
  stepper->moveTo(0);
  if (!waitUntilStopped()) { reportStop("homing"); applySpeed(speedMM, accelMM); return false; }
  waitEncoderSettle();

  applySpeed(speedMM, accelMM);
  homed = true;
  Serial.printf("Homed → ตำแหน่ง = 0 mm (ห่างจาก PX2 %+.3f mm)\n", HOME_OFFSET_MM);
  saveState(true);
  return true;
}


// ================================================================
//  10) ทดสอบ 1 รอบมอเตอร์ (คำสั่ง T)
// ================================================================

void testMove(long steps) {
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
  Serial.printf("[TEST] หมุน 1 รอบมอเตอร์ = %ld steps\n", MOTOR_STEPS_PER_REV);
  long c0 = encCount();
  testMove(MOTOR_STEPS_PER_REV);
  if (!stopRequested) testMove(-MOTOR_STEPS_PER_REV);
  Serial.printf("  กลับมาคลาดจากจุดเริ่ม %ld count\n", encCount() - c0);
  Serial.println("  อัตราส่วน ≈ 1.000 = ตั้งค่าถูก | ≈ 0.5 หรือ 2 = MICROSTEP ไม่ตรง DIP | ค่าแปลก ๆ = มีทดรอบหรือสัญญาณรบกวน");
}


// ================================================================
//  11) ตรวจสาย encoder (คำสั่ง E)
// ================================================================
// ใช้ interrupt นับขอบของ A และ B แยกกัน (นอกเหนือจาก PCNT ที่นับตำแหน่งอยู่แล้ว)
// หมุน 1 รอบ ควรได้ A ≈ 1200 และ B ≈ 1200 (600 PPR × ขึ้น+ลง)

void IRAM_ATTR onEdgeA() { edgesA++; }
void IRAM_ATTR onEdgeB() { edgesB++; }

void encoderWiringCheck() {
  if (!edgeCountOn) {
    edgesA = 0; edgesB = 0;
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onEdgeA, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onEdgeB, CHANGE);
    edgeCountOn = true;
    Serial.println("[ENC] เริ่มนับขอบ A/B แล้ว → หมุนแกน (ด้วยมือ หรือ P800) แล้วส่ง E อีกครั้ง");
    return;
  }
  unsigned long a = edgesA, b = edgesB;
  edgesA = 0; edgesB = 0;
  Serial.printf("[ENC] edges A = %lu | edges B = %lu | ระดับตอนนี้ A=%d B=%d\n",
                a, b, digitalRead(PIN_ENC_A), digitalRead(PIN_ENC_B));
  if (a > 20 && b < a / 10)      Serial.printf("  → สาย B ไม่มีสัญญาณ: เช็คสาย/ขา %d/ไฟเลี้ยง encoder\n", PIN_ENC_B);
  else if (b > 20 && a < b / 10) Serial.printf("  → สาย A ไม่มีสัญญาณ: เช็คสาย/ขา %d/ไฟเลี้ยง encoder\n", PIN_ENC_A);
  else if (a == 0 && b == 0)     Serial.println("  → ไม่มีสัญญาณทั้ง 2 สาย: แกนไม่ได้หมุน หรือ encoder ไม่ได้ไฟเลี้ยง");
  else                           Serial.println("  → ทั้ง 2 สายมีสัญญาณ (นับใหม่จาก 0 แล้ว)");
}


// ================================================================
//  12) แสดงผล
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
  Serial.printf("  Homed:   %s%s\n", homed ? "yes" : "NO", (!homed && zeroed) ? " (ตั้ง 0 ด้วย Z)" : "");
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
  Serial.println("  <cm>       ไปที่ตำแหน่ง (cm) จาก home  เช่น 2.5 หรือ 0");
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
  Serial.println("  E          ตรวจสาย encoder");
  Serial.println();
}

// สรุปผลตอนมอเตอร์เพิ่งหยุด (เรียกจาก loop)
void finishMove() {
  waitEncoderSettle();
  long pos = stepper->getCurrentPosition();
  long cnt = encCount();

  if (logStarted) {
    Serial.print("[จุดสุดท้าย] ");
    printReport(pos, cnt);
    Serial.println("-------------------");
    logStarted = false;
  }
  Serial.println("เสร็จ");

  if (haveTarget) {
    float tgtMM = stepsToMM(moveTarget);
    float encMM = cnt / ENC_COUNTS_PER_MM;
    Serial.printf("  เป้า: %.3f mm | ถึงจริง (encoder): %.3f mm | step error: %ld | count error: %ld | error: %+.3f mm\n",
                  tgtMM, encMM, pos - moveTarget, cnt - stepsToCount(moveTarget), encMM - tgtMM);
    if (pos != moveTarget) Serial.println("  → ไปไม่ถึงเป้า (X / STOP / limit)");
    haveTarget = false;
  }
  printPosition();
  lastCount = cnt;
  saveState(false);
}


// ================================================================
//  13) รับคำสั่งจาก Serial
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

  // ----- ตัวเลขล้วน = ไปที่ตำแหน่ง cm จาก home: "2.5", "0", "-1.2", ".5" -----
  char first = line.charAt(0);
  if (isdigit(first) || first == '-' || first == '+' || first == '.') {
    gotoCm(line.toFloat());
    return;
  }

  char cmd = toupper(first);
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
      zeroed = true;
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

    case 'E':
      encoderWiringCheck();
      break;

    default:
      Serial.println("ไม่รู้จักคำสั่ง");
      printHelp();
  }
}


// ================================================================
//  14) setup / loop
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
