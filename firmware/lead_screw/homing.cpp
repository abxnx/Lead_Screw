#include "homing.h"
#include "config.h"
#include "runtime.h"
#include "position.h"
#include "sensors.h"
#include "motion.h"
#include "storage.h"
#include "report.h"
#include "state_machine.h"

// ผลลัพธ์ของขั้นตอน homing
enum HomeResult { H_FOUND, H_LIMIT, H_TIMEOUT, H_STOPPED, H_NEED_SEARCH };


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

static bool homeFail(const char* msg) {
  if (msg) Serial.println(msg);
  else     reportStop("homing");
  applySpeed(speedMM, accelMM);
  enterFault("homing ไม่สำเร็จ");
  return false;
}

bool homePX2() {
  if (stopPressedNow()) {
    Serial.println("[STOP] ปุ่มยังถูกกดอยู่ → ปล่อยปุ่มก่อน");
    return false;
  }
  setState(SystemState::HOMING);
  stepLossAlert = false;
  if (!motorEnabled) setMotorEnabled(true);      // หลัง STOP มอเตอร์ Disable อยู่ → H Enable ให้เอง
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
  setState(SystemState::READY);
  Serial.printf("Homed → ตำแหน่ง = 0 mm (ห่างจากขอบ PX2 %+.3f mm) | encoder = %ld count\n",
                HOME_OFFSET_MM, encCount());
  saveState(true);
  return true;
}
