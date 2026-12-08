/*
  Lead-screw MASTER — ESP32 ตัวไหนก็ได้ (ต่อแค่ USB กับคอม)
  ==========================================================
    คอม --(ข้อความคำสั่ง)--> master --ESP-NOW--> slave --> handleCommand() เดิม
    คอม <--(บรรทัด D/A/E/I)-- master <--ESP-NOW-- slave (telemetry ทุก 10 ms)

  คำสั่งพิมพ์เหมือน Serial Monitor ของ slave เลย: G 25 | M -5 | V 10 | A 50 | H | X | Z | S
  master ไม่ตีความคำสั่ง แค่ส่งข้อความต่อ (ยาวไม่เกิน 39 ตัวอักษร)

  บรรทัดที่ master พิมพ์ออก (plot.py อ่าน):
    D,t_ms,seq,target_mm,cmd_mm,enc_mm,flags   telemetry
    A,seq,<คำสั่ง>                             slave ได้รับคำสั่งแล้ว
    E,...                                      ส่งไม่ถึง / link หลุด
    I,...                                      ข้อมูลทั่วไป

  Arduino-ESP32 core 3.x (รองรับ 2.x ด้วย)
*/
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include "protocol.h"

uint8_t SLAVE_MAC[6] = {0x68, 0x67, 0x25, 0x26, 0x3D, 0x28};   // MAC ของ slave (ดูได้จาก Serial ของ slave ตอนบูต)

const uint32_t SERIAL_BAUD    = 115200;
const uint32_t ACK_TIMEOUT_MS = 30;
const uint8_t  MAX_TRIES      = 4;
const uint32_t HB_PERIOD_MS   = 200;   // ต้องสั้นกว่า LINK_TIMEOUT_MS ของ slave
const uint32_t LINK_WARN_MS   = 300;   // ไม่ได้ telemetry นานเกินนี้ = link หลุด

// ----- ปุ่มหยุดฉุกเฉินที่ Master -----
// สวิตช์แบบ NC ต่อ GPIO 4 กับ GND (ใช้ pull-up ภายใน) เหมือนปุ่ม STOP ของ slave
// สายขาด/ปุ่มกด = HIGH → ถือว่าหยุดฉุกเฉิน (fail-safe)
const int      PIN_ESTOP        = 4;
const bool     USE_ESTOP_BTN    = true;    // ถ้ายังไม่ได้ต่อปุ่มที่ master ให้ตั้ง false (ไม่งั้น NC ที่ไม่ได้ต่อจะถือว่ากดค้าง)
const bool     ESTOP_NC         = true;
const uint32_t ESTOP_RETRY_MS   = 10;     // ส่งซ้ำทุก 10 ms จนกว่า slave จะ ACK
const uint32_t ESTOP_GIVEUP_MS  = 3000;
const uint32_t ESTOP_HOLDOFF_MS = 300;    // หลังปล่อยปุ่ม รอสักครู่ก่อนรับคำสั่งใหม่

struct RxItem { uint8_t len; uint8_t data[FRAME_MAX_LEN]; };
QueueHandle_t rxQ;
volatile uint32_t rxDropped = 0;

struct Pending { bool active; CmdFrame f; uint32_t tSent; uint8_t tries; };
Pending  pend = {};
uint32_t txSeq;
uint32_t lastTxMs = 0, lastSlaveMs = 0;
bool     linkUp = false;

bool     estopHeld = false;          // ปุ่มบน master กดอยู่
bool     estopPend = false;          // ยังรอ ACK ของ MSG_ESTOP
uint32_t estopSeq = 0, estopFirstMs = 0, estopLastTx = 0, estopHoldUntil = 0;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t* info, const uint8_t* d, int len) {
  const uint8_t* mac = info->src_addr;
#else
void onRecv(const uint8_t* mac, const uint8_t* d, int len) {
#endif
  if (memcmp(mac, SLAVE_MAC, 6) != 0) return;
  if (len <= 0 || len > FRAME_MAX_LEN) return;
  RxItem it;
  it.len = len;
  memcpy(it.data, d, len);
  if (xQueueSend(rxQ, &it, 0) != pdTRUE) rxDropped++;   // callback: copy แล้วจบ
}

void txFrame(const void* p, size_t n) {
  esp_now_send(SLAVE_MAC, (const uint8_t*)p, n);
  lastTxMs = millis();
}

// ส่งหยุดฉุกเฉินไป slave (ซ้ำจนได้ ACK) และยกเลิกคำสั่งที่ค้างรอ ACK
void sendEstop(const char* why) {
  pend.active = false;
  Hdr h;
  estopSeq = ++txSeq;
  hdrInit(h, MSG_ESTOP, estopSeq);
  estopPend = true;
  estopFirstMs = estopLastTx = millis();
  txFrame(&h, sizeof h);
  Serial.printf("I,ESTOP sent (%s)\n", why);
}

void sendCmd(const char* text) {
  if (estopHeld || millis() < estopHoldUntil) { Serial.println("E,ESTOP_ACTIVE"); return; }
  if (pend.active) Serial.printf("I,seq %lu superseded\n", (unsigned long)pend.f.h.seq);
  memset(&pend.f, 0, sizeof pend.f);
  hdrInit(pend.f.h, MSG_CMD, ++txSeq);
  strncpy(pend.f.text, text, CMD_TEXT_MAX - 1);
  pend.active = true;
  pend.tries  = 1;
  pend.tSent  = millis();
  txFrame(&pend.f, sizeof pend.f);
}

void pollSerial() {
  static char line[CMD_TEXT_MAX];
  static uint8_t n = 0;
  static bool tooLong = false;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch != '\n') {
      if (n < sizeof(line) - 1) line[n++] = ch; else tooLong = true;
      continue;
    }
    line[n] = 0;
    if (tooLong)  Serial.println("E,TOO_LONG");
    else if (n && strcasecmp(line, "ESTOP") == 0) sendEstop("serial");
    else if (n)   sendCmd(line);
    n = 0; tooLong = false;
  }
}

void handleRx(const RxItem& it) {
  uint8_t type;
  if (!frameValid(it.data, it.len, type)) return;
  lastSlaveMs = millis();
  if (!linkUp) { linkUp = true; Serial.println("I,link up"); }

  if (type == MSG_TELEM) {
    TelemFrame f;
    memcpy(&f, it.data, sizeof f);
    char line[80];
    formatTelemLine(line, sizeof line, f);
    Serial.print(line);
  } else if (type == MSG_ACK) {
    AckFrame a;
    memcpy(&a, it.data, sizeof a);
    if (estopPend && a.h.seq == estopSeq) {
      estopPend = false;
      Serial.printf("A,%lu,ESTOP\n", (unsigned long)a.h.seq);
    } else if (pend.active && a.h.seq == pend.f.h.seq) {
      pend.active = false;
      Serial.printf("A,%lu,%s\n", (unsigned long)a.h.seq, pend.f.text);
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);
  rxQ = xQueueCreate(32, sizeof(RxItem));
  pinMode(PIN_ESTOP, INPUT_PULLUP);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("E,ESPNOW_INIT_FAILED");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, SLAVE_MAC, 6);
  p.channel = 0;
  p.encrypt = false;
  if (esp_now_add_peer(&p) != ESP_OK) Serial.println("E,ADD_PEER_FAILED");

  txSeq = esp_random();   // กัน slave มองคำสั่งแรกหลัง master รีบูตว่าเป็นของซ้ำ
  Serial.printf("I,master MAC %s\n", WiFi.macAddress().c_str());
}

bool estopPressedNow() {
  if (!USE_ESTOP_BTN) return false;
  return digitalRead(PIN_ESTOP) == (ESTOP_NC ? HIGH : LOW);
}

void pollEstop() {
  static uint8_t releaseCount = 0;
  if (estopPressedNow()) {
    releaseCount = 0;
    if (!estopHeld) {                       // กด: ส่งทันทีไม่ debounce (ปลอดภัยไว้ก่อน)
      estopHeld = true;
      sendEstop("button");
    }
  } else if (estopHeld) {
    if (++releaseCount >= 20) {             // ปล่อย: ต้องนิ่งประมาณ 20 ms ก่อนยอมรับ
      estopHeld = false;
      estopHoldUntil = millis() + ESTOP_HOLDOFF_MS;
      Serial.println("I,ESTOP released — สั่ง H เพื่อ home ใหม่");
    }
  }
  uint32_t now = millis();
  if (estopPend && now - estopLastTx >= ESTOP_RETRY_MS) {
    if (now - estopFirstMs > ESTOP_GIVEUP_MS) {
      estopPend = false;
      Serial.println("E,ESTOP_NO_ACK");
    } else {
      Hdr h;
      hdrInit(h, MSG_ESTOP, estopSeq);
      estopLastTx = now;
      txFrame(&h, sizeof h);
    }
  }
}

void loop() {
  pollEstop();
  pollSerial();

  RxItem it;
  while (xQueueReceive(rxQ, &it, 0) == pdTRUE) handleRx(it);

  uint32_t now = millis();

  if (pend.active && now - pend.tSent >= ACK_TIMEOUT_MS) {      // ไม่ได้ ACK → ส่งซ้ำ seq เดิม
    if (pend.tries < MAX_TRIES) {
      pend.tries++;
      pend.tSent = now;
      txFrame(&pend.f, sizeof pend.f);
    } else {
      Serial.printf("E,NO_ACK,%s\n", pend.f.text);
      pend.active = false;
    }
  }

  if (now - lastTxMs >= HB_PERIOD_MS) {                         // heartbeat
    Hdr h;
    hdrInit(h, MSG_HB, 0);
    txFrame(&h, sizeof h);
  }

  if (linkUp && now - lastSlaveMs > LINK_WARN_MS) {
    linkUp = false;
    Serial.println("E,LINK_DOWN");
  }

  static uint32_t reported = 0;
  if (rxDropped != reported) {
    reported = rxDropped;
    Serial.printf("I,rx queue overflow total=%lu\n", (unsigned long)reported);
  }

  delay(1);   // ให้ IDLE task ได้รัน (กัน WDT)
}
