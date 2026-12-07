# Lead Screw Linear Stage — Cucumber RS (ESP32-S2)

2102633 Special Problems in Electrical Engineering III (Mechatronics) — 1/2026
Department of Electrical Engineering, Faculty of Engineering, Chulalongkorn University

**ชื่อโครงงาน:** Lead Screw Linear Stage

ระบบแกนเชิงเส้นแบบ lead screw ควบคุมตำแหน่งด้วยบอร์ด Cucumber RS (ESP32-S2)
ใช้สเต็ปเปอร์มอเตอร์ NEMA17 + ไดรเวอร์ TB6600, rotary encoder ที่ปลาย lead screw
และ proximity sensor 3 จุด (home / limit ซ้าย / limit ขวา)

## สารบัญเอกสารในโฟลเดอร์นี้

| ไฟล์ | เนื้อหา |
|---|---|
| `docs/01_design_review.md` | คำตอบคำถามออกแบบ 8 ข้อ สำหรับ Design Review (M1) |
| `docs/02_test_plan.md` | แผนการทดสอบ T1–T7 + ส่วนขยาย |
| `docs/03_roles.md` | ตารางบทบาท, contribution table, log การประชุม |
| `docs/04_risk_register.md` | รายการความเสี่ยง |
| `docs/05_calibration.md` | ค่า L, steps/mm, counts/mm และผลยืนยัน |
| `include/config.h` | **Pin map และค่าคาลิเบรตตัวจริงที่ firmware ใช้** (ต้องตรงกับ Design Review เสมอ) |
| `src/` | โค้ด firmware แยกเป็นโมดูล |
| `data/` | ข้อมูลดิบจากการทดสอบ T1–T7 (CSV ฯลฯ) |

## Pin Map (สรุป — รายละเอียดและเหตุผลอยู่ใน `docs/01_design_review.md`)

| สัญญาณ | GPIO | หมายเหตุ |
|---|---|---|
| PUL | 10 | PUL+ ไป TB6600 |
| DIR | 11 | DIR+ ไป TB6600 |
| ENA | 14 | ENA+ ไป TB6600 (ENA- ลง GND), LOW = Enable / HIGH = Disable — ควบคุมใน `src/motion.cpp` |
| Sensor ซ้าย (limit) | 37 | SN04-N ผ่าน DST-1R4P-N, active-high |
| Sensor กลาง (home) | 38 | SN04-N ผ่าน DST-1R4P-N, active-high |
| Sensor ขวา (limit) | 39 | SN04-N ผ่าน DST-1R4P-N, active-high |
| Encoder A | 12 | OUTA (สีขาว) ผ่าน PC817/EL817 |
| Encoder B | 13 | OUTB (สีเขียว) ผ่าน PC817/EL817 |
| E-Stop | 9 | ขาหนึ่ง -> GPIO9, อีกขา -> GND (internal pull-up, NC switch) |

ห้ามใช้ (ตามข้อ 2.3 ของเอกสารโครงงาน): GPIO0, GPIO45, GPIO46 (strapping),
GPIO19/20 (USB D-/D+), GPIO26 (flash CS), GPIO18 (RGB LED บนบอร์ด),
GPIO40/41 (I2C เซนเซอร์บนบอร์ด) — ใช้ได้เฉพาะเมื่อเข้าใจผลกระทบแล้ว

## ค่าคาลิเบรตที่ใช้จริง

- L (lead, mm/รอบ): `4` — ดู `docs/05_calibration.md`
- Microstep (TB6600): `4` (DIP switch S1=OFF, S2=ON, S3=OFF — ยืนยันจากภาพถ่ายจริง 06/12/2026)
- Peak current (TB6600): `1.2 A` (S4=ON, S5=OFF, S6=ON)
- steps/mm: `200`
- counts/mm: `600`

## วิธี Build / Upload

โปรเจกต์นี้ตั้งเป็น [PlatformIO](https://platformio.org/) project (framework = Arduino)

```bash
# ติดตั้ง PlatformIO (ถ้ายังไม่มี) ผ่าน VS Code extension หรือ pip
pip install platformio

# build
pio run

# upload (ต่อ USB กับ Cucumber RS ก่อน และปิดการจ่ายไฟจาก power module เข้าขา 5V ถ้ายังไม่แน่ใจเรื่องไดโอดกันไฟย้อน)
pio run -t upload

# เปิด serial monitor
pio device monitor -b 115200
```

ถ้าใช้ Arduino IDE แทน: เลือกบอร์ด ESP32S2 ที่ตรงกับ Cucumber RS, คัดลอกไฟล์ใน `src/` และ `include/`
มารวมกันเป็น sketch เดียว (หรือปรับ `#include` path ให้เข้ากับโครงสร้าง Arduino sketch)

## ชุดคำสั่ง Serial (R6)

ส่งทาง Serial Monitor ที่ baud 115200, จบบรรทัดด้วย newline

| คำสั่ง | ความหมาย |
|---|---|
| `home` | เริ่ม homing (ต้องปล่อยปุ่ม STOP ก่อน และต้องทำสำเร็จก่อนถึงจะ `move` ได้) |
| `move <mm>` | สั่งไปตำแหน่งสัมบูรณ์ `<mm>` จากจุด home เช่น `move 50.0` (ต้อง `home` สำเร็จก่อน) |
| `speed <mm/s>` | ตั้งความเร็วที่ใช้ในคำสั่ง `move` ครั้งถัดไป เช่น `speed 10.0` |
| `stop` | หยุดฉุกเฉิน (ซอฟต์แวร์) แล้วเข้าสถานะ FAULT ต้อง `home` ใหม่ก่อนทำงานต่อ |
| `status` | รายงานสถานะปัจจุบัน (state, ตำแหน่งที่สั่ง, ตำแหน่งจริงจาก encoder, กำลังเคลื่อนที่อยู่หรือไม่) |
| `sensors` | (debug) ดูค่าดิบเซนเซอร์ทั้ง 3 ตัว + สถานะปุ่ม STOP |
| `help` | แสดงรายการคำสั่งทั้งหมด |

**ข้อจำกัดสำคัญ:** `home`/`move` เป็น blocking call (รอจนเคลื่อนที่เสร็จทั้งก้อนก่อนตอบกลับ Serial)
ตามจังหวะของเฟิร์มแวร์ต้นฉบับที่ทดสอบฮาร์ดแวร์จริงแล้ว ดังนั้นคำสั่ง `stop` ที่พิมพ์ทาง Serial
จะมีผล **ก่อน** หรือ **หลัง** การเคลื่อนที่เท่านั้น แทรกกลางคันไม่ได้ — ตัวที่หยุดกลางคันได้จริงคือ
ปุ่มฮาร์ดแวร์ (E-stop, GPIO9) ผ่าน interrupt เท่านั้น

## โครงสร้าง state machine (สรุป)

`IDLE → HOMING → READY → MOVING → (กลับ READY หรือเข้า FAULT)`
`FAULT` ต้อง home ใหม่ก่อนจึงจะกลับไปทำงานต่อได้ (ตาม R7)
รายละเอียดเต็ม + แผนภาพ: ดู `docs/01_design_review.md` ข้อ 7

## ไลบรารีและโค้ดจากแหล่งภายนอก

ระบุทุกไลบรารีที่ใช้จริงที่นี่ พร้อมแหล่งที่มา (ข้อกำหนดบังคับของวิชา — ต้องอธิบายได้ว่าทำงานอย่างไร)

| ไลบรารี/โค้ด | เวอร์ชัน | แหล่งที่มา | ใช้ทำอะไร |
|---|---|---|---|
| Arduino core (ESP32) | มากับ platform `espressif32` ใน `platformio.ini` | Arduino-ESP32 (ในตัว PlatformIO) | `digitalRead`/`digitalWrite`/`pinMode`, `attachInterrupt` (ขับ PUL/DIR, อ่านเซนเซอร์, interrupt ของ encoder A/B และปุ่ม STOP) |
| `<math.h>` (C standard library) | มากับ toolchain | มาตรฐานภาษา C | `sqrtf`/`fabsf`/`labs` ใช้คำนวณทางลาดความเร็ว (trapezoidal ramp) ใน `motion.cpp` และเทียบตำแหน่งใน `state_machine.cpp` |

หมายเหตุ: โค้ดชุดนี้ไม่ได้ใช้ไลบรารีภายนอกเพิ่มเติมนอกจาก Arduino core/C standard library
(ของเดิมใน `arduino_code/Leadscrew_Final.ino` มีใช้ `<Preferences.h>` สำหรับบันทึกตำแหน่งลง
flash ข้ามรอบเปิด-ปิดเครื่อง แต่ฟีเจอร์นี้ยังไม่ได้พอร์ตเข้าโมดูล — ไม่ใช่ข้อกำหนดบังคับใน R1-R7)

## แนวทาง Commit / Git

- ทุกคนต้องมี commit ในส่วนที่ตนรับผิดชอบ (ข้อกำหนดการให้คะแนน "คุณภาพโค้ดและ repository")
- ใช้ branch แยกตามโมดูล/บทบาท แล้ว merge เข้า `main` ผ่าน pull request ให้เพื่อนในทีม review
- Tag เวอร์ชันที่ใช้สาธิตจริง: `git tag m2-demo` ก่อน Prototype Demo และ `git tag m3-final` ก่อน Final Presentation
- ก่อนส่งงาน: `git archive` หรือ zip ทั้ง repo (รวมโฟลเดอร์ `.git`) ตามหัวข้อ 9.1 ของเอกสารโครงงาน

```bash
git log --oneline --graph --all   # ตรวจดูว่า commit ของทุกคนขึ้นครบ
```

## Checklist ความปลอดภัยก่อนจ่ายไฟ 12V (สรุปจากหัวข้อ 6)

- [ ] ผู้สอนตรวจผังต่อสายและการต่อจริงใน Design Review แล้ว
- [ ] วัดแรงดันขาเอาต์พุตของ power module ด้วยมัลติมิเตอร์ก่อนต่อเข้าบอร์ดทุกครั้ง
- [ ] ไม่ต่อขา 12V ของ power module เข้า Cucumber RS โดยตรง
- [ ] ตั้งกระแสบน TB6600 ไม่เกินพิกัดของมอเตอร์ (1.2 A)
- [ ] มีคนพร้อมกดปุ่มหยุดฉุกเฉินก่อนทดสอบทุกครั้ง โดยเฉพาะโปรแกรมใหม่ที่ยังไม่เคยรัน
- [ ] ยึดแกนกับโต๊ะมั่นคง ตรวจสกรูคัปปลิ้งทั้งสองฝั่ง
