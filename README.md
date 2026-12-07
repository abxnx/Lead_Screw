# Lead Screw Linear Stage — Cucumber RS (ESP32-S2)

2102633 Special Problems in Electrical Engineering III (Mechatronics) — 1/2026
Department of Electrical Engineering, Faculty of Engineering, Chulalongkorn University
อาจารย์ผู้สอน: ณัทกร เกษมสําราญ

ระบบแกนเชิงเส้นแบบ lead screw ควบคุมตำแหน่งด้วยบอร์ด Cucumber RS (ESP32-S2) ใช้สเต็ปเปอร์มอเตอร์ NEMA17 (17HS3401-A) + ไดรเวอร์ TB6600, rotary encoder HN3806-AB-600N ที่ปลาย lead screw และ proximity sensor SN04-N 3 ตัว (limit ซ้าย / home / limit ขวา) ผ่านโมดูล DST-1R4P-N

## สมาชิก

| ชื่อ | บทบาท |
|---|---|
| Chalemkriet Wongprasit | สร้าง Git รวบรวมโค้ด จัดหมวดหมู่เอกสาร merge ทุกส่วนเข้าด้วยกัน |
| Nattanon Wannasiri | หัวหน้ากลุ่ม ดูแลการต่อฮาร์ดแวร์ เขียนโค้ด Encoder และ Interrupt จัดทำรายงาน |
| Chayapat Osananon | โค้ด Encoder ตรวจความปลอดภัยของระบบไฟ รวมโค้ด encoder + stepper จัดทำรายงาน |
| Jirayu Puangwassana | ฮาร์ดแวร์ calibrate stepper/encoder โค้ด stepper ดูแล EN จัดทำรายงาน |
| Metheewat Monthatip | ฮาร์ดแวร์ ภารกิจพิเศษ ESP-NOW สไลด์นำเสนอ |
| Matawin Poolperm | กราฟเรียลไทม์ของ ESP-NOW สไลด์นำเสนอ |

ภารกิจพิเศษ ESP-NOW ทำโดย Metheewat และ Matawin ร่วมกัน การ commit ใน git อยู่ภายใต้บัญชี `metheewatmm` บัญชีเดียว รายละเอียดอยู่ใน `docs/03_roles.md`

## โครงสร้าง repository

| พาธ | เนื้อหา |
|---|---|
| `firmware/lead_screw/` | firmware ของ Slave (Cucumber RS) แยกโมดูล: `config.h`, `state_machine`, `position`, `sensors`, `storage`, `motion`, `homing`, `report`, `ui`, `espnow_link`, `protocol.h`, `lead_screw.ino` |
| `firmware/master/` | firmware ของ Master (ESP32) สำหรับสั่งงานไร้สายผ่าน ESP-NOW |
| `tools/term.py` | แทน Serial Monitor: ส่งคำสั่ง บันทึก CSV พล็อตสด |
| `tools/analyze_log.py` | สรุปสถิติ log (X5) |
| `data/` | ข้อมูลดิบจากการทดสอบ |
| `docs/` | เอกสาร Design Review, test plan, roles, risk, calibration, ESP-NOW |
| `archive/` | โค้ดรุ่นก่อนหน้า (ไม่ใช้ build) |
| `platformio.ini` | การ build ด้วย PlatformIO |

## Pin Map

| สัญญาณ | GPIO | หมายเหตุ |
|---|---|---|
| PUL | 10 | PUL+ ไป TB6600 |
| DIR | 11 | DIR+ ไป TB6600 |
| ENA | 14 | ENA+ ไป TB6600, LOW = enable |
| PX1 (limit ซ้าย / ค่าลบ) | 37 | SN04-N ผ่าน DST-1R4P-N |
| PX2 (home) | 38 | SN04-N ผ่าน DST-1R4P-N |
| PX3 (limit ขวา / ค่าบวก) | 39 | SN04-N ผ่าน DST-1R4P-N |
| Encoder A | 13 | ผ่าน PC817/EL817 + pull-up 4.7 kΩ |
| Encoder B | 12 | ผ่าน PC817/EL817 + pull-up 4.7 kΩ |
| STOP | 9 | สวิตช์ NC ลง GND, interrupt |

## ค่าคาลิเบรต

| ค่า | ผล |
|---|---|
| Lead (L) | 4 mm/รอบ |
| Microstep | 4 (S1=OFF, S2=ON, S3=OFF) → 800 step/รอบ |
| กระแส TB6600 | 1.2 A (S4=ON, S5=OFF, S6=ON) |
| steps/mm | 200 |
| counts/mm | 600 (encoder 600 PPR, x4) |
| HOME_OFFSET_MM | 1.7 |
| Soft limit | −80 ถึง +80 mm |
| ความเร็วสูงสุด | 30 mm/s |
| เกณฑ์แจ้งเตือนสเต็ปหาย | 0.5 mm |

ค่าทั้งหมดอยู่ใน `firmware/lead_screw/config.h`

## Build และอัปโหลด

**Arduino IDE** — เลือกบอร์ด ESP32S2 Dev Module, เปิด `Tools → USB CDC On Boot: Enabled`, ติดตั้งไลบรารี FastAccelStepper และ ESP32Encoder ผ่าน Library Manager แล้วเปิด `firmware/lead_screw/lead_screw.ino` (Master: `firmware/master/master.ino` บอร์ด ESP32 Dev Module)

**PlatformIO**
```
pio run -e slave -t upload      # Cucumber RS
pio run -e master -t upload     # Master
pio device monitor -b 115200
```

## คำสั่ง

เปิด Serial 115200 baud, line ending = Newline พิมพ์ `help` เพื่อดูรายการ

| คำสั่ง | ความหมาย |
|---|---|
| `home` / `H` | homing ไป PX2 (ต้องทำก่อนเคลื่อนที่ และหลัง STOP/FAULT ทุกครั้ง) |
| `move <mm>` / `G <mm>` | ไปยังตำแหน่ง (mm) |
| `M <mm>` | เลื่อนจากตำแหน่งปัจจุบัน |
| `P <steps>` | เลื่อนตาม step ดิบ |
| `speed <mm/s>` / `V` | ตั้งความเร็ว |
| `accel <mm/s²>` / `A` | ตั้งความเร่ง |
| `stop` / `X` | หยุดตามทางลาด |
| `status` / `S` | แสดงสถานะ |
| `sensors` | ค่า PX1/PX2/PX3 และปุ่ม STOP |
| `Z` | ตั้งตำแหน่งปัจจุบันเป็น 0 |
| `L` | เปิด/ปิด log ทุก 0.5 cm |
| `O` | คาลิเบรตจุด 0 (หลัง H) |
| `W` / `R` / `C` | บันทึก / ดู / ลบ ค่าใน flash |
| `T` | ทดสอบ ±1 รอบมอเตอร์ |
| `N` | Enable / Disable มอเตอร์ |

## State machine

IDLE → HOMING → READY ⇄ MOVING และ FAULT เมื่อกด STOP, ชน limit, |encoder − คำสั่ง| > 0.5 mm หรือ homing ล้มเหลว ออกจาก FAULT ได้ด้วย `home` เท่านั้น รายละเอียดใน `docs/01_design_review.md`

## ESP-NOW (X3) และกราฟเรียลไทม์ (X5)

Master ส่งคำสั่งข้อความไปยัง Slave ผ่าน MAC address, Slave ส่ง ACK และ telemetry ทุก 10 ms, Slave หยุดเองเมื่อขาดสัญญาณเกิน 1000 ms
```
python tools/term.py /dev/ttyUSB0      # พอร์ตของ Master, log ไปที่ data/logs/
```
รายละเอียดใน `docs/06_espnow.md`

## ผลการทดสอบ

สรุป T1–T7, X3, X5 อยู่ใน `docs/02_test_plan.md` ข้อมูลดิบอยู่ใน `data/`

## ไลบรารีและแหล่งที่มา

| ไลบรารี | ผู้พัฒนา | ใช้ทำอะไร |
|---|---|---|
| [FastAccelStepper](https://github.com/gin66/FastAccelStepper) | gin66 | สร้างพัลส์ stepper พร้อม ramp |
| [ESP32Encoder](https://github.com/madhephaestus/ESP32Encoder) | Kevin Harrington (madhephaestus) | นับ encoder ด้วย PCNT |
| Preferences, WiFi, esp_now | Arduino-ESP32 core (Espressif) | เก็บค่าใน NVS, ESP-NOW |
| pyserial, matplotlib | PyPI | `tools/term.py` |

## เอกสาร

| ไฟล์ | เนื้อหา |
|---|---|
| `docs/01_design_review.md` | คำตอบคำถามออกแบบ 8 ข้อ |
| `docs/02_test_plan.md` | T1–T7 และส่วนขยาย |
| `docs/03_roles.md` | บทบาทและลำดับงาน |
| `docs/04_risk_register.md` | ความเสี่ยง |
| `docs/05_calibration.md` | การสอบเทียบ |
| `docs/06_espnow.md` | ESP-NOW |
| `docs/07_theory_comparison.md` | เทียบผลวัดกับทฤษฎี |
