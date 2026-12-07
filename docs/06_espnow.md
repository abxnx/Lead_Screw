# ESP-NOW (X3) และ telemetry (X5)

ทำโดย Metheewat Monthatip และ Matawin Poolperm ร่วมกัน (Metheewat: การสื่อสารและการนำ logic คำสั่งหลักมาใช้, Matawin: กราฟเรียลไทม์) การ commit อยู่ภายใต้บัญชี `metheewatmm`

## สถาปัตยกรรม
```
PC (term.py) ⇄ USB ⇄ Master (ESP32) ⇄ ESP-NOW ⇄ Slave (Cucumber RS) → handleCommand()
```
- Master: `firmware/master/master.ino` รับข้อความจาก Serial ส่งเป็น `MSG_CMD`, ส่ง heartbeat ทุก 200 ms, ส่งต่อ ACK และ telemetry เป็นบรรทัด `D,...` ทาง Serial
- Slave: `firmware/lead_screw/espnow_link.cpp` ส่งข้อความเข้า `handleCommand()` ตัวเดียวกับ Serial, ตอบ ACK, ส่ง telemetry ทุก 10 ms จาก FreeRTOS task
- การจับคู่: Master ระบุ MAC ของ Slave ใน `SLAVE_MAC` (Slave พิมพ์ MAC ของตัวเองตอนบูต)

## โปรโตคอล (`protocol.h`, PROTO_VER 2)
| ข้อความ | ทิศทาง | เนื้อหา |
|---|---|---|
| `MSG_CMD` | Master → Slave | ข้อความคำสั่ง เช่น `move 25` |
| `MSG_HB` | Master → Slave | heartbeat ทุก 200 ms |
| `MSG_ACK` | Slave → Master | ตอบทุกคำสั่ง (seq เดียวกัน) |
| `MSG_TELEM` | Slave → Master | เวลา, seq, เป้าหมาย, คำสั่ง, encoder, flags ทุก 10 ms |

Flags: `0x01` RUNNING, `0x02` HOMED, `0x04` FAULT, `0x08` STEPLOSS

## ความน่าเชื่อถือ
- Master ส่งคำสั่งซ้ำสูงสุด 4 ครั้ง ครั้งละ 30 ms เมื่อไม่ได้รับ ACK Slave ตัดคำสั่งซ้ำด้วย seq
- Slave ไม่ได้รับ heartbeat/คำสั่งเกิน 1000 ms → สั่ง `stop`

## term.py
```
python tools/term.py <port>     # terminal + กราฟ (cmd/enc/error)
python tools/term.py <port> --no-plot
```
`/log` เริ่มไฟล์ CSV ใหม่ใน `data/logs/` (คอลัมน์ t_ms, seq, target_mm, cmd_mm, enc_mm, flags) `/quit` ออก

## ผลทดสอบ
ดู X3 และ X5 ใน `docs/02_test_plan.md`
