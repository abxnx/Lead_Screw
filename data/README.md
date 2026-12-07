# ข้อมูลดิบ

| ไฟล์ | เนื้อหา |
|---|---|
| `T1_homing_repeatability.csv` | home 10 ครั้ง: ตำแหน่งเริ่ม, encoder (counts, mm), สเกล, ผลต่างจากค่าเฉลี่ย |
| `T2_position_accuracy.csv` | 5 เป้าหมาย × 2 ทิศ × 3 ครั้ง: encoder, สเกล, error |
| `T3_speed_accuracy.csv` | 3 ความเร็ว × 3 ครั้ง ระยะ 80 mm accel 20 mm/s²: เวลา, ความเร็วเฉลี่ย, error |
| `T4_travel_limits.csv` | สั่งเกิน soft limit และเข้าหา limit sensor: ตำแหน่งหยุด, ระยะเลยเซนเซอร์, ระยะเหลือถึงปลายแกน (soft limit ตอนทดสอบ ±100 mm) |
| `T5_step_loss_detection.csv` | สเต็ปหายแบบควบคุม 6 ครั้ง + วิ่งปกติ 2 ครั้ง |
| `T6_estop.csv` | กดปุ่ม STOP ขณะ MOVING 30 mm/s (5 ครั้ง) และ HOMING (5 ครั้ง) |
| `T7_endurance.csv` | 20 รอบ −80 ↔ 80 mm: ตำแหน่งปลาย A, คลาดสะสม, อุณหภูมิมอเตอร์ |
| `T1_T7_summary.csv` | สรุปผล T1–T7 |
| `X5_logged_positions.csv` | telemetry 100 Hz จาก `term.py` 16,999 ตัวอย่าง (t_ms, seq, target_mm, cmd_mm, enc_mm, flags) |
| `logs/` | log อื่นจาก `term.py` ระหว่างทดสอบ |

สถิติ X5: `python tools/analyze_log.py data/X5_logged_positions.csv`
