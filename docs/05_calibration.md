# การสอบเทียบ (Calibration Log)

ผู้รับผิดชอบหลัก: Jirayu Puangwassana

## ค่า L (ระยะ lead ของ lead screw)
สั่ง 8,000 step (10 รอบ) แล้ววัดระยะจากสเกล ยืนยันด้วย encoder

| ครั้งที่ | จำนวนรอบ | ระยะที่วัดได้ (mm) | L (mm/รอบ) |
|---|---|---|---|
| 1 | 10 | 40 | 4 |

L ที่ใช้: 4 mm/รอบ (`LEAD_MM_PER_REV` ใน `firmware/lead_screw/config.h`)

## TB6600
- Microstep 4: S1=OFF, S2=ON, S3=OFF → 800 pulse/rev
- กระแส 1.2 A: S4=ON, S5=OFF, S6=ON

## ค่าที่ใช้
```
steps/mm  = (200 * 4) / 4 = 200
counts/mm = (600 * 4) / 4 = 600     (encoder 600 PPR, x4 = 2,400 count/รอบ)
```

| ค่า | ผล |
|---|---|
| steps/mm | 200 |
| counts/mm | 600 |
| encoder 10 รอบ | ≈ 24,000 count |
| HOME_OFFSET_MM | 1.7 |
| soft limit | −80 ถึง +80 mm |
| เกณฑ์แจ้งเตือนสเต็ปหาย | 0.5 mm |

## ยืนยันผลด้วยการวัดจริง
| ระยะเป้าหมาย (mm) | จำนวน step ที่สั่ง | ระยะจริงที่วัดได้ (mm) | ค่าคลาดเคลื่อน |
|---|---|---|---|
| 40 | 8,000 | 40 | 0 |

ความถูกต้องของตำแหน่งตลอดช่วง −80 ถึง 80 mm: ดู T2 ใน `02_test_plan.md`
