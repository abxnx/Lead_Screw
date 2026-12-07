#!/usr/bin/env python3
"""สรุปสถิติจากไฟล์ log ของ term.py (X5): จำนวนตัวอย่าง, ที่หาย, คาบเฉลี่ย, error สูงสุด
   python tools/analyze_log.py data/X5_logged_positions.csv"""
import csv
import statistics as st
import sys

rows = list(csv.DictReader(open(sys.argv[1], newline='')))
seq = [int(r['seq']) for r in rows]
t = [int(r['t_ms']) for r in rows]
err = [abs(float(r['cmd_mm']) - float(r['enc_mm'])) for r in rows]
exp = seq[-1] - seq[0] + 1
dt = [b - a for a, b in zip(t, t[1:])]
print(f'samples        {len(rows)} / {exp} expected  (lost {exp-len(rows)} = {100*(exp-len(rows))/exp:.2f}%)')
print(f'interval       mean {st.mean(dt):.2f} ms  sd {st.pstdev(dt):.2f} ms')
print(f'|cmd-enc|      max {max(err):.3f} mm  mean {st.mean(err):.3f} mm')
print(f'range          {min(float(r["enc_mm"]) for r in rows):.1f} .. {max(float(r["enc_mm"]) for r in rows):.1f} mm')
