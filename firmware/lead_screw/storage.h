#pragma once
// =====================================================================
// storage.h — เก็บ/โหลดตำแหน่ง ความเร็ว ความเร่ง ลง flash (Preferences / NVS)
// ผู้รับผิดชอบหลัก: Jirayu
// =====================================================================
void storageInit();                 // เปิด namespace, โหลดตำแหน่ง/ความเร็ว/ความเร่งที่บันทึกไว้
void saveState(bool force);         // force = true → เขียนแม้ค่าไม่เปลี่ยน
void loadState();
void printSaved();
void clearSaved();
