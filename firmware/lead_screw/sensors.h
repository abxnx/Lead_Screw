#pragma once
// =====================================================================
// sensors.h — proximity sensor 3 ตัว (PX1 / PX2 / PX3) และปุ่ม STOP (interrupt)
// ผู้รับผิดชอบหลัก: Nattanon, Chayapat
// =====================================================================
#include <Arduino.h>

void sensorsInit();                 // ตั้งขา sensor + interrupt ปุ่ม STOP

bool isOn(int pin);                 // sensor ที่ขา pin เจอโลหะหรือไม่
bool limitAhead(bool positive);     // เช็คเฉพาะ limit ฝั่งที่กำลังวิ่งไป
bool stopPressedNow();              // ปุ่ม STOP กำลังถูกกดอยู่หรือไม่
void triggerEmergencyStop();        // ตัด ENA ทันที + ตั้ง stopRequested (เรียกได้จาก interrupt และ callback ESP-NOW)
