#pragma once
#include "flight.h"
bool imuBegin(void (*isr)(void*));                 // BMI270: 1600 Hz, +-2000 deg/s, +-8 g, data-ready pulse on INT1
bool imuRead(Vec3& gyro, Vec3& acc);               // body axes (forward, left, up), rad/s and m/s^2
bool baroBegin(); bool baroRead(float& pascal, float& celsius);
void motorsBegin(); void motorsWrite(const float duty[4]); void motorsOff();
void buzzerBegin(); void buzzer(int hz, int volume);
void ledWrite(uint32_t front, uint32_t rear);      // 0xRRGGBB
