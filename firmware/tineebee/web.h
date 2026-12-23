#pragma once
#include "protocol.h"
// implemented in tineebee.ino
extern void onStick(const Stick& s); extern void onCommand(const Command& c, char* reply, size_t cap); extern int telemetry(char* out, size_t cap, bool pilot); extern bool cameraReady(); extern bool isFlying();
bool webBegin(); uint32_t picturesSent(); void webLoop(); bool wifiBegin(const char* password, char* ssidOut, size_t cap); int wifiClients(); bool cameraBegin(bool flip); void cameraFlip(bool flip);
