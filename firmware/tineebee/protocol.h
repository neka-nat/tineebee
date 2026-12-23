// What the phone and the aircraft say to each other. Shared by the firmware and by the PC simulator.
#pragma once
#include "flight.h"
#include <stddef.h>
struct Stick { float fwd = 0, left = 0, up = 0, yaw = 0; bool sport = false; };
struct Sys {                                         // state of the hardware, shown on the phone
  bool imu = false, baro = false, flow = false, cam = false, usb = false, pilot = true, sim = false;
  float vbat = 0; int batPct = 0; float range = 0, flowX = 0, flowY = 0; int flowProto = 0; int loopHz = 0;
  int calStep = 0;                                   // flow direction wizard: 0 idle, 1 waiting for "forward", 2 forward done, 3 waiting for "left", 4 finished, 9 failed
  bool mode1 = false, flipCam = false; int volume = 1; int testMotor = 0; int pic = 0;      // pic: pictures sent so far (0..999), the page restarts a video that stands still
};
enum class Cmd : uint8_t { NONE, TAKEOFF, LAND, KILL, LEVEL, MOTOR, FLOWCAL, SPEED, HEIGHT, FENCE, MODE1, FLIPCAM, VOLUME, PASSWORD, FLOWUSB, RESETSET };
struct Command { Cmd id = Cmd::NONE; float value = 0; char text[64] = {0}; };
bool parseStick(const uint8_t* d, size_t n, Stick& s);      // binary frame: 'T', flags, fwd, left, up, yaw (int8, +-100), sequence, sum
bool parseCommand(const char* s, size_t n, Command& c);     // text frame: "name" or "name=value"
int telemetryJson(char* out, size_t cap, const FlightTelemetry& t, const Sys& s, const FlightParams& p, bool still);
int batteryPercent(float volts, float load);                // load = mean motor duty 0..1
