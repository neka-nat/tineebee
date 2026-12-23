#include "protocol.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
bool parseStick(const uint8_t* d, size_t n, Stick& s) {
  if (n != 8 || d[0] != 'T') return false;
  uint8_t sum = 0; for (int i = 0; i < 7; i++) sum += d[i]; if (sum != d[7]) return false;
  auto f = [&](int i) { float v = (int8_t)d[i] / 100.0f; return v > 1 ? 1.0f : (v < -1 ? -1.0f : v); };
  s.sport = d[1] & 1; s.fwd = f(2); s.left = f(3); s.up = f(4); s.yaw = f(5); return true;
}
bool parseCommand(const char* s, size_t n, Command& c) {
  static const struct { const char* name; Cmd id; } T[] = {{"takeoff", Cmd::TAKEOFF}, {"land", Cmd::LAND}, {"kill", Cmd::KILL}, {"level", Cmd::LEVEL}, {"motor", Cmd::MOTOR}, {"flowcal", Cmd::FLOWCAL}, {"speed", Cmd::SPEED}, {"height", Cmd::HEIGHT}, {"fence", Cmd::FENCE}, {"mode1", Cmd::MODE1}, {"flipcam", Cmd::FLIPCAM}, {"volume", Cmd::VOLUME}, {"password", Cmd::PASSWORD}, {"flowusb", Cmd::FLOWUSB}, {"reset", Cmd::RESETSET}};
  char b[96]; if (n == 0 || n >= sizeof b) return false;
  memcpy(b, s, n); b[n] = 0; char* eq = strchr(b, '='); if (eq) *eq++ = 0;
  for (auto& t : T) if (!strcmp(b, t.name)) { c = Command(); c.id = t.id; if (eq) { c.value = strtof(eq, nullptr); strncpy(c.text, eq, sizeof c.text - 1); } return c.value == c.value; }
  return false;
}
int telemetryJson(char* o, size_t cap, const FlightTelemetry& t, const Sys& s, const FlightParams& p, bool still) {
  return snprintf(o, cap, "{\"st\":%d,\"ev\":%d,\"h\":%.2f,\"r\":%.1f,\"p\":%.1f,\"y\":%.0f,\"x\":%.2f,\"yy\":%.2f,\"v\":%.2f,\"b\":%d,\"hold\":%d,\"thr\":%d,\"imu\":%d,\"baro\":%d,\"flow\":%d,\"cam\":%d,\"usb\":%d,\"pilot\":%d,\"sim\":%d,\"still\":%d,\"rng\":%.2f,\"fx\":%.2f,\"fy\":%.2f,\"proto\":%d,\"hz\":%d,\"cal\":%d,\"spd\":%.2f,\"max\":%.1f,\"fence\":%.1f,\"m1\":%d,\"flip\":%d,\"vol\":%d,\"mt\":%d,\"pic\":%d}",
    (int)t.state, (int)t.event, t.height, t.roll * 57.2958f, t.pitch * 57.2958f, t.yaw * 57.2958f, t.pos.x, t.pos.y, s.vbat, s.batPct, t.posHold, (int)(t.thrustRatio * 100), s.imu, s.baro, s.flow, s.cam, s.usb, s.pilot, s.sim, still, s.range, s.flowX, s.flowY, s.flowProto, s.loopHz, s.calStep, p.maxSpeed, p.maxHeight, p.fence, s.mode1, s.flipCam, s.volume, s.testMotor, s.pic);
}
int batteryPercent(float v, float load) {
  static const float V[] = {3.45f, 3.62f, 3.70f, 3.76f, 3.82f, 3.90f, 4.00f, 4.10f, 4.18f}, P[] = {0, 10, 20, 35, 50, 65, 80, 93, 100};
  v += 0.45f * load * load; if (v <= V[0]) return 0;      // approximate voltage drop of the battery and the connector under load
  for (int i = 1; i < 9; i++) if (v < V[i]) return (int)(P[i - 1] + (P[i] - P[i - 1]) * (v - V[i - 1]) / (V[i] - V[i - 1]));
  return 100;
}
