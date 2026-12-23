// The simulated aircraft as a shared library: same flight core, same phone protocol as the firmware. Used by sim_server.py.
#define main sim_main
#include "sim.cpp"
#undef main
#include "protocol.h"
struct Drone { Sim s{7}; Sys y; D wiz = 0; bool rep = false; Drone() { y.imu = y.baro = y.flow = y.cam = true; y.sim = true; y.flowProto = 1; y.loopHz = 800; s.link = false; s.F.p.maxSpeed = .6f; } };
extern "C" {
void* tb_new() { return new Drone(); }
void tb_run(void* h, double dt) { Drone& d = *(Drone*)h; D e = d.s.t + dt; while (d.s.t < e) d.s.step(); if (d.s.log.size() > 20000) d.s.log.erase(d.s.log.begin(), d.s.log.begin() + 10000); d.y.vbat = (float)d.s.vb; d.s.P.voc -= dt * (d.s.F.t.state == FState::IDLE ? 0 : .0011); float load = 0; for (float u : d.s.F.t.duty) load += u / 4; static float ps = -1; float p = batteryPercent(d.y.vbat, load); ps = ps < 0 ? p : ps + (p - ps) * .02f; d.y.batPct = (int)ps; D up = d.s.q.rot({0, 0, 1}).z; d.y.range = (float)std::max(0.0, (d.s.p.z - .0111) / up); if (d.y.range < .02f) d.y.range = 0; if (d.wiz > 0 && (d.wiz -= dt) <= 0) d.y.calStep = d.y.calStep == 1 ? 2 : 4; }
void tb_bin(void* h, const uint8_t* b, int n) { Stick k; if (parseStick(b, n, k)) ((Drone*)h)->s.F.setStick(k.fwd, k.left, k.up, k.yaw, k.sport); }
int tb_text(void* h, const char* t, int n, char* out, int cap) { Drone& d = *(Drone*)h; Command c; out[0] = 0; if (!parseCommand(t, n, c)) return 0; FlightParams& p = d.s.F.p;
  switch (c.id) { case Cmd::TAKEOFF: if (!d.s.F.still()) snprintf(out, cap, "!水平な床に置き、触れずに2秒待ってください"); else d.s.F.requestTakeoff(); break; case Cmd::LAND: d.s.F.requestLand(); break; case Cmd::KILL: d.s.F.kill(); break; case Cmd::SPEED: p.maxSpeed = c.value; break; case Cmd::HEIGHT: p.maxHeight = c.value; break; case Cmd::FENCE: p.fence = c.value; break; case Cmd::MODE1: d.y.mode1 = c.value > 0; break; case Cmd::VOLUME: d.y.volume = (int)c.value; break; case Cmd::FLIPCAM: d.y.flipCam = c.value > 0; break; case Cmd::LEVEL: snprintf(out, cap, "!水平を記憶しました"); break; case Cmd::MOTOR: snprintf(out, cap, "!（シミュレータ）M%d を1.5秒回しました", (int)c.value); break; case Cmd::FLOWCAL: d.y.calStep = c.value >= 2 ? 3 : 1; d.wiz = 3; break; default: snprintf(out, cap, "!シミュレータでは使えません"); }
  return (int)strlen(out); }
int tb_json(void* h, char* o, int cap) { Drone& d = *(Drone*)h; d.y.pic = (int)(d.s.t * 12) % 1000; return telemetryJson(o, cap, d.s.F.t, d.y, d.s.F.p, d.s.F.still()); }
void tb_pose(void* h, double* o) { Drone& d = *(Drone*)h; D r, p, y; d.s.rpy(r, p, y); o[0] = d.s.p.x; o[1] = d.s.p.y; o[2] = d.s.p.z; o[3] = r; o[4] = p; o[5] = y; }
void tb_push(void* h, double fx, double fy) { Drone& d = *(Drone*)h; d.s.v.x += fx; d.s.v.y += fy; }
}
