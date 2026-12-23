// PC simulator for the TineeBee flight core. Compiles the same flight.cpp as the aircraft.
//   g++ -std=c++17 -O2 -pthread -I../tineebee sim.cpp ../tineebee/flight.cpp -o sim && ./sim
// The physics below is written independently of the controller: rigid body, motor lag, battery sag, ground effect, feet, sensor noise and delay.
#include "flight.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <random>
#include <string>
#include <thread>
#include <vector>
#include <deque>
#include <mutex>
#include <algorithm>
#include <atomic>
#include <cstdarg>
typedef double D; static const D g0 = 9.80665, PI = 3.14159265358979;
struct V { D x = 0, y = 0, z = 0; V operator+(V b) const { return {x + b.x, y + b.y, z + b.z}; } V operator-(V b) const { return {x - b.x, y - b.y, z - b.z}; } V operator*(D k) const { return {x * k, y * k, z * k}; } };
static V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; } static D norm(V a) { return sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
struct Q { D w = 1, x = 0, y = 0, z = 0; V rot(V v) const { V u{x, y, z}, t = cross(u, v) * 2; return v + t * w + cross(u, t); } V inv(V v) const { Q q{w, -x, -y, -z}; return q.rot(v); }
  void step(V o, D dt) { Q d{w + .5 * dt * (-x * o.x - y * o.y - z * o.z), x + .5 * dt * (w * o.x + y * o.z - z * o.y), y + .5 * dt * (w * o.y - x * o.z + z * o.x), z + .5 * dt * (w * o.z + x * o.y - y * o.x)}; D n = 1 / sqrt(d.w * d.w + d.x * d.x + d.y * d.y + d.z * d.z); w = d.w * n; x = d.x * n; y = d.y * n; z = d.z * n; } };

struct Plant {                                     // true aircraft; the nominal values come from the CAD mass calculation
  D m = .0616, J[3] = {4.8e-5, 4.8e-5, 9.0e-5}; V cg;                      // CG error in body axes, m
  D gain[4] = {1, 1, 1, 1}, thrust = 1, expo = 1.25, tauUp = .045, tauDn = .055, cq = .0036;
  D voc = 4.05, rint = .10; D drag = .35;
  D imuRoll = 0, imuPitch = 0; V gBias{.01, -.008, .006}, aBias{.15, -.1, .15}; D vibG = .10, vibA = 3.0;
  D flowSign = 1, flowScale = 1, flowNoise = .03, flowDelay = .030, rangeBias = 0, rangeNoise = .006, rangeDelay = .02;
  int sensorDiv = 64;                               // 3200 / 64 = 50 Hz
  D gustRms = .010, gustTau = .6; V wind;           // N, s; steady wind m/s
};
struct World { std::function<D(D, D)> floor = [](D, D) { return 0.0; }; std::function<bool(D)> flowOk = [](D) { return true; }, rangeOk = [](D) { return true; }; std::function<V(D)> force = [](D) { return V(); }; };
struct Log { D t; V p, v; D roll, pitch, yaw, h, duty, vb; V ep; int st; };

struct Sim {
  Plant P; World W; Flight F; std::mt19937 rng; std::normal_distribution<D> N{0, 1}; D t = 0; V p, v, o, vdot, odot; Q q; D T[4] = {0, 0, 0, 0}; V gust; std::vector<Log> log; D ph[4], fr[4]; D vb = 4.0; bool link = true; D stick[4] = {0, 0, 0, 0}; bool sport = false;
  D maxTouch = 0; bool contact = true, wasUp = false; int k = 0; std::deque<std::pair<D, V>> fq; std::deque<std::pair<D, D>> rq;
  static constexpr D dt = 1.0 / 3200, footZ = -.0138, footX = .0295, footY = .036;          // feet below the CG (z = -17.8 mm against CG z = -4.0 mm)
  explicit Sim(unsigned seed = 1) : rng(seed) { std::uniform_real_distribution<D> u(0, 2 * PI); for (D& a : ph) a = u(rng); for (int i = 0; i < 4; i++) fr[i] = 480 + 15 * i; F.reset(); p.z = -footZ; }
  void rpy(D& r, D& pi_, D& y) { V bx = q.rot({1, 0, 0}), by = q.rot({0, 1, 0}), bz = q.rot({0, 0, 1}); r = atan2(by.z, bz.z); pi_ = asin(std::max(-1., std::min(1., -bx.z))); y = atan2(bx.y, bx.x); }
  void step() {
    // --- motors and battery
    D cur = .33; for (int i = 0; i < 4; i++) cur += F.t.duty[i] * std::max(0.0, T[i]) / .27 * 1.55; vb += ((P.voc - P.rint * cur) - vb) * dt * 200;
    D full = std::max(.0, (.1122 * vb - .1434)) * P.thrust, thr[4], sumZ = 0; V tq, F_;
    const D mx[4] = {.02975, -.02925, -.02925, .02975}, my[4] = {.0359, .0359, -.0361, -.0361}; const int dir[4] = {1, -1, 1, -1};
    for (int i = 0; i < 4; i++) { D tgt = full * P.gain[i] * pow(std::max(0.f, F.t.duty[i]), P.expo), tau = tgt > T[i] ? P.tauUp : P.tauDn; T[i] += (tgt - T[i]) * dt / tau;
      V r{mx[i] - P.cg.x, my[i] - P.cg.y, .013}; D hg = std::max(.012, (p + q.rot(r)).z - W.floor(p.x, p.y)), ge = 1 / (1 - std::min(.25, pow(.0275 / (4 * hg), 2))); thr[i] = T[i] * ge; sumZ += thr[i];
      tq = tq + V{r.y * thr[i], -r.x * thr[i], dir[i] * P.cq * thr[i]}; }
    F_ = q.rot({0, 0, sumZ});
    // --- air: drag of the ducts, gusts, external push
    D a = exp(-dt / P.gustTau), s = P.gustRms * sqrt(1 - a * a); gust = {gust.x * a + s * N(rng), gust.y * a + s * N(rng), gust.z * a + .5 * s * N(rng)};
    bool air = !contact; if (air) F_ = F_ + (P.wind - v) * (P.drag * P.m) + gust; F_ = F_ + W.force(t); tq = tq - V{o.x * 2e-6, o.y * 2e-6, o.z * 3e-6};
    // --- feet
    contact = false; for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) { V r{sx * footX - P.cg.x, sy * footY - P.cg.y, footZ}, w = p + q.rot(r), vw = v + q.rot(cross(o, r)); D pen = W.floor(w.x, w.y) - w.z; if (pen > 0) { contact = true; if (wasUp && -vw.z > maxTouch) maxTouch = -vw.z; D fn = std::max(0.0, 220 * pen - 1.6 * vw.z); V f{0, 0, fn}; D vt = hypot(vw.x, vw.y), mu = .5 * fn; if (vt > 1e-6) { D ft = std::min(mu, 3.0 * vt); f.x = -ft * vw.x / vt; f.y = -ft * vw.y / vt; } F_ = F_ + f; tq = tq + cross(r, q.inv(f)); } }
    if (!contact && p.z - W.floor(p.x, p.y) + footZ > .05) wasUp = true;
    vdot = F_ * (1 / P.m) - V{0, 0, g0}; V Jo{P.J[0] * o.x, P.J[1] * o.y, P.J[2] * o.z}, ne = tq - cross(o, Jo); odot = {ne.x / P.J[0], ne.y / P.J[1], ne.z / P.J[2]};
    v = v + vdot * dt; p = p + v * dt; o = o + odot * dt; q.step(o, dt); t += dt; k++;
    // --- sensors
    if (k % 2 == 0) {                               // IMU 1600 Hz
      V r{.00865, -.00374, .00285}, ab = q.inv(vdot + V{0, 0, g0}) + cross(odot, r) + cross(o, cross(o, r)); D run = 0; for (D d : T) run += d / .15 / 4; run = std::min(1.5, run);
      V vg, va; for (int i = 0; i < 4; i++) { D w = 2 * PI * fr[i] * t + ph[i]; vg = vg + V{sin(w), cos(w * 1.0003), .5 * sin(w + 1)} * (P.vibG * run * .5); va = va + V{sin(w + 2), cos(w + .5), 1.3 * sin(w + 1.7)} * (P.vibA * run * .5); }
      V gy = o + P.gBias + vg + V{N(rng), N(rng), N(rng)} * .003, ac = ab + P.aBias + va + V{N(rng), N(rng), N(rng)} * .05;
      Q mr{cos(P.imuRoll / 2), sin(P.imuRoll / 2), 0, 0}; Q mp{cos(P.imuPitch / 2), 0, sin(P.imuPitch / 2), 0}; gy = mp.inv(mr.inv(gy)); ac = mp.inv(mr.inv(ac));
      auto f3 = [](V a) { return Vec3{(float)a.x, (float)a.y, (float)a.z}; }; F.imu(f3(gy), f3(ac));
    }
    if (k % P.sensorDiv == 0) {                     // flow + range, delivered after their delay
      V lens{.0316, .0042, -.0111}, w = p + q.rot(lens); D up = q.rot({0, 0, 1}).z, d = (w.z - W.floor(w.x, w.y)) / std::max(.2, up); V vl = q.inv(v) + cross(o, lens);
      D fx = vl.x / std::max(d, .01) - o.y, fy = vl.y / std::max(d, .01) + o.x; bool good = W.flowOk(t) && d > .08; fq.push_back({t + P.flowDelay, {fx * P.flowSign * P.flowScale + P.flowNoise * N(rng), fy * P.flowSign * P.flowScale + P.flowNoise * N(rng), good ? 1.0 : 0.0}});
      D dm = d + P.rangeBias + P.rangeNoise * N(rng) + .01 * d * N(rng); if (d < .02 || !W.rangeOk(t)) dm = 0; rq.push_back({t + P.rangeDelay, dm});
    }
    while (!fq.empty() && fq.front().first <= t) { V f = fq.front().second; F.flow((float)(round(f.x * 100) / 100), (float)(round(f.y * 100) / 100), f.z > .5); fq.pop_front(); }
    while (!rq.empty() && rq.front().first <= t) { D d = rq.front().second; F.range((float)d, d > .02); rq.pop_front(); }
    if (k % 64 == 32) F.baro((float)(101325 - 1.2 * g0 * p.z + 1.5 * N(rng))), F.battery((float)vb);
    if (link && k % 160 == 0) F.setStick((float)stick[0], (float)stick[1], (float)stick[2], (float)stick[3], sport);
    if (k % 32 == 0) { D r, pi_, y; rpy(r, pi_, y); log.push_back({t, p, v, r, pi_, y, p.z + footZ - W.floor(p.x, p.y), (F.t.duty[0] + F.t.duty[1] + F.t.duty[2] + F.t.duty[3]) / 4, vb, {F.t.pos.x, F.t.pos.y, F.t.pos.z}, (int)F.t.state}); }
  }
  void run(D sec) { D e = t + sec; while (t < e) step(); }
  bool takeoff() { run(1.2); F.requestTakeoff(); run(6.0); return F.t.state == FState::FLY; }
};
struct Stat { D rmsXY = 0, maxXY = 0, rmsZ = 0, maxTilt = 0; };
static Stat stat(const Sim& s, D t0, D t1, V ref, D zref) { Stat r; int n = 0; for (auto& l : s.log) if (l.t >= t0 && l.t < t1) { D d = hypot(l.p.x - ref.x, l.p.y - ref.y); r.rmsXY += d * d; r.maxXY = std::max(r.maxXY, d); r.rmsZ += pow(l.h - zref, 2); r.maxTilt = std::max(r.maxTilt, hypot(l.roll, l.pitch) * 180 / PI); n++; } if (n) { r.rmsXY = sqrt(r.rmsXY / n); r.rmsZ = sqrt(r.rmsZ / n); } return r; }
struct Res { std::string name, text; bool ok; }; static std::vector<Res> R; static std::mutex mx;
static void rep(const char* n, bool ok, const char* f, ...) { char b[400]; va_list a; va_start(a, f); vsnprintf(b, 400, f, a); va_end(a); std::lock_guard<std::mutex> l(mx); R.push_back({n, b, ok}); }
static void dump(const Sim& s, const char* file) { if (!getenv("SIM_CSV")) return; std::string f = std::string(getenv("SIM_CSV")) + "/" + file; FILE* o = fopen(f.c_str(), "w"); if (!o) return; fprintf(o, "t,x,y,h,vx,vy,vz,roll,pitch,yaw,duty,vbat,state,ex,ey,ez\n"); for (auto& l : s.log) fprintf(o, "%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%d,%.4f,%.4f,%.4f\n", l.t, l.p.x, l.p.y, l.h, l.v.x, l.v.y, l.v.z, l.roll, l.pitch, l.yaw, l.duty, l.vb, l.st, l.ep.x, l.ep.y, l.ep.z); fclose(o); }

static void hover() { Sim s(1); bool ok = s.takeoff(); V r = s.p; D t0 = s.t; s.run(30); Stat a = stat(s, t0, s.t, r, .6); dump(s, "hover.csv"); rep("01 take-off and 30 s hover", ok && s.F.t.state == FState::FLY && a.rmsXY < .15 && a.rmsZ < .05, "position rms %.0f mm max %.0f mm, height rms %.0f mm, max tilt %.1f deg, mean duty %.2f", a.rmsXY * 1e3, a.maxXY * 1e3, a.rmsZ * 1e3, a.maxTilt, s.log.back().duty); }
static void step() { Sim s(2); bool ok = s.takeoff(); V p0 = s.p; s.stick[0] = 1; s.run(2.5); D v = s.v.x; V p1 = s.p; s.stick[0] = 0; s.run(4); D mx_ = 0; for (auto& l : s.log) if (l.t > s.t - 4) mx_ = std::max(mx_, l.p.x - p1.x); D vend = hypot(s.v.x, s.v.y); dump(s, "step.csv"); rep("02 full stick forward 2.5 s, release", ok && fabs(v - .6) < .12 && mx_ < .5 && vend < .12, "speed %.2f m/s (set 0.60), travelled %.2f m, stops within %.2f m, side error %.0f mm", v, p1.x - p0.x, mx_, fabs(p1.y - p0.y) * 1e3); }
static void push() { Sim s(3); D t0 = 0; s.W.force = [&](D t) { return t0 > 0 && t > t0 && t < t0 + .1 ? V{0, .20, 0} : V(); }; bool ok = s.takeoff(); V r = s.p; t0 = s.t + .5; s.run(8); Stat a = stat(s, t0, t0 + 3, r, .6), b = stat(s, s.t - 3, s.t, r, .6); dump(s, "push.csv"); rep("03 sideways push 0.2 N for 0.1 s (0.33 m/s)", ok && a.maxXY < .6 && b.maxXY < .25 && a.maxTilt < 25, "largest displacement %.2f m, 5 s later %.2f m, max tilt %.0f deg", a.maxXY, b.maxXY, a.maxTilt); }
static void yaw() { Sim s(4); bool ok = s.takeoff(); V r = s.p; D r0, p0, y0, r1, p1, y1; s.rpy(r0, p0, y0); D t0 = s.t; s.stick[3] = 1; s.run(2.0); s.stick[3] = 0; s.run(3); s.rpy(r1, p1, y1); Stat a = stat(s, t0, s.t, r, .6); D dy = (y1 - y0) * 180 / PI; while (dy < 0) dy += 360; rep("04 turn left at full stick for 2 s", ok && a.maxXY < .30 && dy > 120 && dy < 220, "turned %.0f deg, position moved at most %.2f m", dy, a.maxXY); }
static void edge() { Sim s(5); s.W.floor = [](D x, D) { return x < .8 ? .40 : 0.0; }; s.p.z += .4; bool ok = s.takeoff(); D z0 = s.p.z; s.stick[0] = .8; s.run(4); s.stick[0] = 0; s.run(3); D dz = 0; for (auto& l : s.log) if (l.t > s.t - 7) dz = std::max(dz, fabs(l.p.z - z0)); dump(s, "edge.csv"); rep("05 flying off a 0.4 m table", ok && s.p.x > .9 && dz < .20 && s.F.t.state == FState::FLY, "height above sea level changed by at most %.0f mm, height over the new floor %.2f m (estimate %.2f)", dz * 1e3, s.log.back().h, s.F.t.height); }
static void noflow() { Sim s(6); D t0 = 1e9; s.W.flowOk = [&](D t) { return t < t0 || t > t0 + 4; }; bool ok = s.takeoff(); V r = s.p; s.run(4); t0 = s.t; s.run(8); Stat a = stat(s, t0, t0 + 4, r, .6), b = stat(s, s.t - 2, s.t, s.p, .6); dump(s, "noflow.csv"); rep("06 no optical flow for 4 s (dark or shiny floor)", ok && s.F.t.state == FState::FLY && a.maxTilt < 12 && a.rmsZ < .06 && b.maxXY < .25, "drift %.2f m, tilt %.1f deg, height rms %.0f mm, holds again afterwards", a.maxXY, a.maxTilt, a.rmsZ * 1e3); }
static void link() { Sim s(7); bool ok = s.takeoff(); s.stick[0] = 1; s.run(1); s.link = false; D t0 = s.t; V r = s.p; s.run(12); D tl = 0; for (auto& l : s.log) if (l.t > t0 && l.st == 0) { tl = l.t - t0; break; } rep("07 phone link lost while flying forward", ok && s.F.t.state == FState::IDLE && s.F.t.event == FEvent::LINK_LOST && s.maxTouch < .5, "landed and motors off %.1f s after the loss, %.2f m further, touch-down %.2f m/s", tl, hypot(s.p.x - r.x, s.p.y - r.y), s.maxTouch); }
static void lowbat() { Sim s(8); bool ok = s.takeoff(); s.P.voc = 3.45; D t0 = s.t; s.run(12); D tl = 0; for (auto& l : s.log) if (l.t > t0 && l.st == 0) { tl = l.t - t0; break; } rep("08 battery nearly empty", ok && s.F.t.state == FState::IDLE && s.F.t.event == FEvent::LOW_BATTERY && s.maxTouch < .5, "lands by itself, motors off after %.1f s, touch-down %.2f m/s", tl, s.maxTouch); }
static void land() { Sim s(9); bool ok = s.takeoff(); V r = s.p; s.F.requestLand(); s.run(8); D r1, p1, y1; s.rpy(r1, p1, y1); rep("09 landing on command", ok && s.F.t.state == FState::IDLE && s.F.t.event == FEvent::LANDED && s.maxTouch < .45 && fabs(r1) < .05, "touch-down %.2f m/s, %.0f mm beside the start of the descent", s.maxTouch, hypot(s.p.x - r.x, s.p.y - r.y) * 1e3); }
static void motorout() { Sim s(10); bool ok = s.takeoff(); s.P.gain[1] = 0; D t0 = s.t; s.run(3); D tc = 9; for (auto& l : s.log) if (l.t > t0 && l.st == 0) { tc = l.t - t0; break; } rep("10 motor failure", ok && s.F.t.state == FState::IDLE && tc < 2.0, "motors cut %.2f s after the failure (event %d)", tc, (int)s.F.t.event); }
static void updown() { Sim s(11); bool ok = s.takeoff(); s.stick[2] = 1; s.run(3.5); D h1 = s.log.back().h; s.stick[2] = 0; s.run(2); D h2 = s.log.back().h; s.stick[2] = -1; s.run(8); D h3 = s.log.back().h; s.stick[2] = 0; s.run(1); dump(s, "updown.csv"); rep("11 height stick up and down, limits", ok && h2 < 2.15 && h3 > .15 && s.F.t.state == FState::FLY, "reached %.2f m, settled %.2f m (limit 2.0), lowest %.2f m (limit 0.25)", h1, h2, h3); }
static void sport() { Sim s(12); bool ok = s.takeoff(); s.sport = true; s.stick[0] = .6; s.run(1.2); D vm = hypot(s.v.x, s.v.y); s.stick[0] = -.6; s.run(1.0); s.stick[0] = 0; s.sport = false; s.run(4); D ve = hypot(s.v.x, s.v.y); rep("12 sport mode, then back to position hold", ok && s.F.t.state == FState::FLY && ve < .15, "speed reached %.2f m/s, after switching back %.2f m/s", vm, ve); }
static void draft() { Sim s(13); bool ok = s.takeoff(); V r = s.p; s.P.wind = {.6, -.5, 0}; D t0 = s.t; s.run(20); Stat a = stat(s, t0, s.t, r, .6), b = stat(s, s.t - 6, s.t, r, .6); rep("13 air conditioner draught 0.8 m/s", ok && a.maxXY < .4 && b.rmsXY < .15, "pushed %.2f m at most, %.0f mm rms at the end", a.maxXY, b.rmsXY * 1e3); }
static void rangeout() { Sim s(14); D t0 = 1e9; s.W.rangeOk = [&](D t) { return t < t0 || t > t0 + 1.2; }; bool ok = s.takeoff(); t0 = s.t; s.run(5); Stat a = stat(s, t0, s.t, s.p, .6); rep("14 range sensor drops out for 1.2 s", ok && s.F.t.state == FState::FLY && a.rmsZ < .12, "height rms %.0f mm (barometer takes over)", a.rmsZ * 1e3); }
static void wrongflow() { Sim s(15); bool ok = s.takeoff(); V r = s.p; s.P.flowSign = -1; D t0 = s.t; s.run(4); Stat a = stat(s, t0, s.t, r, .6); s.F.requestLand(); s.run(7); rep("15 flow module reports the wrong direction", ok && a.maxTilt < 18 && s.F.t.state == FState::IDLE, "position hold switched off (event %d), max tilt %.0f deg, moved %.2f m in 4 s, landed on command", (int)s.F.t.event, a.maxTilt, a.maxXY); }
static void weak() { Sim s(16); s.P.m *= 1.12; s.P.thrust = .85; s.P.expo = 1.5; bool ok = s.takeoff(); V r = s.p; D t0 = s.t; s.run(10); Stat a = stat(s, t0, s.t, r, .6); D g1 = s.F.hoverGain; s.F.requestLand(); s.run(6); ok = ok && s.F.t.state == FState::IDLE; D t1 = s.t; s.F.requestTakeoff(); D lift = 0; s.run(4); for (auto& l : s.log) if (l.t > t1 && l.h > .05) { lift = l.t - t1; break; } rep("16 heavy aircraft with weak motors, second flight", ok && s.F.t.state == FState::FLY && a.rmsZ < .06, "height rms %.0f mm, thrust correction learned x%.2f, next lift-off after %.1f s", a.rmsZ * 1e3, g1, lift); }
static void manualdrift() { Sim s(17); s.W.flowOk = [](D) { return false; }; s.P.imuPitch = .017; bool ok = s.takeoff(); V r = s.p; D t0 = s.t; s.run(10); Stat a = stat(s, t0, s.t, r, .6); dump(s, "attitude_only.csv"); rep("17 for comparison: no flow sensor at all", ok, "hands off, IMU 1 deg off level: drifts %.1f m in 10 s", a.maxXY); }
struct MC { bool up; D rms, max, z, tilt, touch; bool landed; unsigned seed; Plant P; };
static MC mc(unsigned seed) {
  Sim s(1000 + seed); std::mt19937 r(seed * 7919 + 13); auto u = [&](D a, D b) { return std::uniform_real_distribution<D>(a, b)(r); }; Plant& P = s.P;
  P.m *= u(.95, 1.10); for (D& j : P.J) j *= u(.8, 1.25); P.cg = {u(-.003, .003), u(-.002, .002), 0}; for (D& g : P.gain) g = u(.93, 1.07); P.thrust = u(.88, 1.10); P.expo = u(1.0, 1.6); P.tauUp = u(.035, .070); P.tauDn = P.tauUp * u(1, 1.4); P.cq *= u(.7, 1.3);
  P.voc = u(3.80, 4.20); P.rint = u(.07, .14); P.imuRoll = u(-.02, .02); P.imuPitch = u(-.02, .02); P.gBias = {u(-.02, .02), u(-.02, .02), u(-.02, .02)}; P.aBias = {u(-.3, .3), u(-.3, .3), u(-.3, .3)}; P.vibG = u(.05, .25); P.vibA = u(2, 7); P.flowScale = u(.85, 1.15); P.flowNoise = u(.02, .06); P.flowDelay = u(.015, .05); P.rangeBias = u(-.01, .01); P.gustRms = u(.005, .015); P.drag = u(.2, .6); P.sensorDiv = seed % 3 == 0 ? 32 : (seed % 3 == 1 ? 64 : 96);
  MC m; m.seed = seed; m.up = s.takeoff(); V ref = s.p; D t0 = s.t; s.run(12); m.up = m.up && s.F.t.state == FState::FLY; Stat a = stat(s, t0, s.t, ref, s.log.back().h); m.rms = a.rmsXY; m.max = a.maxXY; m.z = a.rmsZ; m.tilt = a.maxTilt; s.F.requestLand(); s.run(8); m.landed = s.F.t.state == FState::IDLE && s.F.t.event == FEvent::LANDED; m.touch = s.maxTouch; m.P = s.P; return m;
}
int main(int c, char** v) {
  int n = c > 1 ? atoi(v[1]) : 200, th = std::min(10u, std::max(2u, std::thread::hardware_concurrency() / 2)); std::vector<std::function<void()>> jobs{hover, step, push, yaw, edge, noflow, link, lowbat, land, motorout, updown, sport, draft, rangeout, wrongflow, weak, manualdrift}; std::vector<MC> M(n);
  for (int i = 0; i < n; i++) jobs.push_back([&M, i] { M[i] = mc(i); }); std::atomic<size_t> nx{0}; std::vector<std::thread> T; for (int i = 0; i < th; i++) T.emplace_back([&] { for (size_t j; (j = nx++) < jobs.size();) jobs[j](); }); for (auto& t : T) t.join();
  std::sort(R.begin(), R.end(), [](const Res& a, const Res& b) { return a.name < b.name; }); int bad = 0; for (auto& r : R) { printf("%s  %-46s %s\n", r.ok ? "PASS" : "FAIL", r.name.c_str(), r.text.c_str()); bad += !r.ok; }
  if (n) { std::vector<D> rm, tc; int fly = 0, ld = 0; D mt = 0, mxd = 0; for (auto& m : M) { if (m.up) fly++; if (m.landed) ld++; rm.push_back(m.rms); tc.push_back(m.touch); mt = std::max(mt, m.tilt); mxd = std::max(mxd, m.max); if (!m.up || !m.landed || m.max > .5) printf("      seed %u: up %d landed %d max %.2f m tilt %.0f  m %.4f thrust %.2f expo %.2f voc %.2f tau %.3f cg %.1f %.1f mm\n", m.seed, m.up, m.landed, m.max, m.tilt, m.P.m, m.P.thrust, m.P.expo, m.P.voc, m.P.tauUp, m.P.cg.x * 1e3, m.P.cg.y * 1e3); }
    std::sort(rm.begin(), rm.end()); std::sort(tc.begin(), tc.end()); bool ok = fly == n && ld == n && mxd < .8; bad += !ok; printf("%s  %-46s flew %d/%d, landed %d/%d, position rms median %.0f mm, 95 %% %.0f mm, worst excursion %.2f m, max tilt %.0f deg, touch-down 95 %% %.2f m/s\n", ok ? "PASS" : "FAIL", "20 random airframes, sensor rate 33/50/100 Hz", fly, n, ld, n, rm[n / 2] * 1e3, rm[n * 95 / 100] * 1e3, mxd, mt, tc[n * 95 / 100]); }
  printf("%s\n", bad ? "SOME TESTS FAILED" : "ALL TESTS PASSED"); return bad ? 1 : 0;
}
