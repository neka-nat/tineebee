#include "flight.h"
static const float G = 9.80665f;
static inline float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static inline float wrapPi(float a) { while (a > 3.14159265f) a -= 6.2831853f; while (a < -3.14159265f) a += 6.2831853f; return a; }

void Flight::reset() {
  float keepR = trimR, keepP = trimP; float hg = hoverGain; FlightParams keep = p; *this = Flight(); p = keep; hoverGain = hg; trimR = keepR; trimP = keepP;
  for (int i = 0; i < NH; i++) hZ[i] = hVx[i] = hVy[i] = hP[i] = hQ[i] = 0;
  for (int i = 0; i < 3; i++) { fg[i].set(1600, p.gyroCut); fa[i].set(1600, p.accCut); }
  R[0][0] = R[1][1] = R[2][2] = 1; R[0][1] = R[0][2] = R[1][0] = R[1][2] = R[2][0] = R[2][1] = 0;
}
void Flight::Lpf2::set(float fs, float fc) {      // Butterworth, second order
  float k = tanf(3.14159265f * fc / fs), n = 1 / (1 + 1.41421356f * k + k * k); b0 = k * k * n; b1 = 2 * b0; b2 = b0; a1 = 2 * (k * k - 1) * n; a2 = (1 - 1.41421356f * k + k * k) * n;
}
bool Flight::imu(const Vec3& g, const Vec3& a) {
  Vec3 gf = {fg[0].run(g.x), fg[1].run(g.y), fg[2].run(g.z)}, af = {fa[0].run(a.x), fa[1].run(a.y), fa[2].run(a.z)};
  if (++div < 2) return false;
  div = 0; update(gf, af, 1.0f / 800); return true;
}
void Flight::setStick(float f, float l, float u, float yl, bool sp) {
  auto db = [](float v) { v = clampf(v, -1, 1); float a = fabsf(v); return a < 0.08f ? 0.0f : (v > 0 ? 1 : -1) * (a - 0.08f) / 0.92f; };
  sF = db(f); sL = db(l); sU = db(u); sY = db(yl); sport = sp; linkAge = 0;
}
void Flight::enter(FState s) { t.state = s; stT = 0; }
void Flight::requestTakeoff() { if (t.state == FState::IDLE) wantUp = true; else if (t.state == FState::LAND && !landForced) { enter(FState::FLY); zSp = z; } }
void Flight::requestLand() { if (t.state == FState::FLY || t.state == FState::SPOOL) wantDown = true; }
void Flight::kill(FEvent why) { if (t.state != FState::IDLE) t.event = why; enter(FState::IDLE); wantUp = wantDown = false; t.posHold = false; for (float& d : t.duty) d = 0; }

// ------------------------------------------------------------------ estimation
void Flight::attitude(const Vec3& g, const Vec3& a, float dt) {
  bool parked = t.state == FState::IDLE;
  // gyro bias: average while the aircraft rests
  gLpf.x += (g.x - gLpf.x) * dt * 20; gLpf.y += (g.y - gLpf.y) * dt * 20; gLpf.z += (g.z - gLpf.z) * dt * 20;
  float am = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
  if (parked) {
    bool quiet = fabsf(g.x - gLpf.x) < 0.06f && fabsf(g.y - gLpf.y) < 0.06f && fabsf(g.z - gLpf.z) < 0.06f && fabsf(gLpf.x) < 0.15f && fabsf(gLpf.y) < 0.15f && fabsf(gLpf.z) < 0.15f && fabsf(am - G) < 1.0f;
    if (quiet) {
      gSum.x += g.x; gSum.y += g.y; gSum.z += g.z; gN++; stillT += dt;
      if (stillT > 0.5f) { gBias = {gSum.x / gN, gSum.y / gN, gSum.z / gN}; if (gN > 4000) { gSum.x *= .5f; gSum.y *= .5f; gSum.z *= .5f; gN /= 2; } }
    } else { gSum = Vec3(); gN = 0; stillT = 0; }
  }
  float wx = g.x - gBias.x, wy = g.y - gBias.y, wz = g.z - gBias.z; gRaw = {wx, wy, wz};
  // slow correction towards the measured "up" direction, weighted down while accelerating
  float w = clampf(1.0f - fabsf(am / G - 1.0f) / 0.25f, 0, 1), kp = parked ? 2.5f : 0.22f;
  if (am > 1.0f && w > 0) {
    float ux = a.x / am, uy = a.y / am, uz = a.z / am, ex = uy * R[2][2] - uz * R[2][1], ey = uz * R[2][0] - ux * R[2][2], ez = ux * R[2][1] - uy * R[2][0];
    wx += kp * w * ex; wy += kp * w * ey; wz += kp * w * ez;
    if (!parked) { gBias.x -= 0.01f * w * ex * dt; gBias.y -= 0.01f * w * ey * dt; }
  }
  float h = 0.5f * dt, a0 = q0, a1 = q1, a2 = q2, a3 = q3;
  q0 += h * (-a1 * wx - a2 * wy - a3 * wz); q1 += h * (a0 * wx + a2 * wz - a3 * wy); q2 += h * (a0 * wy - a1 * wz + a3 * wx); q3 += h * (a0 * wz + a1 * wy - a2 * wx);
  float n = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3); q0 *= n; q1 *= n; q2 *= n; q3 *= n;
  R[0][0] = 1 - 2 * (q2 * q2 + q3 * q3); R[0][1] = 2 * (q1 * q2 - q0 * q3); R[0][2] = 2 * (q1 * q3 + q0 * q2);
  R[1][0] = 2 * (q1 * q2 + q0 * q3); R[1][1] = 1 - 2 * (q1 * q1 + q3 * q3); R[1][2] = 2 * (q2 * q3 - q0 * q1);
  R[2][0] = 2 * (q1 * q3 - q0 * q2); R[2][1] = 2 * (q2 * q3 + q0 * q1); R[2][2] = 1 - 2 * (q1 * q1 + q2 * q2);
  t.roll = atan2f(R[2][1], R[2][2]) - trimR; t.pitch = asinf(clampf(-R[2][0], -1, 1)) - trimP; t.yaw = atan2f(R[1][0], R[0][0]);
}
void Flight::inertial(const Vec3& a, float dt) {
  if (t.state == FState::IDLE) { vx = vy = vz = 0; x = y = 0; z = 0; ground = 0; bx = by = 0; bz += ((R[2][0] * a.x + R[2][1] * a.y + R[2][2] * a.z - G) - bz) * dt * 1.0f; bz = clampf(bz, -0.6f, 0.6f); return; }
  float ax = R[0][0] * a.x + R[0][1] * a.y + R[0][2] * a.z, ay = R[1][0] * a.x + R[1][1] * a.y + R[1][2] * a.z, az = R[2][0] * a.x + R[2][1] * a.y + R[2][2] * a.z - G;
  // remove the level trim (mounting error of the IMU) from the horizontal acceleration
  float c = cosf(t.yaw), s = sinf(t.yaw), tf = -G * trimP, tl = G * trimR; ax += c * tf - s * tl; ay += s * tf + c * tl;
  if (t.state == FState::SPOOL) { ax = ay = 0; vz -= vz * dt * 2; z -= z * dt * 2; }      // still on the floor: do not let the estimate wander
  vx += (ax - bx) * dt; vy += (ay - by) * dt; vz += (az - bz) * dt; x += vx * dt; y += vy * dt; z += vz * dt;
  if (flowAge > 0.5f) { float k = dt * 1.5f; vx -= vx * k; vy -= vy * k; }        // no flow: speed is unknown, let the estimate fade
}
void Flight::range(float d, bool valid) {
  if (!valid || d < 0.005f || d > 6.0f || R[2][2] < 0.6f) return;
  float h = d * R[2][2] - p.lensHeight, T = clampf(rangeAge, 0.004f, 0.05f); lastRange = h; rangeAge = 0;      // T = time since the last sample: works with any module rate
  if (t.state == FState::IDLE) return;
  float e = (ground + h) - past(hZ, p.rangeDelay), lim = 0.10f + 0.06f * fabsf(z - ground);
  if (fabsf(e) > lim) {                       // floor level changed (table edge, box): keep the flight level, move the floor
    if (stepN == 0 || fabsf(e - stepRef) > 0.08f) { stepN = 1; stepRef = e; } else if (++stepN >= 4) { ground -= e; stepN = 0; }
    return;
  }
  stepN = 0; float w = 4.0f; z += 3 * w * T * e; vz += 3 * w * w * T * e; bz -= w * w * w * T * e; bz = clampf(bz, -1.5f, 1.5f);
  for (int i = 0; i < NH; i++) hZ[i] += 3 * w * T * e;
}
void Flight::baro(float pa) {
  if (!baroInit) { baro0 = pa; baroInit = true; }
  if (t.state == FState::IDLE) { baro0 += (pa - baro0) * 0.05f; baroZ = 0; baroOff = 0; return; }
  float zb = (baro0 - pa) / (1.2f * G); baroZ += (zb - baroZ) * 0.2f;
  if (rangeAge < 0.3f) baroOff += (z - baroZ - baroOff) * 0.02f;
  else { float e = baroZ + baroOff - z, w = 1.0f, T = 0.02f; e = clampf(e, -0.5f, 0.5f); z += 3 * w * T * e; vz += 3 * w * w * T * e; bz -= w * w * w * T * e; }
}
void Flight::flow(float fx, float fy, bool valid) {
  float h = z - ground + p.lensHeight;
  bool ok = valid && flowBlock <= 0 && rangeAge < 0.2f && h > 0.08f && h < 4.0f && t.state != FState::IDLE && fabsf(gRaw.x) < 4 && fabsf(gRaw.y) < 4;
  if (!ok) { flowGood = 0; return; }
  if (flowGood < 1000) flowGood++;
  if (flowGood < 3) return;
  float P = past(hP, p.flowDelay), Q = past(hQ, p.flowDelay);
  float vf = (fx + Q) * h + gRaw.z * p.flowY, vl = (fy - P) * h - gRaw.z * p.flowX;      // remove the apparent motion caused by rotation
  float c = cosf(t.yaw), s = sinf(t.yaw), ex = c * vf - s * vl - past(hVx, p.flowDelay), ey = s * vf + c * vl - past(hVy, p.flowDelay);
  if (flowAge > 0.5f) { vx += ex; vy += ey; for (int i = 0; i < NH; i++) { hVx[i] += ex; hVy[i] += ey; } flowAge = 0; posLatched = false; return; }
  // the accelerometer and the camera must agree; if not, the module is mounted the wrong way round or looks at something that moves
  flowBad = ex * ex + ey * ey > 0.09f ? flowBad + 1 : fmaxf(0, flowBad - 0.5f);
  if (flowBad > 12) { flowBad = 0; flowBlock = 4; flowAge = 9; t.event = FEvent::FLOW_BAD; return; }
  float T = clampf(flowAge, 0.004f, 0.05f); flowAge = 0; ex = clampf(ex, -0.4f, 0.4f); ey = clampf(ey, -0.4f, 0.4f);
  float w = 3.5f, L1 = 2 * w * T, L2 = w * w * T; vx += L1 * ex; vy += L1 * ey; bx = clampf(bx - L2 * ex, -1.2f, 1.2f); by = clampf(by - L2 * ey, -1.2f, 1.2f);
  for (int i = 0; i < NH; i++) { hVx[i] += L1 * ex; hVy[i] += L1 * ey; }
}

// ------------------------------------------------------------------ control
void Flight::mix(float T, float tx, float ty, float tz) {
  T *= hoverGain; tx *= hoverGain; ty *= hoverGain; tz *= hoverGain;
  float full = fmaxf(p.thrSlope * vb + p.thrOff, 0.08f), lo = p.dutyMin * full, hiT = p.dutyMax * full;
  float a = tx / (4 * p.armX), b = ty / (4 * p.armY), c = tz / (4 * p.cq);
  float rp[4] = {a - b, a + b, -a + b, -a - b}, yw[4] = {c, -c, c, -c}, m[4];
  float mx = -1e9f, mn = 1e9f; for (float v : rp) { mx = fmaxf(mx, v); mn = fminf(mn, v); }
  float span = hiT - lo, k = (mx - mn) > span ? span / (mx - mn) : 1.0f; for (float& v : rp) v *= k; mx *= k; mn *= k;
  // yaw gets what roll and pitch leave over, at least within +-15 % of full thrust when there is room
  float room = fmaxf(0, 0.5f * (span - (mx - mn))), ky = fabsf(c) > room ? room / fmaxf(fabsf(c), 1e-6f) : 1.0f;
  mx = -1e9f; mn = 1e9f; for (int i = 0; i < 4; i++) { m[i] = rp[i] + yw[i] * ky; mx = fmaxf(mx, m[i]); mn = fminf(mn, m[i]); }
  float base = clampf(T / 4, lo - mn, hiT - mx);
  for (int i = 0; i < 4; i++) t.duty[i] = clampf((base + m[i]) / full, 0, p.dutyMax);
  t.thrustRatio = T / (4 * full);
}
void Flight::control(float dt) {
  float h = z - ground; stT += dt; linkAge += dt;
  float f = sF, l = sL, u = sU, yv = sY; if (linkAge > p.linkHold) f = l = u = yv = 0;
  // ---- state machine
  if (t.state == FState::SPOOL || t.state == FState::FLY || t.state == FState::LAND) {
    if (R[2][2] < cosf(p.cutTilt)) { tiltT += dt; if (tiltT > 0.12f) { kill(FEvent::TILT_CUT); return; } } else tiltT = 0;
    if (vb < p.vLand) lowT += dt; else lowT = fmaxf(0, lowT - dt);
    if (t.state == FState::FLY && lowT > 1.2f) { t.event = FEvent::LOW_BATTERY; landForced = true; wantDown = true; }
    if (t.state != FState::LAND && linkAge > p.linkLand) { t.event = FEvent::LINK_LOST; wantDown = true; }
    if (t.state == FState::FLY && stT > 2.0f && rangeAge > 2.0f) { t.event = FEvent::NO_RANGE; wantDown = true; }
  }
  if (t.state == FState::IDLE) {
    if (wantUp) { wantUp = false; if (still() && level()) { iP = iQ = iR = ivx = ivy = ivz = dP = dQ = 0; spool = 0.35f; posLatched = false; landForced = false; lowT = 0; tiltT = 0; groundT = 0; stepN = 0; yawSp = t.yaw; zSp = 0; vxSp = vySp = 0; t.event = FEvent::NONE; cut = 0; enter(FState::SPOOL); } else t.event = FEvent::NOT_READY; }
    for (float& d : t.duty) d = 0;
    return;
  }
  if (wantDown) { wantDown = false; if (t.state == FState::SPOOL) { kill(FEvent::LANDED); return; } if (t.state == FState::FLY) { enter(FState::LAND); groundT = 0; } }
  // ---- height
  float aZ = 0, vzSp = 0;
  if (t.state == FState::SPOOL) {
    spool += dt * (spool < 0.9f ? 0.70f : 0.40f); bool lifted = (rangeAge < 0.1f && lastRange > 0.035f && h > 0.02f) || (rangeAge > 0.3f && vz > 0.20f && z > 0.012f);
    if (lifted) { ivz = clampf((spool - 1.0f) * G, -6.0f, 6.0f); zSp = p.takeoffHeight; pxSp = x; pySp = y; enter(FState::FLY); }
    else if (spool > 2.0f) { kill(FEvent::TAKEOFF_FAIL); return; }
  }
  if (t.state == FState::FLY) {
    float ff = 0; if (u != 0) { ff = 0.4f * u * (u > 0 ? p.climb : p.sink); zSp = clampf(zSp + u * (u > 0 ? p.climb : p.sink) * dt, z - 0.35f, z + 0.35f); }
    float lo = ground + p.minClear, hiZ = ground + p.maxHeight; if (zSp <= lo) { zSp = lo; ff = fmaxf(ff, 0); } if (zSp >= hiZ) { zSp = hiZ; ff = fminf(ff, 0); }
    vzSp = clampf(p.kZ * (zSp - z) + ff, -p.sink * 1.3f, p.climb * 1.2f);
  }
  if (t.state == FState::LAND) {
    vzSp = -clampf(0.15f + 0.5f * (h - 0.10f), 0.15f, 0.40f); zSp = z;
    bool down = h < 0.022f || (h < 0.07f && vz > -0.05f && ivz < -1.0f) || (vz > -0.05f && ivz < -3.0f); groundT = down ? groundT + dt : fmaxf(0, groundT - 2 * dt);
    if (groundT > 0.06f) cut += dt * 1.5f;                                 // touch-down: let the thrust fade out, then stop
    if (cut > 0.8f || stT > 25.0f) { FEvent why = (t.event == FEvent::LOW_BATTERY || t.event == FEvent::LINK_LOST || t.event == FEvent::NO_RANGE) ? t.event : FEvent::LANDED; kill(why); return; }
  }
  if (t.state != FState::SPOOL) { float e = vzSp - vz; ivz = clampf(ivz + p.kiVz * e * dt, -6.0f, 6.0f); aZ = clampf(p.kVz * e, -5.0f, 5.0f) + ivz - cut * G;
    if (t.state == FState::FLY && stT > 2.5f && fabsf(vz) < 0.15f && fabsf(vzSp) < 0.10f && rangeAge < 0.2f) { float d = ivz * dt / 3.0f; float k = clampf(hoverGain * (1 + d / G), 0.6f, 1.7f); if (k != hoverGain) { hoverGain = k; ivz -= d; } } }
 else aZ = (spool - 1.0f) * G;
  float cosT = fmaxf(R[2][2], 0.8f), T = fmaxf(p.mass * (G + aZ) / cosT, 0);
  // ---- horizontal
  t.flowOk = flowAge < 0.35f; t.rangeOk = rangeAge < 0.3f; bool ph = t.flowOk && !sport && t.state != FState::SPOOL; float rSp = 0, pSp = 0, c = cosf(t.yaw), s = sinf(t.yaw);
  if (ph) {
    float tx = (c * f - s * l) * p.maxSpeed, ty = (s * f + c * l) * p.maxSpeed; bool stick = f != 0 || l != 0;
    if (stick) { posLatched = false; relHold = 0; } else if (!posLatched) { relHold += dt; if ((vx * vx + vy * vy < 0.02f) || relHold > 1.2f) { posLatched = true; pxSp = x; pySp = y; } }
    if (posLatched) { tx = clampf(p.kPos * (pxSp - x), -0.5f, 0.5f); ty = clampf(p.kPos * (pySp - y), -0.5f, 0.5f); }
    if (p.fence > 0) { float d = sqrtf(x * x + y * y); if (d > p.fence && (tx * x + ty * y) > 0) { float k = (tx * x + ty * y) / (d * d); tx -= k * x; ty -= k * y; tx -= 0.3f * x / d; ty -= 0.3f * y / d; } }
    float m = p.slew * dt; vxSp += clampf(tx - vxSp, -m, m); vySp += clampf(ty - vySp, -m, m);
    float ex = vxSp - vx, ey = vySp - vy, axs = p.kVel * ex + ivx, ays = p.kVel * ey + ivy, n = sqrtf(axs * axs + ays * ays);
    if (n < p.maxAcc) { ivx = clampf(ivx + p.kiVel * ex * dt, -1.6f, 1.6f); ivy = clampf(ivy + p.kiVel * ey * dt, -1.6f, 1.6f); } else { axs *= p.maxAcc / n; ays *= p.maxAcc / n; }
    pSp = atanf((c * axs + s * ays) / G); rSp = -atanf((-s * axs + c * ays) / G);
  } else {
    // no position information (or sport mode): the stick sets the tilt, the last trim is kept
    float mt = sport ? p.maxTilt : 0.6f * p.maxTilt, af = c * ivx + s * ivy, al = -s * ivx + c * ivy; pSp = f * mt + af / G; rSp = -l * mt - al / G; vxSp = vx; vySp = vy; posLatched = false; relHold = 0;
    if (t.state == FState::SPOOL) pSp = rSp = 0;
  }
  t.posHold = ph; pSp = clampf(pSp, -p.maxTilt, p.maxTilt); rSp = clampf(rSp, -p.maxTilt, p.maxTilt);
  // ---- attitude and rates
  yawSp = wrapPi(yawSp + yv * p.maxYawRate * dt); if (t.state == FState::SPOOL) yawSp = t.yaw; float ye = clampf(wrapPi(yawSp - t.yaw), -0.6f, 0.6f); yawSp = wrapPi(t.yaw + ye);
  float wp = clampf(p.kAng * (rSp - t.roll), -p.maxRate, p.maxRate), wq = clampf(p.kAng * (pSp - t.pitch), -p.maxRate, p.maxRate), wr = clampf(p.kYaw * ye + yv * p.maxYawRate, -2.2f, 2.2f);
  float fd = 1 - expf(-dt * 2 * 3.14159f * 35.0f); dP += ((gRaw.x - lastP) / dt - dP) * fd; dQ += ((gRaw.y - lastQ) / dt - dQ) * fd; lastP = gRaw.x; lastQ = gRaw.y;
  float ep = wp - gRaw.x, eq = wq - gRaw.y, er = wr - gRaw.z, iMax = t.state == FState::SPOOL ? 6.0f : 40.0f;
  iP = clampf(iP + p.kiRate * ep * dt, -iMax, iMax); iQ = clampf(iQ + p.kiRate * eq * dt, -iMax, iMax); iR = clampf(iR + p.kiYaw * er * dt, -6, 6);
  mix(T, p.Jx * (p.kpRate * ep + iP - p.kdRate * dP), p.Jy * (p.kpRate * eq + iQ - p.kdRate * dQ), p.Jz * (p.kpYaw * er + iR));
}
void Flight::update(const Vec3& g, const Vec3& a, float dt) {
  if (dt <= 0 || dt > 0.02f) dt = 0.00125f;
  hDt += (dt - hDt) * 0.01f; rangeAge += dt; flowAge += dt; if (flowBlock > 0) flowBlock -= dt;
  attitude(g, a, dt); inertial(a, dt); hi = (hi + 1) % NH; hZ[hi] = z; hVx[hi] = vx; hVy[hi] = vy; hP[hi] = gRaw.x; hQ[hi] = gRaw.y;
  control(dt); t.pos = {x, y, z}; t.vel = {vx, vy, vz}; t.height = t.state == FState::IDLE ? (rangeAge < 0.3f ? lastRange : 0) : z - ground; t.zSp = zSp; t.vbat = vb;
}
