// TineeBee flight core: attitude, height, velocity and position estimation, control loops, state machine, mixer.
// Plain C++ without Arduino code, so the PC simulator in firmware/sim compiles exactly this file.
// Body axes: x = forward, y = left, z = up. World axes: the same at the moment of take-off. SI units.
#pragma once
#include <math.h>
#include <stdint.h>

struct Vec3 { float x = 0, y = 0, z = 0; };

struct FlightParams {
  // --- airframe (from CAD mass calculation and published 8520 + 55 mm propeller measurements)
  float mass = 0.0616f;                        // kg, ready to fly
  float armX = 0.0360f, armY = 0.0295f;        // half motor spacing left-right / front-rear, m
  float cq = 0.0036f;                          // propeller torque / thrust, m
  float Jx = 4.8e-5f, Jy = 4.8e-5f, Jz = 9.0e-5f;   // kg m^2
  float thrSlope = 0.1122f, thrOff = -0.1434f; // full-throttle thrust of one motor = slope * volts + off, N
  float dutyMin = 0.05f, dutyMax = 0.98f;      // while flying
  // --- attitude
  float kAng = 8.0f, kpRate = 22.0f, kiRate = 40.0f, kdRate = 0.40f;    // 1/s, 1/s, 1/s^2, -
  float kYaw = 3.0f, kpYaw = 8.0f, kiYaw = 6.0f;
  float maxTilt = 0.30f;                       // rad (17 deg)
  float maxRate = 4.0f, maxYawRate = 1.6f;     // rad/s
  // --- horizontal position and velocity
  float kPos = 1.1f, kVel = 2.6f, kiVel = 1.0f, maxAcc = 2.6f, slew = 2.0f;
  // --- height
  float kZ = 1.6f, kVz = 5.0f, kiVz = 3.0f, climb = 0.5f, sink = 0.35f;
  float takeoffHeight = 0.60f, maxHeight = 2.0f, minClear = 0.25f;
  // --- user limits (changed from the phone)
  float maxSpeed = 0.6f;                       // m/s at full stick
  float fence = 0.0f;                          // m around the take-off point, 0 = off
  // --- sensor position relative to the centre of gravity
  float flowX = 0.0316f, flowY = 0.0042f;      // m
  float lensHeight = 0.0027f;                  // range lens above the ground when parked, m
  float flowDelay = 0.030f, rangeDelay = 0.020f;
  // --- software low-pass filters on the 1600 Hz IMU data (propeller vibration is around 400-600 Hz)
  float gyroCut = 100.0f, accCut = 30.0f;
  // --- safety
  float vLand = 3.25f, vWarn = 3.45f;          // volts under load
  float linkHold = 0.5f, linkLand = 2.5f;      // s without a command: hold, then land
  float cutTilt = 1.10f;                       // rad (63 deg)
};

enum class FState : uint8_t { IDLE = 0, SPOOL = 1, FLY = 2, LAND = 3 };
enum class FEvent : uint8_t { NONE = 0, LOW_BATTERY, LINK_LOST, TILT_CUT, USER_KILL, LANDED, TAKEOFF_FAIL, NO_RANGE, NOT_READY, FLOW_BAD, IMU_LOST };

struct FlightTelemetry {
  FState state = FState::IDLE; FEvent event = FEvent::NONE;
  float roll = 0, pitch = 0, yaw = 0;          // rad
  Vec3 pos, vel;                               // world
  float height = 0;                            // above whatever is below the aircraft
  float zSp = 0; float duty[4] = {0, 0, 0, 0};
  bool posHold = false, flowOk = false, rangeOk = false;
  float vbat = 0, thrustRatio = 0;             // hover share of the available thrust
};

class Flight {
 public:
  FlightParams p; FlightTelemetry t;
  void reset();
  // --- inputs
  void setStick(float fwd, float left, float up, float yawLeft, bool sport);   // -1..1; also marks the link as alive
  void requestTakeoff(); void requestLand(); void kill(FEvent why = FEvent::USER_KILL);
  void range(float dist, bool valid);                                    // 30-100 Hz, m along the beam
  void flow(float fx, float fy, bool valid);                             // 30-100 Hz, rad/s, "speed / height" seen by the sensor in body axes
  void baro(float pascal);
  void battery(float volts) { vb = volts; }
  bool imu(const Vec3& gyro, const Vec3& acc);                           // every raw IMU sample (1600 Hz); true when t.duty has been renewed (800 Hz)
  bool still() const { return stillT > 0.7f; }                           // parked and calibrated
  bool level() const { return fabsf(t.roll) < 0.26f && fabsf(t.pitch) < 0.26f; }
  void setLevelTrim(float r, float q) { trimR = r; trimP = q; }
  void getLevelTrim(float& r, float& q) const { r = trimR; q = trimP; }
  float hoverGain = 1.0f;                                                // learned in flight: commanded / real thrust; stored by the firmware
 private:
  struct Lpf2 { float b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0; void set(float fs, float fc); float run(float x) { float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; } };
  Lpf2 fg[3], fa[3]; int div = 0;
  void update(const Vec3& gyro, const Vec3& acc, float dt);
  // estimator
  float q0 = 1, q1 = 0, q2 = 0, q3 = 0, R[3][3]; Vec3 gBias, gLpf, gRaw, gSum; int gN = 0; float stillT = 0; float trimR = 0, trimP = 0;
  Vec3 acLpf; float z = 0, vz = 0, bz = 0, ground = 0; float x = 0, y = 0, vx = 0, vy = 0, bx = 0, by = 0;
  static const int NH = 64; float hZ[NH], hVx[NH], hVy[NH], hP[NH], hQ[NH]; int hi = 0; float hDt = 0.00125f;
  float past(const float* h, float delay) const { int n = (int)(delay / hDt + 0.5f); if (n >= NH) n = NH - 1; return h[(hi - n + NH) % NH]; }
  int stepN = 0; float stepRef = 0; float rangeAge = 9, flowAge = 9, lastRange = 0; int flowGood = 0; float flowBad = 0, flowBlock = 0; float baro0 = 0, baroZ = 0, baroOff = 0; bool baroInit = false;
  // commands
  float sF = 0, sL = 0, sU = 0, sY = 0, linkAge = 9; bool sport = false; bool wantUp = false, wantDown = false;
  // control
  float iP = 0, iQ = 0, iR = 0, dP = 0, dQ = 0, lastP = 0, lastQ = 0; float yawSp = 0, vxSp = 0, vySp = 0, pxSp = 0, pySp = 0; bool posLatched = false; float ivx = 0, ivy = 0; float zSp = 0, ivz = 0, spool = 0, stT = 0, tiltT = 0, lowT = 0, groundT = 0, relHold = 0, vb = 4.0f;
  bool landForced = false; float cut = 0;
  void attitude(const Vec3& g, const Vec3& a, float dt); void inertial(const Vec3& a, float dt); void enter(FState s);
  void control(float dt); void mix(float T, float tx, float ty, float tz);
};
