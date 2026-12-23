// TineeBee flight firmware for the FC1 rev A board (ESP32-S3-MINI-1-N4R2)
// Core 1: IMU, estimation, control, motors (1600 / 800 Hz).  Core 0: Wi-Fi, control page, camera, slow sensors, LEDs, buzzer.
// The flight code (flight.cpp) is the same file that the PC simulator in firmware/sim runs.
// STATUS: compiled and simulated, NOT YET FLOWN. Do the bench tests of the manual with the propellers off first.
#include <Preferences.h>
#include "config.h"
#include "flight.h"
#include "flowrx.h"
#include "protocol.h"
#include "sensors.h"
#include "web.h"
enum MsgKind : uint8_t { M_STICK, M_TAKEOFF, M_LAND, M_KILL, M_RANGE, M_FLOW, M_BARO, M_BATT, M_PARAM, M_LEVEL, M_TEST };
struct Msg { MsgKind k; bool ok; float a, b, c, d; };
static Flight F; static QueueHandle_t q; static TaskHandle_t hFlight; static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static FlightTelemetry tel; static bool telStill = false; static float telHover = 1, telTrimR = 0, telTrimP = 0; static volatile uint32_t loops = 0; static volatile bool flying = false, imuOk = false;      // copied out of the flight task
static Sys sys_; static Preferences nv; static FlowRx flowRx; static char ssid[24], password[32]; static bool camOk = false, dirty = false, usbBridge = false; static volatile uint32_t restartAt = 0;
static struct { float speed = 0.6f, height = 2.0f, fence = 0; bool mode1 = false, flip = false; int volume = 1; int fwdAxis = 1, fwdSign = 1, leftSign = 1; float trimR = 0, trimP = 0, hover = 1; } S;
static void post(MsgKind k, float a = 0, float b = 0, float c = 0, float d = 0, bool ok = true) { Msg m{k, ok, a, b, c, d}; xQueueSend(q, &m, 0); }

// ------------------------------------------------------------------ flight task (core 1)
static void IRAM_ATTR onImu(void*) { BaseType_t w = pdFALSE; vTaskNotifyGiveFromISR(hFlight, &w); if (w) portYIELD_FROM_ISR(); }
static void publish() { portENTER_CRITICAL(&mux); tel = F.t; telStill = F.still(); telHover = F.hoverGain; F.getLevelTrim(telTrimR, telTrimP); portEXIT_CRITICAL(&mux); }
static void flightTask(void*) {
  Vec3 g, a; int quiet = 0, good = 0, n = 0, testM = 0; float testT = 0;      // quiet: us without IMU data, good: samples since the last gap
  for (;;) {
    bool irq = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(3)), got = irq && imuRead(g, a); quiet = got ? 0 : quiet + (irq ? 625 : 3000);
    if (quiet >= 15000) { quiet = 15000; good = 0; testM = 0; F.kill(FEvent::IMU_LOST); motorsOff(); flying = false; imuOk = false; publish(); }       // no IMU data for 15 ms: stop and say why
    else if (got && !imuOk && ++good >= 800) imuOk = true;                                                                                 // back after half a second without a gap
    Msg m;
    while (xQueueReceive(q, &m, 0)) switch (m.k) {
      case M_STICK: F.setStick(m.a, m.b, m.c, m.d, m.ok); break;
      case M_TAKEOFF: testM = 0; if (imuOk) F.requestTakeoff(); break;
      case M_LAND: F.requestLand(); break;
      case M_KILL: testM = 0; F.kill(); motorsOff(); break;
      case M_RANGE: F.range(m.a, m.ok); break;
      case M_FLOW: F.flow(m.a, m.b, m.ok); break;
      case M_BARO: F.baro(m.a); break;
      case M_BATT: F.battery(m.a); break;
      case M_PARAM: F.p.maxSpeed = m.a; F.p.maxHeight = m.b; F.p.fence = m.c; break;
      case M_LEVEL: if (F.t.state == FState::IDLE) { float r, p; F.getLevelTrim(r, p); F.setLevelTrim(r + F.t.roll, p + F.t.pitch); } break;
      case M_TEST: if (imuOk && F.t.state == FState::IDLE) { testM = (int)m.a; testT = 1.5f; } break;
    }
    if (!got || !F.imu(g, a)) continue;
    if (F.t.state != FState::IDLE) { testM = 0; motorsWrite(F.t.duty); }
    else if (testM > 0) { float d[4] = {0, 0, 0, 0}; d[testM - 1] = 0.18f; motorsWrite(d); testT -= 1.0f / 800; if (testT <= 0) { testM = 0; motorsOff(); } }
    else motorsOff();
    flying = F.t.state != FState::IDLE; loops = loops + 1;
    if (++n % 16 == 0) publish();
  }
}
// ------------------------------------------------------------------ settings
static void load() {
  nv.begin("tineebee", false); S.speed = nv.getFloat("speed", S.speed); S.height = nv.getFloat("height", S.height); S.fence = nv.getFloat("fence", S.fence); S.mode1 = nv.getBool("mode1", false); S.flip = nv.getBool("flip", false); S.volume = nv.getInt("vol", 1);
  S.fwdAxis = nv.getInt("fa", 1); S.fwdSign = nv.getInt("fs", 1); S.leftSign = nv.getInt("ls", 1); S.trimR = nv.getFloat("tr", 0); S.trimP = nv.getFloat("tp", 0); S.hover = nv.getFloat("hover", 1); if (nv.getString("pw", password, sizeof password) < 8) strcpy(password, WIFI_DEFAULT_PASSWORD);
}
static void save() {
  nv.putFloat("speed", S.speed); nv.putFloat("height", S.height); nv.putFloat("fence", S.fence); nv.putBool("mode1", S.mode1); nv.putBool("flip", S.flip); nv.putInt("vol", S.volume); nv.putInt("fa", S.fwdAxis); nv.putInt("fs", S.fwdSign); nv.putInt("ls", S.leftSign); nv.putFloat("tr", S.trimR); nv.putFloat("tp", S.trimP); nv.putFloat("hover", S.hover); nv.putString("pw", password);
}
// ------------------------------------------------------------------ flow direction wizard: the pilot carries the aircraft forward, then left
static float wizX = 0, wizY = 0; static uint32_t wizEnd = 0;
static void wizard(const FlowSample& s, float dt) {
  if (sys_.calStep != 1 && sys_.calStep != 3) return;
  if (s.flowOk && sys_.range > 0.05f) { wizX += s.x * sys_.range * dt; wizY += s.y * sys_.range * dt; }
  if (millis() < wizEnd) return;
  float ax = fabsf(wizX), ay = fabsf(wizY); bool useY = ay > ax; float big = useY ? wizY : wizX, small = useY ? ax : ay;
  if (fabsf(big) < 0.08f || small > 0.6f * fabsf(big)) { sys_.calStep = 9; return; }
  if (sys_.calStep == 1) { S.fwdAxis = useY; S.fwdSign = big > 0 ? 1 : -1; sys_.calStep = 2; }
  else if ((int)useY == S.fwdAxis) sys_.calStep = 9;
  else { S.leftSign = big > 0 ? 1 : -1; sys_.calStep = 4; dirty = true; }
}
// ------------------------------------------------------------------ called by the web server
bool cameraReady() { return camOk; }
bool isFlying() { return flying; }
void onStick(const Stick& s) { post(M_STICK, s.fwd, s.left, s.up, s.yaw, s.sport); }
int telemetry(char* out, size_t cap, bool pilot) { FlightTelemetry t; bool st; portENTER_CRITICAL(&mux); t = tel; st = telStill; portEXIT_CRITICAL(&mux); Sys s = sys_; s.pilot = pilot; s.pic = picturesSent() % 1000; FlightParams p; p.maxSpeed = S.speed; p.maxHeight = S.height; p.fence = S.fence; return telemetryJson(out, cap, t, s, p, st); }
void onCommand(const Command& c, char* re, size_t cap) {
  auto say = [&](const char* m) { strlcpy(re, m, cap); }; bool idle = !flying;
  switch (c.id) {
    case Cmd::KILL: post(M_KILL); return;
    case Cmd::LAND: post(M_LAND); return;
    case Cmd::TAKEOFF:
      if (!sys_.imu) return say("!姿勢センサーが応答しません");
      if (sys_.usb) return say("!USBケーブルを抜いてください");
      if (idle && sys_.batPct < 15) return say("!電池残量が足りません。充電してください");
      if (idle && !telStill) return say("!水平な床に置き、触れずに2秒待ってください");
      post(M_TAKEOFF); return;
    case Cmd::SPEED: S.speed = constrain(c.value, 0.2f, 1.5f); break;
    case Cmd::HEIGHT: S.height = constrain(c.value, 0.8f, 3.0f); break;
    case Cmd::FENCE: S.fence = constrain(c.value, 0.0f, 20.0f); break;
    case Cmd::MODE1: S.mode1 = c.value > 0; break;
    case Cmd::VOLUME: S.volume = constrain((int)c.value, 0, 2); break;
    case Cmd::FLIPCAM: S.flip = c.value > 0; cameraFlip(S.flip); break;
    default:
      if (!idle) return say("!飛行中は変更できません");
      if (c.id == Cmd::LEVEL) { if (!telStill) return say("!水平な台に置いて静止させてください"); post(M_LEVEL); dirty = true; return say("!水平を記憶しました"); }
      if (c.id == Cmd::MOTOR) { if (sys_.usb) return say("!USBケーブルを抜き、電池で動かしてください"); int m = constrain((int)c.value, 1, 4); sys_.testMotor = m; post(M_TEST, m); return; }
      if (c.id == Cmd::FLOWCAL) { if (!sys_.flow) return say("!床センサーから信号が来ていません"); wizX = wizY = 0; wizEnd = millis() + 3000; sys_.calStep = c.value >= 2 ? 3 : (c.value >= 1 ? 1 : 0); return; }
      if (c.id == Cmd::PASSWORD) { size_t n = strlen(c.text); if (n < 8 || n > 31) return say("!パスワードは8〜31文字にしてください"); strcpy(password, c.text); save(); restartAt = millis() + 1500; return say("!保存しました。再起動後に新しいパスワードで接続してください"); }
      if (c.id == Cmd::FLOWUSB) { usbBridge = true; return say("!USB中継を開始しました。終わったら電源を入れ直してください"); }
      if (c.id == Cmd::RESETSET) { nv.clear(); restartAt = millis() + 1500; return say("!設定を初期化しました。再起動します"); }
      return;
  }
  post(M_PARAM, S.speed, S.height, S.fence); dirty = true;
}
// ------------------------------------------------------------------ slow work (core 0)
static void beeps(uint32_t now) {                       // short melodies: list of {Hz, ms}
  static const int16_t *seq = nullptr; static uint32_t until = 0; static int lastState = 0; static uint32_t lastWarn = 0;
  static const int16_t up[] = {1800, 80, 2700, 120, 0, 0}, down[] = {2700, 80, 1800, 140, 0, 0}, warn[] = {2700, 90, -1, 70, 2700, 90, 0, 0}, err[] = {1200, 400, 0, 0};
  int st = (int)tel.state; if (st != lastState) { seq = st == 1 ? up : (st == 0 ? (tel.event == FEvent::LANDED ? down : err) : seq); until = 0; lastState = st; }
  if (flying && tel.vbat < 3.45f && now - lastWarn > 2500) { seq = warn; until = 0; lastWarn = now; }
  if (seq && now >= until) { if (seq[1] == 0) { buzzer(0, 0); seq = nullptr; } else { buzzer(seq[0] > 0 ? seq[0] : 0, S.volume); until = now + seq[1]; seq += 2; } }
}
static void slowTask(void*) {
  uint32_t tb = 0, tl = 0, th = 0, ts = 0, lastLoops = 0, wdLoops = 0, tw = 0, lastFlow = 0, lastFlowUs = 0; float vb = 0; bool wasFlying = false;
  for (;;) {
    uint32_t now = millis();
    if (usbBridge) { while (Serial.available()) Serial1.write(Serial.read()); while (Serial1.available()) Serial.write(Serial1.read()); vTaskDelay(1); continue; }
    while (Serial1.available()) {
      FlowSample s; if (!flowRx.feed((uint8_t)Serial1.read(), micros(), s)) continue;
      lastFlow = now; if (s.hasRange) { sys_.range = s.rangeOk ? s.range : 0; post(M_RANGE, s.range, 0, 0, 0, s.rangeOk); }
      if (s.hasFlow) { uint32_t us = micros(); float dt = min(0.1f, (us - lastFlowUs) * 1e-6f); lastFlowUs = us; wizard(s, dt); float f = S.fwdSign * (S.fwdAxis ? s.y : s.x), l = S.leftSign * (S.fwdAxis ? s.x : s.y); sys_.flowX = f; sys_.flowY = l; post(M_FLOW, f, l, 0, 0, s.flowOk); }
    }
    if (now - tb >= 20) {
      tb = now; float pa, c; if (sys_.baro && baroRead(pa, c)) post(M_BARO, pa);
      float v = analogReadMilliVolts(PIN_VBAT) * 2e-3f; vb = vb == 0 ? v : vb + (v - vb) * 0.2f; sys_.vbat = vb; post(M_BATT, vb);
      sys_.imu = imuOk; sys_.usb = digitalRead(PIN_VBUS); sys_.flow = now - lastFlow < 300 && flowRx.frames > 3; sys_.flowProto = flowRx.proto;
      float load = flying ? (tel.duty[0] + tel.duty[1] + tel.duty[2] + tel.duty[3]) / 4 : 0; int pct = batteryPercent(vb, load); static float ps = -1; ps = ps < 0 ? pct : ps + (pct - ps) * 0.02f; sys_.batPct = (int)(ps + 0.5f);
      if (flying && now - tw > 40) { if (loops == wdLoops) { motorsOff(); post(M_KILL); } wdLoops = loops; tw = now; }      // flight loop stuck: cut the motors from here
      if (!flying) { tw = now; wdLoops = loops - 1; }
    }
    if (now - th >= 1000) { sys_.loopHz = loops - lastLoops; lastLoops = loops; th = now; }
    if (now - tl >= 50) {
      tl = now; bool low = sys_.batPct < 20, blink = (now / 250) & 1, slow = (now / 1000) & 1; uint32_t f, r;
      if (!sys_.imu) f = r = blink ? 0x300000 : 0; else if (flying) { f = 0x303030; r = low && blink ? 0 : 0x300000; }
      else if (sys_.usb) f = r = 0x080400; else if (!wifiClients()) f = r = slow ? 0x000018 : 0; else if (low) f = r = blink ? 0x200000 : 0; else { f = telStill ? 0x001800 : 0x181000; r = 0x100000; }
      ledWrite(f, r); beeps(now);
    }
    if (wasFlying && !flying && fabsf(telHover - S.hover) > 0.03f) { S.hover = telHover; dirty = true; }
    wasFlying = flying;
    if (dirty && !flying && now - ts > 3000) { S.trimR = telTrimR; S.trimP = telTrimP; save(); dirty = false; ts = now; }        // flash writes stop both cores for a moment: only on the ground
    if (restartAt && now > restartAt && !flying) ESP.restart();
    webLoop(); vTaskDelay(pdMS_TO_TICKS(2));
  }
}
void setup() {
  motorsBegin(); motorsOff(); Serial.begin(115200); pinMode(PIN_VBUS, INPUT); pinMode(PIN_BOOT, INPUT_PULLUP); analogSetPinAttenuation(PIN_VBAT, ADC_11db); buzzerBegin(); ledWrite(0x101000, 0x101000);
  load(); q = xQueueCreate(48, sizeof(Msg)); F.reset(); F.p.maxSpeed = S.speed; F.p.maxHeight = S.height; F.p.fence = S.fence; F.setLevelTrim(S.trimR, S.trimP); F.hoverGain = S.hover; telTrimR = S.trimR; telTrimP = S.trimP; telHover = S.hover;
  Serial1.setRxBufferSize(1024); Serial1.begin(115200, SERIAL_8N1, PIN_FLOW_RX, PIN_FLOW_TX);
  sys_.baro = baroBegin(); xTaskCreatePinnedToCore(flightTask, "flight", 6144, nullptr, configMAX_PRIORITIES - 2, &hFlight, 1); sys_.imu = imuBegin(onImu);
  camOk = sys_.cam = cameraBegin(S.flip); bool ap = wifiBegin(password, ssid, sizeof ssid), web = webBegin(); sys_.mode1 = S.mode1; sys_.flipCam = S.flip; sys_.volume = S.volume;
  xTaskCreatePinnedToCore(slowTask, "slow", 6144, nullptr, 6, nullptr, 0);
  Serial.printf("TineeBee %s  imu %d baro %d cam %d psram %u  Wi-Fi %s %s  web %s\n", FW_VERSION, sys_.imu, sys_.baro, camOk, (unsigned)ESP.getPsramSize(), ap ? "ok" : "FAILED", ssid, web ? "ok" : "FAILED");
}
void loop() { sys_.mode1 = S.mode1; sys_.flipCam = S.flip; sys_.volume = S.volume; if (sys_.testMotor) { delay(1600); sys_.testMotor = 0; } delay(50); }
