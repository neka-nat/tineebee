#include "flowrx.h"
#include <string.h>
template <class T> static T rd(const uint8_t* p) { T v; memcpy(&v, p, sizeof v); return v; }
static uint8_t crc8d5(const uint8_t* p, int n) { uint8_t c = 0; while (n--) { c ^= *p++; for (int i = 0; i < 8; i++) c = c & 0x80 ? (c << 1) ^ 0xD5 : c << 1; } return c; }
static uint16_t crcX25(const uint8_t* p, int n, uint8_t extra) { uint16_t c = 0xFFFF; for (int i = 0; i <= n; i++) { uint8_t t = (i < n ? p[i] : extra) ^ (uint8_t)(c & 0xFF); t ^= t << 4; c = (c >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4); } return c; }
// length of the message that starts at b[0]: 0 = not known yet, -1 = this is no message
static int need(const uint8_t* b, int n) {
  switch (b[0]) {
    case 0xEF: return n < 6 ? 0 : (b[5] <= 64 ? 7 + b[5] : -1);
    case 0xDF: return n < 6 ? 0 : (b[1] == 0x15 && b[5] == 0x0C ? 19 : -1);
    case '$': if (n >= 2 && b[1] != 'X') return -1; if (n >= 3 && b[2] != '<' && b[2] != '>') return -1; if (n < 8) return 0; { int l = rd<uint16_t>(b + 6); return l <= 64 ? 9 + l : -1; }
    case 0xFE: return n < 2 ? 0 : 8 + b[1];
    case 0xFD: return n < 3 ? 0 : 12 + b[1] + (b[2] & 1 ? 13 : 0);
  }
  return -1;
}
bool FlowRx::feed(uint8_t c, uint32_t us, FlowSample& out) {
  if (n >= (int)sizeof b) n = 0;
  b[n++] = c; bool got = false;
  while (n > 0) {
    int l = need(b, n); if (l == 0 || l > n) break;
    int skip = 1; if (l > 0) { out = FlowSample(); if (frame(l, us, out)) { got = true; frames++; skip = l; } else errors++; }
    n -= skip; memmove(b, b + skip, n); if (got) break;
  }
  return got;
}
bool FlowRx::frame(int len, uint32_t us, FlowSample& o) {
  if (b[0] == 0xEF) {                                              // Micolink
    uint8_t s = 0; for (int i = 0; i < len - 1; i++) s += b[i];
    if (s != b[len - 1] || b[3] != 0x51 || b[5] != 0x14) return false;
    const uint8_t* p = b + 6; uint32_t d = rd<uint32_t>(p + 4); o.hasRange = o.hasFlow = true; o.rangeOk = d > 0 && p[10] == 1; o.range = d * 1e-3f; o.flowOk = p[17] == 1; o.x = rd<int16_t>(p + 12) * 0.01f; o.y = rd<int16_t>(p + 14) * 0.01f; proto = FLOW_MICOLINK; return true;
  }
  if (b[0] == 0xDF) {                                              // CORVON
    uint8_t s = 0; for (int i = 0; i < 18; i++) s += b[i]; if (s != b[18]) return false;
    uint16_t d = rd<uint16_t>(b + 6), dt = rd<uint16_t>(b + 14); o.hasRange = o.hasFlow = true; o.rangeOk = d > 0 && d != 0xFFFF; o.range = d * 1e-3f; o.flowOk = b[16] != 0 && dt > 0; if (dt) { o.x = rd<int16_t>(b + 10) * 1e-4f / (dt * 1e-6f); o.y = rd<int16_t>(b + 12) * 1e-4f / (dt * 1e-6f); } proto = FLOW_CORVON; return true;
  }
  if (b[0] == '$') {                                               // MSP v2
    int l = rd<uint16_t>(b + 6); if (crc8d5(b + 3, 5 + l) != b[8 + l]) return false;
    uint16_t f = rd<uint16_t>(b + 4); proto = FLOW_MSP;
    if (f == 0x1F01 && l >= 5) { int32_t d = rd<int32_t>(b + 9); o.hasRange = true; o.rangeOk = d > 0; o.range = d * 1e-3f; }
    if (f == 0x1F02 && l >= 9) { uint32_t dt = us - lastMsp; lastMsp = us; o.hasFlow = true; o.flowOk = b[8] > 30 && dt > 2000 && dt < 200000; if (dt) { o.x = rd<int32_t>(b + 9) * mspScale / (dt * 1e-6f); o.y = rd<int32_t>(b + 13) * mspScale / (dt * 1e-6f); } }
    return true;
  }
  bool v2 = b[0] == 0xFD; int l = b[1], h = v2 ? 10 : 6; uint32_t id = v2 ? (uint32_t)b[7] | (uint32_t)b[8] << 8 | (uint32_t)b[9] << 16 : b[5]; uint8_t p[64] = {0};
  int extra = id == 106 ? 138 : (id == 100 ? 175 : (id == 132 ? 85 : -1)); if (extra < 0) return false;     // other messages are skipped byte by byte
  if (crcX25(b + 1, h - 1 + l, (uint8_t)extra) != rd<uint16_t>(b + h + l)) return false;
  memcpy(p, b + h, l < 64 ? l : 64); proto = FLOW_MAVLINK;          // MAVLink 2 cuts trailing zeros, so the copy is zero padded
  if (id == 106) { float dt = rd<uint32_t>(p + 8) * 1e-6f, d = rd<float>(p + 36); o.hasFlow = true; o.flowOk = p[43] > 0 && dt > 0.002f; if (dt > 0) { o.x = rd<float>(p + 12) / dt; o.y = rd<float>(p + 16) / dt; } if (d > 0) { o.hasRange = o.rangeOk = true; o.range = d; } }
  if (id == 100) { float d = rd<float>(p + 16); o.hasFlow = true; o.flowOk = p[25] > 0; if (d > 0.02f) { o.x = rd<float>(p + 8) / d; o.y = rd<float>(p + 12) / d; } else o.flowOk = false; if (d > 0) { o.hasRange = o.rangeOk = true; o.range = d; } }
  if (id == 132) { uint16_t d = rd<uint16_t>(p + 8); o.hasRange = true; o.rangeOk = d >= rd<uint16_t>(p + 4) && d <= rd<uint16_t>(p + 6); o.range = d * 0.01f; }
  return true;
}
