// Feeds hand-made frames of every supported protocol to the decoder, with noise in between.
#include "flowrx.h"
#include <cstdio>
#include <cmath>
#include <cstring>
#include <vector>
typedef std::vector<uint8_t> B; template <class T> static void put(B& b, T v) { uint8_t t[sizeof v]; memcpy(t, &v, sizeof v); b.insert(b.end(), t, t + sizeof v); }
static uint8_t c8(const uint8_t* p, int n) { uint8_t c = 0; for (int i = 0; i < n; i++) { c ^= p[i]; for (int k = 0; k < 8; k++) c = c & 0x80 ? (uint8_t)(c << 1) ^ 0xD5 : (uint8_t)(c << 1); } return c; }
static uint16_t x25(const B& b, size_t from, uint8_t extra) { uint16_t c = 0xFFFF; auto a = [&](uint8_t d) { c ^= d; for (int i = 0; i < 8; i++) c = c & 1 ? (c >> 1) ^ 0x8408 : c >> 1; }; for (size_t i = from; i < b.size(); i++) a(b[i]); a(extra); return c; }
static int bad = 0; static void ck(const char* n, bool ok) { printf("%s  %s\n", ok ? "PASS" : "FAIL", n); bad += !ok; }
static int run(FlowRx& r, const B& b, FlowSample& last, uint32_t us = 0) { int k = 0; FlowSample s; for (uint8_t c : b) if (r.feed(c, us, s)) { k++; last = s; } return k; }
int main() {
  FlowSample s; auto near = [](float a, float b) { return fabs(a - b) < 1e-3; };
  { B f{0xEF, 0x0F, 0, 0x51, 7, 0x14}; put<uint32_t>(f, 1234); put<uint32_t>(f, 853); f.push_back(90); f.push_back(3); f.push_back(1); f.push_back(0); put<int16_t>(f, -42); put<int16_t>(f, 118); f.push_back(77); f.push_back(1); put<uint16_t>(f, 0); uint8_t q = 0; for (uint8_t c : f) q += c; f.push_back(q); B g{0x00, 0xEF, 0x12, '$'}; g.insert(g.end(), f.begin(), f.end()); g.insert(g.end(), f.begin(), f.end()); FlowRx r; int k = run(r, g, s); ck("Micolink, two frames after noise", k == 2 && r.proto == FLOW_MICOLINK && near(s.range, .853) && near(s.x, -.42) && near(s.y, 1.18) && s.flowOk && s.rangeOk); f[12] ^= 1; FlowRx r2; ck("Micolink, damaged frame rejected", run(r2, f, s) == 0); }
  { B f{0xDF, 0x15, 0, 0x55, 1, 0x0C}; put<uint16_t>(f, 600); f.push_back(80); f.push_back(0); put<int16_t>(f, 200); put<int16_t>(f, -100); put<uint16_t>(f, 20000); f.push_back(245); f.push_back(1); uint8_t q = 0; for (uint8_t c : f) q += c; f.push_back(q); FlowRx r; ck("CORVON", run(r, f, s) == 1 && near(s.range, .6) && near(s.x, 1.0) && near(s.y, -.5)); }
  { auto msp = [](uint16_t id, const B& p) { B f{'$', 'X', '<', 0}; put<uint16_t>(f, id); put<uint16_t>(f, (uint16_t)p.size()); f.insert(f.end(), p.begin(), p.end()); f.push_back(c8(f.data() + 3, 5 + p.size())); return f; }; B p1{200}; put<int32_t>(p1, 1500); B p2{120}; put<int32_t>(p2, 10); put<int32_t>(p2, -20); FlowRx r; r.mspScale = .01f; int a = run(r, msp(0x1F01, p1), s, 1000); bool ok1 = near(s.range, 1.5) && s.rangeOk; run(r, msp(0x1F02, p2), s, 100000); int b = run(r, msp(0x1F02, p2), s, 120000); ck("MSP v2 range and flow", a == 1 && ok1 && b == 1 && near(s.x, 5) && near(s.y, -10) && s.flowOk); }
  { B p; put<uint64_t>(p, 0); put<uint32_t>(p, 20000); put<float>(p, .01f); put<float>(p, -.03f); for (int i = 0; i < 3; i++) put<float>(p, 0); put<uint32_t>(p, 0); put<float>(p, .75f); put<int16_t>(p, 0); p.push_back(1); p.push_back(100); B f{0xFD, (uint8_t)p.size(), 0, 0, 5, 1, 1, 106, 0, 0}; f.insert(f.end(), p.begin(), p.end()); uint16_t c = x25(f, 1, 138); put<uint16_t>(f, c); FlowRx r; ck("MAVLink 2 OPTICAL_FLOW_RAD", run(r, f, s) == 1 && near(s.x, .5) && near(s.y, -1.5) && near(s.range, .75) && s.flowOk); }
  { B p; put<uint32_t>(p, 0); put<uint16_t>(p, 2); put<uint16_t>(p, 600); put<uint16_t>(p, 84); p.push_back(0); p.push_back(0); p.push_back(25); p.push_back(255); B f{0xFE, (uint8_t)p.size(), 5, 1, 1, 132}; f.insert(f.end(), p.begin(), p.end()); uint16_t c = x25(f, 1, 85); put<uint16_t>(f, c); FlowRx r; ck("MAVLink 1 DISTANCE_SENSOR", run(r, f, s) == 1 && near(s.range, .84) && s.rangeOk); }
  { FlowRx r; uint32_t q = 1; int k = 0; FlowSample t; for (int i = 0; i < 2000000; i++) { q = q * 1664525u + 1013904223u; k += r.feed(q >> 24, i, t); } printf("      2 million random bytes gave %d accepted frames\n", k); }
  printf("%s\n", bad ? "FLOW DECODER TESTS FAILED" : "FLOW DECODER TESTS PASSED"); return bad;
}
