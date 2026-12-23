// Decoder for optical flow + range modules (MicoAir MTF-02P, CORVON CV0850). Recognises the protocol by itself:
// Micolink, MSP v2 (INAV), CORVON and MAVLink v1/v2 (OPTICAL_FLOW_RAD, OPTICAL_FLOW, DISTANCE_SENSOR). Plain C++, tested on the PC.
#pragma once
#include <stdint.h>
struct FlowSample { bool hasRange = false, rangeOk = false, hasFlow = false, flowOk = false; float range = 0; float x = 0, y = 0; };   // m; rad/s in the axes of the module
enum FlowProto { FLOW_NONE = 0, FLOW_MICOLINK = 1, FLOW_MSP = 2, FLOW_CORVON = 3, FLOW_MAVLINK = 4 };
class FlowRx {
 public:
  int proto = FLOW_NONE; uint32_t frames = 0, errors = 0; float mspScale = 0.0085f;   // rad per MSP count: depends on the module, see the manual
  bool feed(uint8_t c, uint32_t us, FlowSample& out);                                 // true when a complete, valid message has arrived
 private:
  uint8_t b[300]; int n = 0; uint32_t lastMsp = 0; bool frame(int len, uint32_t us, FlowSample& o);
};
