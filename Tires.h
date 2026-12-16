#pragma once
#include <stdint.h>
#include <stddef.h>

constexpr uint32_t expiryMs = 60000;
constexpr float clearMargin = 1.0f;
constexpr bool signedTemperature = false; // Confirm against a cold sensor capture.
struct Wheel {
  const char *address;
  float minimum;
  uint32_t pressureId, statusId, temperatureId;
};
constexpr Wheel wheels[] = {
  {"98:58:8A:18:65:44",30,0x1E202627,0x1E212627,0x1E202004},
  {"98:58:8A:18:61:05",30,0x1E206627,0x1E216627,0x1E206004},
  {"98:58:8A:18:64:F1",30,0x1E20A627,0x1E21A627,0x1E20A004},
  {"98:58:8A:18:61:35",30,0x1E20E627,0x1E21E627,0x1E20E004}
};
constexpr uint32_t analogIds[] = {0x1E202629,0x1E206629};

struct Tire {
  float psi, fahrenheit;
  uint32_t seen, packets, rejected;
  bool valid, low;

  constexpr void expire(uint32_t now) {
    if (uint32_t(now - seen) >= expiryMs) valid = false;
  }
  constexpr bool healthy() const { return valid && !low; }
  constexpr bool ingest(const uint8_t *p, size_t n, uint32_t now, float minimum) {
    if (!p || n < 24) { ++rejected; return false; }
    psi = ((p[20] << 8) | p[21]) * (14.5037738f / 10000.0f);
    int32_t raw = (p[22] << 8) | p[23];
    if (signedTemperature && raw >= 32768) raw -= 65536;
    fahrenheit = raw / 100.0f * 1.8f + 32.0f;
    low = psi <= 0 || psi < minimum + (low ? clearMargin : 0);
    seen = now;
    valid = true;
    ++packets;
    return true;
  }
};

// Compile-time regression cases run on every firmware build.
constexpr bool tireChecks() {
  Tire t{};
  uint8_t packet[24]={};
  if (t.healthy() || t.ingest(packet,23,1,30) || t.valid) return false;
  packet[22]=9; packet[23]=246; // 25.50 C
  t.ingest(packet,24,2,30);
  if (t.healthy() || !t.low || t.fahrenheit<77.89f || t.fahrenheit>77.91f) return false;
  packet[20]=82; // 30.45 psi, still below the clearing threshold
  t.ingest(packet,24,3,30);
  if (t.healthy()) return false;
  packet[20]=90;
  uint32_t start=0xfffffff0U;
  t.ingest(packet,24,start,30);
  if (!t.healthy() || t.ingest(nullptr,0,12,30) || t.seen!=start) return false;
  t.expire(start+expiryMs-1);
  if (!t.healthy()) return false;
  t.expire(start+expiryMs);
  return !t.healthy() && t.packets==3 && t.rejected==2;
}
static_assert(tireChecks(),"TPMS decoding or timeout regression");
