// sbmeter firmware - state shared between the loop task (BLE / aggregation,
// main.cpp) and the network task (net.cpp). Implemented in main.cpp.
#pragma once
#include <stdint.h>

// Live per-device view (meter family only) for GET / and /api/status.
struct LiveDev {
  char addr[18];
  int model;            // type byte, -1 unknown
  bool seen;            // at least one advertisement since boot
  uint32_t lastSeenMs;  // millis() of the last advertisement
  int8_t rssi;          // last RSSI
  bool hasT;
  float temp;           // last temperature
  uint8_t hum;          // last humidity
  bool hasBat;
  uint8_t bat;
  uint32_t nCur;        // advertisements in the running interval
};

// Copies up to `max` entries under a lock; returns the count.
int appLiveSnapshot(LiveDev* out, int max);
uint32_t appIntervalS();
const char* appScanModeName();
uint32_t appBootId();
uint32_t appUptimeS();
void appScanApplied(uint16_t* itv, uint16_t* win);  // running BLE scan parameters (ms)

// v0.4.5: non-allowlisted SwitchBot meters seen since boot (discovery only)
struct UnknownDev {
  char addr[18];
  int model;
  int8_t bestRssi;
  uint32_t lastSeenS;
  uint32_t count;
};
int appUnknownSnapshot(UnknownDev* out, int max);
int appAllowList(char (*out)[18], int max);  // allowlisted addresses (empty = all allowed)
