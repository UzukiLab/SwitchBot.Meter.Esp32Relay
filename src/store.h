// sbmeter firmware - persistent record ring on LittleFS (spiffs partition)
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "rec.h"

struct StoreIn {
  RecData r;        // seq / dev are assigned by storeAppend
  const char* addr; // "aa:bb:cc:dd:ee:ff"
  int model;        // type byte, -1 unknown
};

struct StoreStats {
  bool ok;
  uint32_t first;     // oldest seq in the ring (== next seq when empty)
  uint32_t last;      // last issued seq (0 if none ever)
  uint32_t count;
  uint32_t capacity;  // records
  uint32_t segments;
  uint32_t fsUsed, fsTotal;  // bytes
};

// Mounts (formats on failure, emitting err), rebuilds the index, restores seq.
bool storeInit();
// Appends records (assigning seq and device index). Returns number stored.
int storeAppend(StoreIn* in, int n);
// Reads up to `max` records with seq > since, ascending (at most one segment
// per call: call again with since = last returned seq). Returns count.
int storeRead(uint32_t since, RecData* out, int max);
// Device table lookup for formatting. type 0 = unknown.
bool storeDevInfo(uint8_t idx, char addr[18], uint8_t* type);
void storeStats(StoreStats& s);
// Formats a record as one rec JSON object (no newline) using the device
// table. Returns length, 0 on failure.
size_t storeFormat(const RecData& r, char* buf, size_t cap);
