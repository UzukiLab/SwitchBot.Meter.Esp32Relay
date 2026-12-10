// sbmeter firmware - record (rec) codec, segment index math, NDJSON formatting
//
// Pure logic (no Arduino / ESP-IDF dependencies) so it can be unit-tested on
// the host (see firmware/test/). Storage I/O lives in store.cpp.
//
// Binary record: 32 bytes, little-endian
//   off size field
//    0   4  seq        monotonic sequence number
//    4   4  ts         UNIX time UTC at record time, 0 = clock not synced
//    8   4  up         uptime seconds at record time (end of interval)
//   12   4  boot       random boot id
//   16   2  n          advertisements received (clamped to 65535)
//   18   2  meta       bits 0..11 el (interval length s, clamped 4095),
//                      bits 12..14 device index (0..7), bit 15 reserved (0)
//   20   2  t_avg      int16, degC x100; 0x8000 = no temperature (null)
//   22   2  t_min      int16, degC x10
//   24   1  t_span     uint8, (t_max - t_min) x10, clamped 0..254
//   25   1  h_min      uint8, %RH
//   26   2  h_avg      uint16, %RH x100
//   28   1  h_max      uint8, %RH
//   29   1  bat        uint8, %, 0xFF = null
//   30   2  rssi       int16, dBm x10; 0x8000 = null (n == 0)
// The device index refers to a small persistent device table (address and
// type byte) kept by store.cpp.
#pragma once
#include <stddef.h>
#include <stdint.h>

#define REC_SIZE 32
#define REC_MAX_DEVICES 8
#define REC_NULL_I16 ((int16_t)-32768)
#define REC_NULL_U8 0xFF
#define REC_EL_MAX 4095

struct RecData {
  uint32_t seq;
  uint32_t ts;
  uint32_t up;
  uint32_t boot;
  uint8_t dev;
  uint16_t n;
  uint16_t el;
  bool hasT;
  int16_t tAvg100;
  int16_t tMin10;
  int16_t tMax10;
  uint16_t hAvg100;
  uint8_t hMin, hMax;
  bool hasBat;
  uint8_t bat;
  bool hasRssi;
  int16_t rssi10;
};

void recClear(RecData& r);
// helpers to fill values from floating point aggregates (rounding + clamping)
int16_t recRoundI16(double v, double scale);
uint16_t recRoundU16(double v, double scale);

void recPack(const RecData& r, uint8_t out[REC_SIZE]);
// false when the bytes cannot be a valid record (erased flash, bad fields)
bool recUnpack(const uint8_t in[REC_SIZE], RecData& r);

// Writes v / 10^dec with exactly `dec` decimals ("-0.05", "13.30").
// Returns the number of chars written (excluding NUL), 0 if it does not fit.
size_t fmtFixed(char* buf, size_t cap, long v, int dec);

// One rec JSON object (no trailing newline). addr may be nullptr (unknown
// device -> null), type 0 = unknown (null). Returns length, 0 if cap too small.
#define REC_JSON_MAX 300
size_t recFormatJson(const RecData& r, const char* addr, uint8_t type, char* buf, size_t cap);

// ---------------------------------------------------------------------------
// Segment index. Records are stored in append-only segment files of up to
// SEG_RECS records; a segment's file name is the seq of its first record and
// seq is contiguous within a segment (seq = first + offset). The oldest
// segment is deleted when SEG_MAX segments exist and a new one is needed.
#define SEG_RECS 128  // 128 x 32 B = 4096 B = exactly one LittleFS block
#define SEG_MAX 24    // capacity 3072 records; see store.cpp for block budget
#define SEG_CAPACITY ((uint32_t)SEG_RECS * SEG_MAX)

struct SegIndex {
  uint32_t first[SEG_MAX + 1];
  uint16_t cnt[SEG_MAX + 1];
  int n;
  bool lastSealed;  // last segment must not be appended to (damaged / misaligned)

  void clear();
  // mount-time: insert a segment keeping ascending order; false if full
  bool insert(uint32_t firstSeq, uint16_t count);
  uint32_t total() const;
  uint32_t seqFirst() const;  // valid when total() > 0
  uint32_t seqLast() const;   // valid when total() > 0
  // Locates the first record with seq > since. Returns segment index and
  // offset, or -1 if there is none.
  int locate(uint32_t since, uint16_t* off) const;

  // Append planning for one record with sequence `seq`:
  //   needNew   - a new segment (named seq) must be created
  //   needEvict - the oldest segment must be deleted first (index 0)
  void planAppend(uint32_t seq, bool* needNew, bool* needEvict) const;
  // Applies the plan after the I/O succeeded.
  void commitAppend(uint32_t seq, bool createdNew, bool evicted);
  void removeOldest();
};

// ---------------------------------------------------------------------------
// seq persistence. The ring itself carries the last seq; additionally a
// "reserve" value R is kept in NVS with the invariant: every issued seq < R.
// R is advanced by SEQ_RESERVE_STEP only when next reaches it, i.e. one NVS
// write per SEQ_RESERVE_STEP records (~3.5 days with 2 devices / 10 min).
// If the ring is lost (format) the counter restarts at R, so seq never goes
// backwards as long as either the ring or NVS survives.
#define SEQ_RESERVE_STEP 1024
uint32_t seqInitNext(bool ringHasData, uint32_t ringLast, uint32_t reserve);
bool seqNeedReserve(uint32_t next, uint32_t reserve);
uint32_t seqNewReserve(uint32_t next);
