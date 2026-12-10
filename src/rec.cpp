// sbmeter firmware - record codec / segment index / NDJSON (pure logic)
#include "rec.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static void put16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
static void put32(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}
static uint16_t get16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

void recClear(RecData& r) {
  memset(&r, 0, sizeof(r));
  r.tAvg100 = REC_NULL_I16;
  r.rssi10 = REC_NULL_I16;
  r.bat = REC_NULL_U8;
}

int16_t recRoundI16(double v, double scale) {
  double x = floor(v * scale + 0.5);
  if (x > 32767) x = 32767;
  if (x < -32767) x = -32767;  // -32768 is the null marker
  return (int16_t)x;
}

uint16_t recRoundU16(double v, double scale) {
  double x = floor(v * scale + 0.5);
  if (x > 65535) x = 65535;
  if (x < 0) x = 0;
  return (uint16_t)x;
}

void recPack(const RecData& r, uint8_t out[REC_SIZE]) {
  memset(out, 0, REC_SIZE);
  put32(out + 0, r.seq);
  put32(out + 4, r.ts);
  put32(out + 8, r.up);
  put32(out + 12, r.boot);
  put16(out + 16, r.n);
  uint16_t el = r.el > REC_EL_MAX ? REC_EL_MAX : r.el;
  put16(out + 18, (uint16_t)(el | ((uint16_t)(r.dev & 7) << 12)));
  if (r.hasT) {
    int16_t ta = r.tAvg100 == REC_NULL_I16 ? (int16_t)-32767 : r.tAvg100;
    put16(out + 20, (uint16_t)ta);
    put16(out + 22, (uint16_t)r.tMin10);
    int span = (int)r.tMax10 - (int)r.tMin10;
    if (span < 0) span = 0;
    if (span > 254) span = 254;
    out[24] = (uint8_t)span;
    out[25] = r.hMin;
    put16(out + 26, r.hAvg100);
    out[28] = r.hMax;
  } else {
    put16(out + 20, (uint16_t)REC_NULL_I16);
  }
  out[29] = r.hasBat ? r.bat : REC_NULL_U8;
  put16(out + 30, (uint16_t)(r.hasRssi ? (r.rssi10 == REC_NULL_I16 ? -32767 : r.rssi10) : REC_NULL_I16));
}

bool recUnpack(const uint8_t in[REC_SIZE], RecData& r) {
  recClear(r);
  r.seq = get32(in + 0);
  if (r.seq == 0xFFFFFFFFu) return false;
  r.ts = get32(in + 4);
  r.up = get32(in + 8);
  r.boot = get32(in + 12);
  r.n = get16(in + 16);
  uint16_t meta = get16(in + 18);
  if (meta & 0x8000) return false;
  r.el = meta & 0x0FFF;
  r.dev = (uint8_t)((meta >> 12) & 7);
  int16_t ta = (int16_t)get16(in + 20);
  if (ta != REC_NULL_I16) {
    r.hasT = true;
    r.tAvg100 = ta;
    r.tMin10 = (int16_t)get16(in + 22);
    r.tMax10 = (int16_t)(r.tMin10 + in[24]);
    r.hMin = in[25];
    r.hAvg100 = get16(in + 26);
    r.hMax = in[28];
  }
  if (in[29] != REC_NULL_U8) {
    r.hasBat = true;
    r.bat = in[29];
  }
  int16_t rs = (int16_t)get16(in + 30);
  if (rs != REC_NULL_I16) {
    r.hasRssi = true;
    r.rssi10 = rs;
  }
  return true;
}

size_t fmtFixed(char* buf, size_t cap, long v, int dec) {
  if (dec < 0) dec = 0;
  if (dec > 9) dec = 9;
  bool neg = v < 0;
  unsigned long a = neg ? (unsigned long)(-(v + 1)) + 1UL : (unsigned long)v;
  // digits in reverse order
  char rev[32];
  int n = 0;
  do {
    rev[n++] = (char)('0' + a % 10);
    a /= 10;
  } while (a || n <= dec);  // at least one integer digit
  size_t len = (size_t)n + (neg ? 1 : 0) + (dec ? 1 : 0);
  if (len >= cap) return 0;
  size_t o = 0;
  if (neg) buf[o++] = '-';
  for (int i = n - 1; i >= 0; i--) {
    buf[o++] = rev[i];
    if (dec && i == dec) buf[o++] = '.';
  }
  buf[o] = 0;
  return o;
}

namespace {
struct Out {
  char* b;
  size_t cap;
  size_t n;
  bool ovf;
  void raw(const char* s) {
    size_t l = strlen(s);
    if (n + l >= cap) {
      ovf = true;
      return;
    }
    memcpy(b + n, s, l);
    n += l;
    b[n] = 0;
  }
  void key(const char* k) {
    raw(",\"");
    raw(k);
    raw("\":");
  }
  void u(const char* k, unsigned long v) {
    char t[16];
    snprintf(t, sizeof(t), "%lu", v);
    key(k);
    raw(t);
  }
  void fx(const char* k, long v, int dec) {
    char t[24];
    key(k);
    if (fmtFixed(t, sizeof(t), v, dec)) raw(t);
    else ovf = true;
  }
  void nul(const char* k) {
    key(k);
    raw("null");
  }
};
}  // namespace

size_t recFormatJson(const RecData& r, const char* addr, uint8_t type, char* buf, size_t cap) {
  if (!buf || cap < 2) return 0;
  Out o{buf, cap, 0, false};
  buf[0] = 0;
  char t[24];
  snprintf(t, sizeof(t), "%lu", (unsigned long)r.seq);
  o.raw("{\"t\":\"rec\",\"seq\":");
  o.raw(t);
  snprintf(t, sizeof(t), "\"%08lx\"", (unsigned long)r.boot);
  o.key("boot");
  o.raw(t);
  o.u("up", r.up);
  o.u("ts", r.ts);
  o.key("addr");
  if (addr) {
    o.raw("\"");
    o.raw(addr);
    o.raw("\"");
  } else {
    o.raw("null");
  }
  o.key("type");
  if (type == 0) {
    o.raw("null");
  } else if (type > 0x20 && type < 0x7f && type != '"' && type != '\\') {
    char c[4] = {'"', (char)type, '"', 0};
    o.raw(c);
  } else {
    snprintf(t, sizeof(t), "\"0x%02x\"", type);
    o.raw(t);
  }
  o.u("n", r.n);
  o.u("el", r.el);
  if (r.hasT) {
    o.fx("t_avg", r.tAvg100, 2);
    o.fx("t_min", r.tMin10, 1);
    o.fx("t_max", r.tMax10, 1);
    o.fx("h_avg", r.hAvg100, 2);
    o.u("h_min", r.hMin);
    o.u("h_max", r.hMax);
  } else {
    o.nul("t_avg");
    o.nul("t_min");
    o.nul("t_max");
    o.nul("h_avg");
    o.nul("h_min");
    o.nul("h_max");
  }
  if (r.hasBat) o.u("bat", r.bat);
  else o.nul("bat");
  if (r.hasRssi) o.fx("rssi", r.rssi10, 1);
  else o.nul("rssi");
  o.raw("}");
  if (o.ovf) {
    buf[0] = 0;
    return 0;
  }
  return o.n;
}

// ---------------------------------------------------------------------------
void SegIndex::clear() {
  n = 0;
  lastSealed = false;
}

bool SegIndex::insert(uint32_t firstSeq, uint16_t count) {
  if (n >= SEG_MAX + 1) return false;
  int i = n;
  while (i > 0 && first[i - 1] > firstSeq) {
    first[i] = first[i - 1];
    cnt[i] = cnt[i - 1];
    i--;
  }
  first[i] = firstSeq;
  cnt[i] = count;
  n++;
  return true;
}

uint32_t SegIndex::total() const {
  uint32_t t = 0;
  for (int i = 0; i < n; i++) t += cnt[i];
  return t;
}

uint32_t SegIndex::seqFirst() const {
  for (int i = 0; i < n; i++)
    if (cnt[i]) return first[i];
  return 0;
}

uint32_t SegIndex::seqLast() const {
  for (int i = n - 1; i >= 0; i--)
    if (cnt[i]) return first[i] + cnt[i] - 1;
  return 0;
}

int SegIndex::locate(uint32_t since, uint16_t* off) const {
  for (int i = 0; i < n; i++) {
    if (!cnt[i]) continue;
    uint32_t last = first[i] + cnt[i] - 1;
    if (last <= since) continue;
    if (first[i] > since) {
      *off = 0;
    } else {
      *off = (uint16_t)(since - first[i] + 1);
    }
    return i;
  }
  return -1;
}

void SegIndex::planAppend(uint32_t seq, bool* needNew, bool* needEvict) const {
  bool nw = n == 0 || lastSealed || cnt[n - 1] >= SEG_RECS || first[n - 1] + cnt[n - 1] != seq;
  *needNew = nw;
  *needEvict = nw && n >= SEG_MAX;
}

void SegIndex::removeOldest() {
  if (n <= 0) return;
  for (int i = 1; i < n; i++) {
    first[i - 1] = first[i];
    cnt[i - 1] = cnt[i];
  }
  n--;
}

void SegIndex::commitAppend(uint32_t seq, bool createdNew, bool evicted) {
  if (evicted) removeOldest();
  if (createdNew) {
    first[n] = seq;
    cnt[n] = 1;
    n++;
    lastSealed = false;
  } else if (n > 0) {
    cnt[n - 1]++;
  }
}

// ---------------------------------------------------------------------------
uint32_t seqInitNext(bool ringHasData, uint32_t ringLast, uint32_t reserve) {
  if (ringHasData) return ringLast + 1;
  return reserve > 1 ? reserve : 1;
}

bool seqNeedReserve(uint32_t next, uint32_t reserve) { return next >= reserve; }

uint32_t seqNewReserve(uint32_t next) { return next + SEQ_RESERVE_STEP; }
