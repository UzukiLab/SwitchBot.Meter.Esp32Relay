// sbmeter firmware - ESP32 x SwitchBot thermo-hygrometer reader
//
// Interface contract: ../SPEC.md (JSON lines on serial 115200, commands, boot
// behaviour) and ../SPEC_WIFI.md (v0.4.0: records, Wi-Fi, HTTP API, portal).
// Protocol facts and their verification status: see the comment block in adv.cpp.
//
// Threading model: NimBLE callbacks (scan results, notifications) run in the
// NimBLE host task and ONLY copy data into FreeRTOS queues. All parsing,
// JSON output and command handling happens in the Arduino loop task.
// v0.4.0: Wi-Fi / HTTP run in a separate "net" task (net.cpp); it reads the
// aggregation state only through appLiveSnapshot() (mutex) and records
// through store.cpp (mutex). Every sb_agg emitted is also stored as a rec.
//
// Safety: the firmware never sends SwitchBot setting commands on its own.
// Automatic SwitchBot commands are limited to the documented read-only
// queries (0x57 0x02 basic info; for meters also 0x57 0x0F 0x31 read values
// and 0x57 0x0F 0x14 read hardware version). `sbcmd` sends arbitrary bytes
// only when the user explicitly types it.
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <esp_mac.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <time.h>
#include <algorithm>
#include <vector>

#include "adv.h"
#include "app.h"
#include "config.h"
#include "diag.h"
#include "net.h"
#include "out.h"
#include "rec.h"
#include "store.h"

// Loop task stack: JSON lines are built on the stack (~1.5 KB each) and the
// gatt/scan call chains nest several of them; the 8 KB default is too tight.
SET_LOOP_TASK_STACK_SIZE(16 * 1024);

// ---------------------------------------------------------------------------
// state
static NimBLEScan* gScan = nullptr;
static QueueHandle_t gAdvQ = nullptr;
static QueueHandle_t gNotifyQ = nullptr;
static volatile bool gScanEnded = false;
static volatile bool gWatchOn = false;  // user/boot requested watch mode
static volatile bool gBusy = false;  // scan/gatt in progress (watch paused); read by the NimBLE callback
static bool gBootDone = false;
static volatile uint32_t gAdvDrops = 0;
static volatile uint32_t gNotifyDrops = 0;
static uint32_t gWatchEmitted = 0;
static uint8_t gScanMode = SBM_DEFAULT_SCANMODE;
static bool gRaw = false;                 // also emit per-advertisement `sb` lines
static uint32_t gAggIntervalS = SBM_AGG_INTERVAL_DEFAULT_S;
static bool gBurst = false;               // auto mode: active burst in progress
static uint32_t gBurstStartMs = 0;
static uint32_t gLastActiveMs = 0;        // start of the last active scan / burst
static uint32_t gNextBoundaryS = 0;       // uptime (s) at which the interval ends
static uint32_t gIntervalStartS = 0;
static uint32_t gBootId = 0;              // random per boot (rec.boot)
static uint16_t gScanItvOverride = 0;     // `scanwin` (ms, 0 = automatic)
static uint16_t gScanWinOverride = 0;
static volatile uint32_t gAdvFiltered = 0;  // non-SwitchBot adverts dropped in the callback (watch)
static SemaphoreHandle_t gAggMtx = nullptr; // guards gAgg against the net task's snapshot
static uint32_t gRecStored = 0;
static uint16_t gScanItvApplied = 0;      // parameters of the scan actually running (v0.4.4)
static uint16_t gScanWinApplied = 0;
#define MAX_UNSEEN_S (24UL * 3600UL)      // drop a tracked meter after 24 h without adverts

static uint32_t uptimeS() { return (uint32_t)(esp_timer_get_time() / 1000000LL); }
static const char* scanModeName(uint8_t m) {
  return m == SBM_SCANMODE_PASSIVE ? "passive" : (m == SBM_SCANMODE_ACTIVE ? "active" : "auto");
}
// scan type used by the watch scan right now
static bool watchActive() {
  return gScanMode == SBM_SCANMODE_ACTIVE || (gScanMode == SBM_SCANMODE_AUTO && gBurst);
}

struct NotifyRec {
  uint16_t handle;
  bool isNotify;
  bool trunc;
  uint16_t len;
  char uuid[40];
  uint8_t data[200];
};

// address -> (type, model) cache, filled from scan/watch
struct AddrInfo {
  char addr[18];
  uint8_t type;
  int model;
  bool sb;
  uint32_t seen;
};
#define ADDR_CACHE_N 48
static AddrInfo gAddrCache[ADDR_CACHE_N];

// watch throttle table, keyed by address
struct Throttle {
  char addr[18];
  uint32_t last;
  uint32_t sig;
  bool used;
};
#define THROTTLE_N 32
static Throttle gThrottle[THROTTLE_N];

// ---------------------------------------------------------------------------
// interval aggregation (meter-family devices only)
struct Agg {
  bool used;
  char addr[18];
  int model;
  // per interval
  uint32_t n;       // advertisement samples received
  uint32_t nT;      // samples with a decoded temperature
  double tSum, hSum, rSum;
  float tMin, tMax, tLast;
  uint8_t hMin, hMax, hLast;
  int8_t rMin, rMax;
  // last known (kept across intervals and passive periods)
  bool hasBat; uint8_t bat; uint32_t batAt;
  uint8_t mfgLen; uint8_t mfg[32];
  bool hasSvc; uint8_t svcLen; uint8_t svc[24]; uint32_t svcAt;
  // live view (GET / and /api/status)
  bool seen; uint32_t lastSeenMs; int8_t lastRssi;
  bool hasLastT; float lastT; uint8_t lastH;
};
namespace {
struct AggLock {
  AggLock() { if (gAggMtx) xSemaphoreTake(gAggMtx, portMAX_DELAY); }
  ~AggLock() { if (gAggMtx) xSemaphoreGive(gAggMtx); }
};
}  // namespace
static Agg gAgg[SBM_AGG_MAX_DEVICES];
static const AddrInfo* findAddr(const char* addr);
static void cacheAddr(const char* addr, uint8_t type, int model, bool sb);

static void aggResetInterval(Agg& a) {
  a.n = a.nT = 0;
  a.tSum = a.hSum = a.rSum = 0;
  a.tMin = a.tMax = a.tLast = 0;
  a.hMin = a.hMax = a.hLast = 0;
  a.rMin = a.rMax = 0;
}

static void aggStart() {
  AggLock lk;
  for (auto& a : gAgg) if (a.used) aggResetInterval(a);
  uint32_t up = uptimeS();
  gIntervalStartS = up;
  gNextBoundaryS = (up / gAggIntervalS + 1) * gAggIntervalS;
}

static Agg* aggFind(const char* addr) {
  for (auto& a : gAgg) if (a.used && !strcmp(a.addr, addr)) return &a;
  return nullptr;
}

// ---------------------------------------------------------------------------
// v0.4.4: persisted list of tracked meters (NVS blob "meters", 8 x {mac, type}),
// written only when the list changes, restored at boot so known meters are
// aggregated (n=0 rows while unseen) even if the boot scan misses them.
#define KNOWN_BLOB_LEN (SBM_AGG_MAX_DEVICES * 7)
static uint8_t gKnownSaved[KNOWN_BLOB_LEN];

static bool macFromStr(const char* s, uint8_t m[6]) {
  unsigned v[6];
  if (sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
  for (int i = 0; i < 6; i++) m[i] = (uint8_t)v[i];
  return true;
}

// caller holds AggLock (or runs before the net task exists)
static void saveKnownMeters() {
  uint8_t blob[KNOWN_BLOB_LEN];
  memset(blob, 0, sizeof(blob));
  int k = 0;
  for (auto& a : gAgg) {
    if (!a.used || a.model < 0 || !macFromStr(a.addr, blob + k * 7)) continue;
    blob[k * 7 + 6] = (uint8_t)a.model;
    k++;
  }
  if (!memcmp(blob, gKnownSaved, sizeof(blob))) return;  // unchanged: no NVS write
  Preferences p;
  if (p.begin("sbmeter", false)) {
    p.putBytes("meters", blob, sizeof(blob));
    p.end();
    memcpy(gKnownSaved, blob, sizeof(blob));
  }
}

static void diagMeter(const char* ev, const Agg& a, const char* why) {
  DIAG_BEGIN(d, ev);
  char ty[8];
  if (a.model > 0x20 && a.model < 0x7f) snprintf(ty, sizeof(ty), "%c", a.model);
  else snprintf(ty, sizeof(ty), "0x%02x", a.model & 0xff);
  d.str("addr", a.addr).str("type", ty).str("why", why);
  diagCommit(d);
  JLine("info").str("msg", ev).str("addr", a.addr).str("type", ty).str("why", why).emit();
}

// ---------------------------------------------------------------------------
// v0.4.5: allowlist (NVS blob "allow": count + 8 x mac). Non-empty -> only
// these meters are tracked / recorded / shown. Seeded once from config.h.
static char gAllow[SBM_AGG_MAX_DEVICES][18];
static int gAllowN = 0;

static bool isAllowed(const char* addr) {
  if (gAllowN == 0) return true;
  for (int i = 0; i < gAllowN; i++)
    if (!strcmp(gAllow[i], addr)) return true;
  return false;
}

static void saveAllow() {
  uint8_t blob[1 + SBM_AGG_MAX_DEVICES * 6];
  memset(blob, 0, sizeof(blob));
  blob[0] = (uint8_t)gAllowN;
  for (int i = 0; i < gAllowN; i++) macFromStr(gAllow[i], blob + 1 + i * 6);
  Preferences p;
  if (p.begin("sbmeter", false)) {
    p.putBytes("allow", blob, sizeof(blob));
    p.end();
  }
}

static void loadAllow() {
  uint8_t blob[1 + SBM_AGG_MAX_DEVICES * 6];
  memset(blob, 0, sizeof(blob));
  bool have = false;
  Preferences p;
  if (p.begin("sbmeter", true)) {
    have = p.isKey("allow");
    if (have) p.getBytes("allow", blob, sizeof(blob));
    p.end();
  }
  gAllowN = 0;
  if (!have) {  // first boot of >= 0.4.5: seed from config.h
    static const char* seed[] = {SBM_ALLOWLIST_SEED};
    for (const char* a : seed)
      if (a && a[0] && gAllowN < SBM_AGG_MAX_DEVICES) snprintf(gAllow[gAllowN++], 18, "%s", a);
    saveAllow();
    DIAG_BEGIN(d, "allow_seeded");
    d.num("count", gAllowN);
    diagCommit(d);
    return;
  }
  int n = blob[0] > SBM_AGG_MAX_DEVICES ? SBM_AGG_MAX_DEVICES : blob[0];
  for (int i = 0; i < n; i++) {
    const uint8_t* m = blob + 1 + i * 6;
    snprintf(gAllow[gAllowN++], 18, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
  }
}

// RAM-only discovery list of non-allowlisted meters (never recorded)
struct UnknownMeter {
  bool used;
  char addr[18];
  int model;
  int8_t bestRssi;
  uint32_t lastSeenMs;
  uint32_t count;
};
static UnknownMeter gUnknown[SBM_AGG_MAX_DEVICES];

// caller holds AggLock
static void noteUnknown(const char* addr, int model, int8_t rssi) {
  UnknownMeter* u = nullptr;
  for (auto& e : gUnknown)
    if (e.used && !strcmp(e.addr, addr)) u = &e;
  if (!u) {
    for (auto& e : gUnknown)
      if (!e.used) { u = &e; break; }
    if (!u) {  // replace the least recently seen
      u = &gUnknown[0];
      for (auto& e : gUnknown)
        if (e.lastSeenMs < u->lastSeenMs) u = &e;
    }
    memset(u, 0, sizeof(*u));
    u->used = true;
    snprintf(u->addr, sizeof(u->addr), "%s", addr);
    u->model = model;
    u->bestRssi = rssi;
    char ty[8];
    if (model > 0x20 && model < 0x7f) snprintf(ty, sizeof(ty), "%c", model);
    else snprintf(ty, sizeof(ty), "0x%02x", model & 0xff);
    DIAG_BEGIN(d, "meter_unknown_seen");
    d.str("addr", addr).str("type", ty).num("rssi", rssi);
    diagCommit(d);
  }
  if (model >= 0) u->model = model;
  if (rssi > u->bestRssi) u->bestRssi = rssi;
  u->lastSeenMs = millis();
  u->count++;
}

static void loadKnownMeters() {
  uint8_t blob[KNOWN_BLOB_LEN];
  memset(blob, 0, sizeof(blob));
  Preferences p;
  if (p.begin("sbmeter", true)) {
    if (p.isKey("meters")) p.getBytes("meters", blob, sizeof(blob));
    p.end();
  }
  memcpy(gKnownSaved, blob, sizeof(blob));
  int n = 0;
  bool dropped = false;
  for (int k = 0; k < SBM_AGG_MAX_DEVICES; k++) {
    const uint8_t* e = blob + k * 7;
    if (!sbIsMeterFamily(e[6])) continue;
    char addr[18];
    snprintf(addr, sizeof(addr), "%02x:%02x:%02x:%02x:%02x:%02x", e[0], e[1], e[2], e[3], e[4], e[5]);
    if (!isAllowed(addr)) {  // v0.4.5: e.g. someone else's meter persisted by 0.4.4
      DIAG_BEGIN(d, "meter_removed");
      d.str("addr", addr).str("why", "not_allowlisted");
      diagCommit(d);
      dropped = true;
      continue;
    }
    Agg& a = gAgg[n++];
    memset(&a, 0, sizeof(a));
    a.used = true;
    snprintf(a.addr, sizeof(a.addr), "%02x:%02x:%02x:%02x:%02x:%02x", e[0], e[1], e[2], e[3], e[4], e[5]);
    a.model = e[6];
    aggResetInterval(a);
    cacheAddr(a.addr, BLE_ADDR_RANDOM, a.model, true);  // SwitchBot: random static address
    diagMeter("meter_restored", a, "nvs");
  }
  if (dropped) saveKnownMeters();
}

// Meter recognised from manufacturer data alone (passive scan, no service
// data): company 0x0969, payload bytes 0..5 == advertiser MAC, payload length
// 11 (Meter 'T' family, 13 B incl. company id) or 12 (outdoor 'w', 14 B), and a
// plausible humidity. Returns the provisional type byte or -1.
static int mfgMeterGuess(const AdvRecord& r, const ParsedAdv& p) {
  AdvField m;
  if (!sbMfgData(p, m) || (m.n != 11 && m.n != 12)) return -1;
  uint8_t mac[6];
  if (!macFromStr(r.addr, mac) || memcmp(m.p, mac, 6)) return -1;
  if ((m.p[10] & 0x7F) > 100) return -1;
  return m.n == 11 ? 'T' : 'w';
}

// Updates last-known fields; counts the sample into the interval stats when
// `count` is set (watch), not for manual scan seeding.
static void aggUpdate(const AdvRecord& r, const ParsedAdv& p, const SbDecoded& d, bool count) {
  AggLock lk;
  Agg* a = aggFind(r.addr);
  if (!a) {
    int model = d.model;
    const char* why = "svc_data";
    if (model < 0) {  // passive: service data may be missing, use remembered type
      const AddrInfo* ai = findAddr(r.addr);
      if (ai) { model = ai->model; why = "remembered"; }
    }
    if (model < 0) { model = mfgMeterGuess(r, p); why = "mfg_data"; }
    if (!sbIsMeterFamily(model)) return;
    if (!isAllowed(r.addr)) {  // v0.4.5: discovery only, never recorded
      noteUnknown(r.addr, model, r.rssi);
      return;
    }
    for (auto& e : gAgg) if (!e.used) { a = &e; break; }
    if (!a) return;  // table full
    memset(a, 0, sizeof(*a));
    a->used = true;
    strncpy(a->addr, r.addr, 17);
    a->model = model;
    aggResetInterval(*a);
    diagMeter("meter_added", *a, why);
    saveKnownMeters();
  } else if (d.model >= 0 && d.model != a->model && sbIsMeterFamily(d.model)) {
    a->model = d.model;  // e.g. provisional type from mfg data confirmed by service data
    saveKnownMeters();
  }
  uint32_t now = millis();
  a->seen = true;
  a->lastSeenMs = now;
  a->lastRssi = r.rssi;
  if (d.hasTemp) { a->hasLastT = true; a->lastT = d.tempC; a->lastH = d.humidity; }
  if (count) {
    a->n++;
    if (a->n == 1) a->rMin = a->rMax = r.rssi;
    a->rSum += r.rssi;
    if (r.rssi < a->rMin) a->rMin = r.rssi;
    if (r.rssi > a->rMax) a->rMax = r.rssi;
    if (d.hasTemp) {
      if (a->nT == 0) {
        a->tMin = a->tMax = d.tempC;
        a->hMin = a->hMax = d.humidity;
      }
      a->nT++;
      a->tSum += d.tempC;
      a->hSum += d.humidity;
      if (d.tempC < a->tMin) a->tMin = d.tempC;
      if (d.tempC > a->tMax) a->tMax = d.tempC;
      if (d.humidity < a->hMin) a->hMin = d.humidity;
      if (d.humidity > a->hMax) a->hMax = d.humidity;
      a->tLast = d.tempC;
      a->hLast = d.humidity;
    }
  }
  if (d.hasBattery) { a->hasBat = true; a->bat = d.battery; a->batAt = now; }
  AdvField m;
  if (sbMfgData(p, m) && m.n + 2 <= sizeof(a->mfg)) {
    a->mfgLen = (uint8_t)(m.n + 2);
    memcpy(a->mfg, m.p - 2, a->mfgLen);
  }
  const AdvField* sv = sbServiceData(p);
  if (sv && sv->n <= sizeof(a->svc)) {
    a->hasSvc = true;
    a->svcLen = sv->n;
    memcpy(a->svc, sv->p, sv->n);
    a->svcAt = now;
  }
}

static void emitAggs(uint32_t elapsedS) {
  StoreIn recs[SBM_AGG_MAX_DEVICES];
  int nRec = 0;
  {
  AggLock lk;
  uint32_t now = millis();
  uint32_t upNow = uptimeS();
  time_t tNow = time(nullptr);
  uint32_t ts = tNow > 1700000000 ? (uint32_t)tNow : 0;  // 0 = NTP not synced
  for (auto& a : gAgg) {
    if (!a.used) continue;
    {  // the same interval as a persistent rec (SPEC_WIFI)
      StoreIn& si = recs[nRec++];
      RecData& r = si.r;
      recClear(r);
      r.ts = ts;
      r.up = upNow;
      r.boot = gBootId;
      r.n = a.n > 65535 ? 65535 : (uint16_t)a.n;
      r.el = elapsedS > REC_EL_MAX ? REC_EL_MAX : (uint16_t)elapsedS;
      if (a.nT) {
        r.hasT = true;
        r.tAvg100 = recRoundI16(a.tSum / a.nT, 100);
        r.tMin10 = recRoundI16(a.tMin, 10);
        r.tMax10 = recRoundI16(a.tMax, 10);
        r.hAvg100 = recRoundU16(a.hSum / a.nT, 100);
        r.hMin = a.hMin;
        r.hMax = a.hMax;
      }
      if (a.n && a.hasBat) { r.hasBat = true; r.bat = a.bat; }
      if (a.n) { r.hasRssi = true; r.rssi10 = recRoundI16(a.rSum / a.n, 10); }
      si.addr = a.addr;  // gAgg entries are never freed, pointer stays valid
      si.model = a.model;
    }
    JLine j("sb_agg");
    j.str("addr", a.addr);
    j.openObj("model");
    if (a.model >= 0) {
      j.hexByte("byte", (uint8_t)a.model);
      char c[2] = {(char)a.model, 0};
      if (a.model >= 0x20 && a.model < 0x7f) j.str("chr", c); else j.null("chr");
    } else {
      j.null("byte").null("chr");
    }
    j.str("name", sbModelName(a.model)).closeObj();
    j.unum("interval_s", gAggIntervalS).unum("elapsed_s", elapsedS).unum("uptime_s", uptimeS());
    j.unum("n", a.n);
    if (a.nT) {
      j.openObj("temp_c").flt("avg", (float)(a.tSum / a.nT), 2).flt("min", a.tMin, 1)
          .flt("max", a.tMax, 1).flt("last", a.tLast, 1).closeObj();
      j.openObj("humidity").flt("avg", (float)(a.hSum / a.nT), 2).unum("min", a.hMin)
          .unum("max", a.hMax).unum("last", a.hLast).closeObj();
    } else {
      j.null("temp_c").null("humidity");
    }
    if (a.hasBat) j.unum("battery", a.bat).unum("battery_age_s", (now - a.batAt) / 1000);
    else j.null("battery").null("battery_age_s");
    if (a.n) {
      j.openObj("rssi").flt("avg", (float)(a.rSum / a.n), 2).num("min", a.rMin).num("max", a.rMax).closeObj();
    } else {
      j.null("rssi");
    }
    if (a.n && a.mfgLen) j.hex("mfg", a.mfg, a.mfgLen); else j.null("mfg");
    if (a.hasSvc) j.hex("svc_data", a.svc, a.svcLen).unum("svc_age_s", (now - a.svcAt) / 1000);
    else j.null("svc_data").null("svc_age_s");
    j.emit();
    aggResetInterval(a);
    bool stale = a.seen ? (now - a.lastSeenMs) / 1000 > MAX_UNSEEN_S : upNow > MAX_UNSEEN_S;
    if (stale) {
      diagMeter("meter_removed", a, "unseen_24h");
      a.used = false;
      saveKnownMeters();
    }
  }
  }
  if (nRec) gRecStored += (uint32_t)storeAppend(recs, nRec);
}

static void aggTick() {
  uint32_t up = uptimeS();
  if (up < gNextBoundaryS) return;
  uint32_t elapsed = up - gIntervalStartS;
  gIntervalStartS = up;
  gNextBoundaryS = (up / gAggIntervalS + 1) * gAggIntervalS;
  emitAggs(elapsed);
}

// ---------------------------------------------------------------------------
// helpers
static const char* addrTypeStr(uint8_t t) {
  switch (t) {
    case BLE_ADDR_PUBLIC: return "public";
    case BLE_ADDR_RANDOM: return "random";
    case BLE_ADDR_PUBLIC_ID: return "public_id";
    case BLE_ADDR_RANDOM_ID: return "random_id";
    default: return "unknown";
  }
}

static void cacheAddr(const char* addr, uint8_t type, int model, bool sb) {
  int freeIdx = -1, oldest = 0;
  for (int i = 0; i < ADDR_CACHE_N; i++) {
    if (gAddrCache[i].addr[0] == 0) {
      if (freeIdx < 0) freeIdx = i;
      continue;
    }
    if (!strcmp(gAddrCache[i].addr, addr)) {
      gAddrCache[i].type = type;
      if (model >= 0) gAddrCache[i].model = model;
      gAddrCache[i].sb = gAddrCache[i].sb || sb;
      gAddrCache[i].seen = millis();
      return;
    }
    if (gAddrCache[i].seen < gAddrCache[oldest].seen) oldest = i;
  }
  int idx = freeIdx >= 0 ? freeIdx : oldest;
  strncpy(gAddrCache[idx].addr, addr, 17);
  gAddrCache[idx].addr[17] = 0;
  gAddrCache[idx].type = type;
  gAddrCache[idx].model = model;
  gAddrCache[idx].sb = sb;
  gAddrCache[idx].seen = millis();
}

static const AddrInfo* findAddr(const char* addr) {
  for (int i = 0; i < ADDR_CACHE_N; i++)
    if (gAddrCache[i].addr[0] && !strcmp(gAddrCache[i].addr, addr)) return &gAddrCache[i];
  return nullptr;
}

static void fillRecord(NimBLEAdvertisedDevice* dev, AdvRecord& r) {
  memset(&r, 0, sizeof(r));
  std::string a = dev->getAddress().toString();
  strncpy(r.addr, a.c_str(), sizeof(r.addr) - 1);
  r.addrType = dev->getAddressType();
  r.rssi = (int8_t)dev->getRSSI();
  r.bestRssi = r.rssi;
  r.advType = dev->getAdvType();
  size_t n = dev->getPayloadLength();
  size_t al = dev->getAdvLength();  // length of the primary advertisement part
  if (n > ADV_MAX_PAYLOAD) {
    n = ADV_MAX_PAYLOAD;
    r.truncated = true;
  }
  r.len = (uint8_t)n;
  r.advLen = (uint8_t)(al < n ? al : n);
  if (n) memcpy(r.data, dev->getPayload(), n);
}

class AdvCallbacks : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* dev) override {
    AdvRecord r;
    fillRecord(dev, r);
    // watch only needs SwitchBot adverts: filter here so the queue does not
    // overflow while the loop task is busy (e.g. streaming `records`)
    if (gWatchOn && !gBusy && !advQuickIsSwitchBot(r.data, r.len)) {
      gAdvFiltered++;
      return;
    }
    if (xQueueSend(gAdvQ, &r, 0) != pdTRUE) gAdvDrops++;
  }
};
static AdvCallbacks gAdvCb;

static void onScanEnd(NimBLEScanResults) { gScanEnded = true; }

static void notifyCb(NimBLERemoteCharacteristic* c, uint8_t* d, size_t n, bool isNotify) {
  NotifyRec r;
  r.handle = c->getHandle();
  r.isNotify = isNotify;
  std::string u = c->getUUID().toString();
  strncpy(r.uuid, u.c_str(), sizeof(r.uuid) - 1);
  r.uuid[sizeof(r.uuid) - 1] = 0;
  r.trunc = n > sizeof(r.data);
  r.len = (uint16_t)(r.trunc ? sizeof(r.data) : n);
  memcpy(r.data, d, r.len);
  if (xQueueSend(gNotifyQ, &r, 0) != pdTRUE) gNotifyDrops++;
}

static bool hexToBytes(const char* s, std::vector<uint8_t>& out) {
  out.clear();
  size_t l = strlen(s);
  if (l == 0 || (l & 1)) return false;
  for (size_t i = 0; i < l; i += 2) {
    char t[3] = {s[i], s[i + 1], 0};
    char* e;
    long v = strtol(t, &e, 16);
    if (*e) return false;
    out.push_back((uint8_t)v);
  }
  return true;
}

static bool validMac(const char* s) {
  if (strlen(s) != 17) return false;
  for (int i = 0; i < 17; i++) {
    if (i % 3 == 2) {
      if (s[i] != ':') return false;
    } else if (!isxdigit((unsigned char)s[i])) return false;
  }
  return true;
}

// value fields: inline when small, otherwise split into gatt_val lines
#define VAL_CHUNK 200
static bool addValue(JLine& j, const uint8_t* d, size_t n) {
  j.unum("len", n);
  if (n <= VAL_CHUNK) {
    j.hex("hex", d, n);
    j.ascii("ascii", d, n);
    return false;
  }
  j.boolean("split", true);
  return true;
}

static void emitSplit(const char* uuid, uint16_t handle, const uint8_t* d, size_t n) {
  for (size_t off = 0; off < n; off += VAL_CHUNK) {
    size_t c = n - off > VAL_CHUNK ? VAL_CHUNK : n - off;
    JLine j("gatt_val");
    j.str("uuid", uuid).unum("handle", handle).unum("off", off).unum("total", n);
    j.hex("hex", d + off, c).ascii("ascii", d + off, c);
    j.emit();
  }
}

// ---------------------------------------------------------------------------
// output of advertisements
static void emitAdv(const AdvRecord& r, const ParsedAdv& p, bool isSb) {
  JLine j("adv");
  j.str("addr", r.addr).str("addr_type", addrTypeStr(r.addrType)).num("rssi", r.rssi);
  j.unum("adv_type", r.advType);
  // scan response received <=> payload longer than the primary advertisement
  j.boolean("scan_rsp", r.len > r.advLen);
  if (p.hasName) j.strn("name", (const char*)p.name.p, p.name.n);
  j.hex("raw", r.data, r.len);
  if (r.truncated) j.boolean("raw_truncated", true);
  if (p.mfgCount) {
    j.hex("mfg", p.mfg[0].p, p.mfg[0].n);
    if (p.mfg[0].n >= 2) {
      char c[8];
      snprintf(c, sizeof(c), "0x%04x", (unsigned)(p.mfg[0].p[0] | (p.mfg[0].p[1] << 8)));
      j.str("mfg_company", c);
    }
    if (p.mfgCount > 1) {
      j.openArr("mfg_extra");
      for (uint8_t i = 1; i < p.mfgCount; i++) j.hex(nullptr, p.mfg[i].p, p.mfg[i].n);
      j.closeArr();
    }
  } else {
    j.null("mfg");
  }
  j.openArr("svc_data");
  for (uint8_t i = 0; i < p.svcDataCount; i++) {
    j.openObj().str("uuid", p.svcData[i].uuid).hex("hex", p.svcData[i].d.p, p.svcData[i].d.n).closeObj();
  }
  j.closeArr();
  j.openArr("svc_uuids");
  for (uint8_t i = 0; i < p.uuidCount; i++) j.str(nullptr, p.uuids[i]);
  j.closeArr();
  if (p.hasFlags) j.unum("flags", p.flags);
  if (p.hasTx) j.num("tx_power", p.txPower);
  if (p.malformed) j.boolean("malformed", true);
  j.boolean("is_switchbot", isSb);
  j.emit();
}

static void emitSb(const AdvRecord& r, const ParsedAdv& p, const SbDecoded& d, const char* src) {
  JLine j("sb");
  j.str("addr", r.addr).str("addr_type", addrTypeStr(r.addrType)).num("rssi", r.rssi).str("src", src);
  if (p.hasName) j.strn("name", (const char*)p.name.p, p.name.n);
  j.openObj("model");
  if (d.model >= 0) {
    j.hexByte("byte", (uint8_t)d.model);
    char c[2] = {(char)d.model, 0};
    if (d.model >= 0x20 && d.model < 0x7f) j.str("chr", c);
    else j.null("chr");
  } else {
    j.null("byte").null("chr");
  }
  j.str("name", sbModelName(d.model)).boolean("meter_family", sbIsMeterFamily(d.model));
  j.closeObj();
  const char* pre = d.guessed ? "guess_" : "";
  char k[32];
  if (d.hasTemp) {
    snprintf(k, sizeof(k), "%stemp_c", pre); j.flt(k, d.tempC, 1);
    snprintf(k, sizeof(k), "%shumidity", pre); j.unum(k, d.humidity);
    j.str("temp_src", d.tempSrc);
    j.str("display_unit", d.unitF ? "F" : "C");
  }
  if (d.hasBattery) { snprintf(k, sizeof(k), "%sbattery", pre); j.unum(k, d.battery); }
  if (d.hasCo2) j.unum("co2_ppm", d.co2);
  if (d.hasAlerts) {
    j.unum("temp_alert", d.tempAlert).unum("hum_alert", d.humAlert);
  }
  if (d.hasStatus) {
    j.hexByte("status_byte", d.status);
    j.openArr("groups");
    for (int b = 0; b < 4; b++) if (d.status & (1 << b)) { char g[2] = {(char)('A' + b), 0}; j.str(nullptr, g); }
    j.closeArr();
  }
  j.boolean("encrypted", d.encrypted);
  // both decodings when available (cross-check of layouts)
  if (d.hasMfgTemp) {
    j.openObj("mfg_th").flt("temp_c", d.mfgTempC, 1).unum("humidity", d.mfgHumidity)
        .boolean("unit_f", d.mfgUnitF).closeObj();
  }
  if (d.hasSvcTemp) {
    j.openObj("svc_th").flt("temp_c", d.svcTempC, 1).unum("humidity", d.svcHumidity)
        .boolean("unit_f", d.svcUnitF).closeObj();
  }
  if (d.hasMfgMac) {
    char m[18];
    snprintf(m, sizeof(m), "%02x:%02x:%02x:%02x:%02x:%02x", d.mfgMac[0], d.mfgMac[1], d.mfgMac[2],
             d.mfgMac[3], d.mfgMac[4], d.mfgMac[5]);
    j.str("mfg_mac", m);
  }
  if (d.guessed) j.boolean("guessed_layout", true);
  // raw data, always
  AdvField m;
  if (sbMfgData(p, m)) j.hex("mfg", m.p - 2, m.n + 2); else j.null("mfg");
  j.openArr("svc_data");
  for (uint8_t i = 0; i < p.svcDataCount; i++)
    j.openObj().str("uuid", p.svcData[i].uuid).hex("hex", p.svcData[i].d.p, p.svcData[i].d.n).closeObj();
  j.closeArr();
  j.emit();
}

// ---------------------------------------------------------------------------
// scanning / watch

// Scan interval / window: full duty before Wi-Fi starts, coexistence values
// once it runs (see config.h), or the `scanwin` override.
static void scanParams(uint16_t& itv, uint16_t& win) {
  if (gScanItvOverride) {
    itv = gScanItvOverride;
    win = gScanWinOverride;
  } else if (netRadioOn()) {
    itv = SBM_SCAN_INTERVAL_WIFI_MS;
    win = netConnecting() ? SBM_SCAN_WINDOW_WIFI_CONNECT_MS : SBM_SCAN_WINDOW_WIFI_MS;
  } else {
    itv = SBM_SCAN_INTERVAL_MS;
    win = SBM_SCAN_WINDOW_MS;
  }
}
static void configureScan(bool keepResults, bool active) {
  gScan->setAdvertisedDeviceCallbacks(&gAdvCb, true);  // want duplicates
  gScan->setActiveScan(active);                        // active: scan response carries service data
  uint16_t itv, win;
  scanParams(itv, win);
  gScan->setInterval(itv);
  gScan->setWindow(win);
  gScanItvApplied = itv;
  gScanWinApplied = win;
  gScan->setMaxResults(keepResults ? 0xFF : 0);
  gScan->clearResults();
}

static void stopScanning() {
  if (gScan->isScanning()) {
    gScan->stop();
    uint32_t t0 = millis();
    while (gScan->isScanning() && millis() - t0 < 1000) delay(10);
  }
  gScan->clearResults();
  xQueueReset(gAdvQ);
}

static bool startWatchScan() {
  configureScan(false, watchActive());
  gScanEnded = false;
  if (!gScan->start(0, onScanEnd, false)) {
    emitErr("watch_start_failed");
    return false;
  }
  return true;
}

static void processWatchRecord(const AdvRecord& r) {
  ParsedAdv p;
  advParse(r, p);
  if (!sbIsSwitchBot(p)) return;
  SbDecoded d;
  sbDecode(p, d);
  cacheAddr(r.addr, r.addrType, d.model, true);
  aggUpdate(r, p, d, true);
  if (!gRaw) return;
  uint32_t sig = sbSignature(p, d);
  uint32_t now = millis();
  int idx = -1, freeIdx = -1, oldest = 0;
  for (int i = 0; i < THROTTLE_N; i++) {
    if (!gThrottle[i].used) { if (freeIdx < 0) freeIdx = i; continue; }
    if (!strcmp(gThrottle[i].addr, r.addr)) { idx = i; break; }
    if (gThrottle[i].last < gThrottle[oldest].last) oldest = i;
  }
  if (idx >= 0) {
    if (gThrottle[idx].sig == sig && now - gThrottle[idx].last < SBM_WATCH_MIN_INTERVAL_MS) return;
  } else {
    idx = freeIdx >= 0 ? freeIdx : oldest;
    gThrottle[idx].used = true;
    strncpy(gThrottle[idx].addr, r.addr, 17);
    gThrottle[idx].addr[17] = 0;
  }
  gThrottle[idx].sig = sig;
  gThrottle[idx].last = now;
  gWatchEmitted++;
  emitSb(r, p, d, "watch");
}

struct Candidate {
  char addr[18];
  uint8_t type;
  int model;
  int8_t bestRssi;
  SbClass cls;
  char label[28];
};

static void mergeScanRecord(std::vector<AdvRecord>& table, const AdvRecord& r) {
  for (auto& e : table) {
    if (!strcmp(e.addr, r.addr)) {
      // keep the most complete payload (adv + scan response); refresh rssi
      int8_t best = e.bestRssi > r.rssi ? e.bestRssi : r.rssi;
      if (r.len >= e.len) e = r;
      else e.rssi = r.rssi;
      e.bestRssi = best;
      return;
    }
  }
  if (table.size() < 120) table.push_back(r);
}

// activeOverride: -1 = by scan mode (active unless `scanmode passive`), 0 = passive, 1 = active
static void runScan(uint32_t secs, std::vector<Candidate>* cands, int activeOverride = -1) {
  if (secs < 1) secs = 1;
  if (secs > 120) secs = 120;
  bool active = activeOverride >= 0 ? activeOverride == 1 : gScanMode != SBM_SCANMODE_PASSIVE;
  gBusy = true;
  stopScanning();
  configureScan(true, active);
  std::vector<AdvRecord> table;
  table.reserve(32);
  gScanEnded = false;
  if (!gScan->start(secs, onScanEnd, false)) {
    emitErr("scan_start_failed");
    JLine("scan_done").unum("count", 0).boolean("ok", false).emit();
    gBusy = false;
    return;
  }
  if (active) gLastActiveMs = millis();
  AdvRecord r;
  uint32_t t0 = millis();
  while (!gScanEnded && millis() - t0 < secs * 1000UL + 3000UL) {
    while (xQueueReceive(gAdvQ, &r, 0) == pdTRUE) mergeScanRecord(table, r);
    delay(10);
  }
  if (gScan->isScanning()) gScan->stop();
  while (xQueueReceive(gAdvQ, &r, 0) == pdTRUE) mergeScanRecord(table, r);
  // devices whose scan response never arrived are only in the stored results
  NimBLEScanResults res = gScan->getResults();
  for (int i = 0; i < res.getCount(); i++) {
    NimBLEAdvertisedDevice dev = res.getDevice(i);
    fillRecord(&dev, r);
    mergeScanRecord(table, r);
  }
  gScan->clearResults();

  uint32_t sbCount = 0;
  for (auto& e : table) {
    ParsedAdv p;
    advParse(e, p);
    bool sb = sbIsSwitchBot(p);
    emitAdv(e, p, sb);
    int model = -1;
    if (sb) {
      SbDecoded d;
      sbDecode(p, d);
      model = d.model;
      aggUpdate(e, p, d, false);  // seed device list / last-known fields
      emitSb(e, p, d, "scan");
      sbCount++;
      if (cands) {
        Candidate c;
        strcpy(c.addr, e.addr);
        c.type = e.addrType;
        c.model = d.model;
        c.bestRssi = e.bestRssi;
        c.cls = sbClassify(p, c.label, sizeof(c.label));
        cands->push_back(c);
      }
    }
    cacheAddr(e.addr, e.addrType, model, sb);
  }
  JLine("scan_done").unum("count", table.size()).unum("switchbot", sbCount).unum("secs", secs)
      .str("mode", active ? "active" : "passive").emit();
  gBusy = false;
}

// ---------------------------------------------------------------------------
// GATT
struct SbCapture {
  bool active;
  bool got;
  uint16_t len;
  uint8_t data[200];
};
static SbCapture gCap;

static void drainNotify() {
  NotifyRec n;
  while (xQueueReceive(gNotifyQ, &n, 0) == pdTRUE) {
    JLine j("gatt_notify");
    j.str("uuid", n.uuid).unum("handle", n.handle).boolean("indicate", !n.isNotify);
    j.unum("len", n.len).hex("hex", n.data, n.len).ascii("ascii", n.data, n.len);
    if (n.trunc) j.boolean("truncated", true);
    j.emit();
    if (gCap.active && !gCap.got && NimBLEUUID(n.uuid) == NimBLEUUID(SB_NOTIFY_CHR_UUID)) {
      gCap.len = n.len;
      memcpy(gCap.data, n.data, n.len);
      gCap.got = true;
    }
  }
}

static void waitDrain(uint32_t ms, bool stopOnCapture = false) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    drainNotify();
    if (stopOnCapture && gCap.got) break;
    delay(10);
  }
  drainNotify();
}

static const char* sbStatusName(uint8_t s) {
  switch (s) {
    case 0x01: return "ok";
    case 0x02: return "error";
    case 0x03: return "busy";
    case 0x04: return "protocol_version_incompatible";
    case 0x05: return "unsupported_command";
    case 0x06: return "low_battery";
    case 0x07: return "device_encrypted";
    case 0x08: return "device_unencrypted";
    case 0x09: return "password_error";
    case 0x0A: return "unsupported_encryption";
    case 0x0B: return "no_nearby_mesh";
    case 0x0C: return "network_connect_failed";
    default: return "unknown";
  }
}

// Sends one command on the SwitchBot write characteristic and reports the
// notify response. `name` selects a response parser (may be nullptr).
static void sbSendAndReport(const char* addr, NimBLERemoteCharacteristic* wr, const uint8_t* cmd,
                            size_t cmdLen, const char* name, const char* lineType) {
  gCap.active = true;
  gCap.got = false;
  bool wok = wr->writeValue(cmd, cmdLen, true);
  if (wok) waitDrain(SBM_SBCMD_RESP_WAIT_MS, true);
  gCap.active = false;
  JLine j(lineType);
  j.str("addr", addr).hex("cmd", cmd, cmdLen);
  if (name) j.str("name", name);
  j.boolean("write_ok", wok);
  j.boolean("resp", gCap.got);
  if (gCap.got) {
    const uint8_t* r = gCap.data;
    size_t n = gCap.len;
    j.hex("resp_hex", r, n);
    if (n >= 1) j.hexByte("status", r[0]).str("status_name", sbStatusName(r[0]));
    if (n >= 1 && r[0] == 0x01 && name) {
      if (!strcmp(name, "get_basic_info") && n >= 3) {
        // [A] Meter: battery, fw version, service_data[0], service_data[1]
        j.unum("battery", r[1]).unum("fw_raw", r[2]).flt("fw_version", r[2] / 10.0f, 1);
        if (n >= 4) j.hexByte("svc_data0", r[3]);
        if (n >= 5) j.hexByte("svc_data1", r[4]);
      } else if (!strcmp(name, "read_th_value") && n >= 4) {
        float sign = (r[2] & 0x80) ? 1.0f : -1.0f;
        float t = sign * ((r[2] & 0x7F) + (r[1] & 0x0F) / 10.0f);
        j.flt("temp_c", t, 1).unum("humidity", r[3] & 0x7F).str("display_unit", (r[3] & 0x80) ? "F" : "C");
      } else if (!strcmp(name, "read_hw_version") && n >= 2) {
        j.unum("hw_version", r[1]);
      }
    }
  }
  j.emit();
}

static NimBLEClient* gattConnect(const char* addr, int typePref, uint8_t& usedType) {
  NimBLEClient* c = NimBLEDevice::createClient();
  if (!c) {
    emitErr("create_client_failed", addr);
    return nullptr;
  }
  c->setConnectTimeout(SBM_CONNECT_TIMEOUT_S);
  uint8_t tries[2];
  int nt = 0;
  if (typePref >= 0) {
    tries[nt++] = (uint8_t)typePref;
  } else {
    tries[nt++] = BLE_ADDR_RANDOM;  // SwitchBot devices use random static addresses
    tries[nt++] = BLE_ADDR_PUBLIC;
  }
  for (int i = 0; i < nt; i++) {
    for (int attempt = 0; attempt < 2; attempt++) {
      if (c->connect(NimBLEAddress(std::string(addr), tries[i]), true)) {
        usedType = tries[i];
        return c;
      }
      JLine j("err");
      j.str("msg", "connect_failed").str("addr", addr).str("addr_type", addrTypeStr(tries[i]))
          .num("attempt", attempt + 1).num("ble_err", c->getLastError());
      j.emit();
      delay(300);
    }
  }
  NimBLEDevice::deleteClient(c);
  return nullptr;
}

static void propsArr(JLine& j, NimBLERemoteCharacteristic* ch) {
  j.openArr("props");
  if (ch->canBroadcast()) j.str(nullptr, "broadcast");
  if (ch->canRead()) j.str(nullptr, "read");
  if (ch->canWriteNoResponse()) j.str(nullptr, "write_nr");
  if (ch->canWrite()) j.str(nullptr, "write");
  if (ch->canNotify()) j.str(nullptr, "notify");
  if (ch->canIndicate()) j.str(nullptr, "indicate");
  j.closeArr();
}

static void runGatt(const char* addr, int typePref) {
  gBusy = true;
  stopScanning();
  xQueueReset(gNotifyQ);
  uint32_t nSvc = 0, nChr = 0, nDsc = 0, nRead = 0, nSub = 0;
  const char* reason = "complete";
  bool ok = false;
  const AddrInfo* info = findAddr(addr);
  int model = info ? info->model : -1;
  if (typePref < 0 && info) typePref = info->type;

  uint8_t used = 0;
  NimBLEClient* c = gattConnect(addr, typePref, used);
  if (!c) {
    JLine("gatt_done").str("addr", addr).boolean("ok", false).str("reason", "connect_failed").emit();
    gBusy = false;
    return;
  }
  {
    JLine j("gatt_conn");
    j.str("addr", addr).str("addr_type", addrTypeStr(used)).unum("mtu", c->getMTU()).num("rssi", c->getRssi());
    j.emit();
  }
  NimBLERemoteCharacteristic* sbWrite = nullptr;
  bool sbNotifySubscribed = false;

  std::vector<NimBLERemoteService*>* svcs = c->getServices(true);
  if (!svcs || svcs->empty()) {
    reason = c->isConnected() ? "no_services" : "disconnected";
  } else {
    for (auto* s : *svcs) {
      if (!c->isConnected()) { reason = "disconnected"; break; }
      nSvc++;
      std::string su = s->getUUID().toString();
      // (NimBLE 1.4.x keeps service handle ranges private; char handles are in gatt_chr)
      JLine("gatt_svc").str("addr", addr).str("uuid", su).unum("index", nSvc - 1).emit();
      bool isSbSvc = s->getUUID() == NimBLEUUID(SB_SERVICE_UUID);
      std::vector<NimBLERemoteCharacteristic*>* chrs = s->getCharacteristics(true);
      if (!chrs) continue;
      for (auto* ch : *chrs) {
        if (!c->isConnected()) { reason = "disconnected"; break; }
        nChr++;
        std::string cu = ch->getUUID().toString();
        // NimBLE 1.4.x does not expose read errors: a failed read yields an
        // empty value (len 0), indistinguishable from a genuinely empty one.
        NimBLEAttValue v;
        if (ch->canRead()) {
          v = ch->readValue();
          nRead++;
        }
        bool split = false;
        {  // scoped: JLine is ~1.5 KB of stack
          JLine j("gatt_chr");
          j.str("svc", su).str("uuid", cu).unum("handle", ch->getHandle());
          propsArr(j, ch);
          if (ch->canRead()) split = addValue(j, v.data(), v.length());
          j.emit();
        }
        if (split) emitSplit(cu.c_str(), ch->getHandle(), v.data(), v.length());

        std::vector<NimBLERemoteDescriptor*>* dscs = ch->getDescriptors(true);
        if (dscs) {
          for (auto* d : *dscs) {
            if (!c->isConnected()) break;
            nDsc++;
            NimBLEAttValue dv = d->readValue();
            std::string du = d->getUUID().toString();
            bool dsplit;
            {
              JLine jd("gatt_dsc");
              jd.str("chr", cu).str("uuid", du).unum("handle", d->getHandle());
              dsplit = addValue(jd, dv.data(), dv.length());
              jd.emit();
            }
            if (dsplit) emitSplit(du.c_str(), d->getHandle(), dv.data(), dv.length());
          }
        }
        if (isSbSvc && ch->getUUID() == NimBLEUUID(SB_WRITE_CHR_UUID)) sbWrite = ch;
        drainNotify();
      }
      if (strcmp(reason, "complete")) break;
    }

    // subscribe to every notify / indicate characteristic
    if (c->isConnected() && !strcmp(reason, "complete")) {
      for (auto* s : *svcs) {
        std::vector<NimBLERemoteCharacteristic*>* chrs = s->getCharacteristics(false);
        if (!chrs) continue;
        for (auto* ch : *chrs) {
          if (!c->isConnected()) break;
          if (!ch->canNotify() && !ch->canIndicate()) continue;
          bool notif = ch->canNotify();
          bool sok = ch->subscribe(notif, notifyCb, true);
          JLine("gatt_sub").str("uuid", ch->getUUID().toString()).unum("handle", ch->getHandle())
              .str("mode", notif ? "notify" : "indicate").boolean("ok", sok).emit();
          if (sok) {
            nSub++;
            if (ch->getUUID() == NimBLEUUID(SB_NOTIFY_CHR_UUID)) sbNotifySubscribed = true;
          }
        }
      }
      waitDrain(SBM_NOTIFY_COLLECT_MS);
    }

    // SwitchBot read-only info commands
    if (c->isConnected() && sbWrite) {
      if (!sbNotifySubscribed) emitErr("sb_notify_not_subscribed", addr);
      static const uint8_t CMD_BASIC[] = {0x57, 0x02};
      static const uint8_t CMD_TH[] = {0x57, 0x0F, 0x31};
      static const uint8_t CMD_HW[] = {0x57, 0x0F, 0x14};
      sbSendAndReport(addr, sbWrite, CMD_BASIC, sizeof(CMD_BASIC), "get_basic_info", "sb_cmd");
      if (sbIsMeterFamily(model)) {
        if (c->isConnected()) sbSendAndReport(addr, sbWrite, CMD_TH, sizeof(CMD_TH), "read_th_value", "sb_cmd");
        if (c->isConnected()) sbSendAndReport(addr, sbWrite, CMD_HW, sizeof(CMD_HW), "read_hw_version", "sb_cmd");
      } else {
        JLine("info").str("addr", addr).str("msg", "meter commands skipped: model not a known meter type")
            .num("model", model).emit();
      }
      waitDrain(500);
    }
    if (!c->isConnected() && !strcmp(reason, "complete")) reason = "disconnected";
    ok = !strcmp(reason, "complete");
  }
  if (c->isConnected()) c->disconnect();
  uint32_t t0 = millis();
  while (c->isConnected() && millis() - t0 < 2000) delay(10);
  drainNotify();
  NimBLEDevice::deleteClient(c);
  JLine j("gatt_done");
  j.str("addr", addr).boolean("ok", ok).str("reason", reason);
  j.unum("services", nSvc).unum("chars", nChr).unum("descs", nDsc).unum("reads", nRead).unum("subs", nSub);
  j.boolean("switchbot_service", sbWrite != nullptr);
  j.emit();
  gBusy = false;
}

static void runSbcmd(const char* addr, const std::vector<uint8_t>& cmd) {
  gBusy = true;
  stopScanning();
  xQueueReset(gNotifyQ);
  const AddrInfo* info = findAddr(addr);
  uint8_t used;
  NimBLEClient* c = gattConnect(addr, info ? info->type : -1, used);
  const char* reason = "complete";
  if (!c) {
    reason = "connect_failed";
  } else {
    NimBLERemoteService* s = c->getService(NimBLEUUID(SB_SERVICE_UUID));
    NimBLERemoteCharacteristic* wr = s ? s->getCharacteristic(NimBLEUUID(SB_WRITE_CHR_UUID)) : nullptr;
    NimBLERemoteCharacteristic* nt = s ? s->getCharacteristic(NimBLEUUID(SB_NOTIFY_CHR_UUID)) : nullptr;
    if (!s || !wr) {
      reason = "no_switchbot_service";
    } else {
      if (!nt || !nt->subscribe(nt->canNotify(), notifyCb, true)) emitErr("sb_notify_subscribe_failed", addr);
      sbSendAndReport(addr, wr, cmd.data(), cmd.size(), nullptr, "sb_cmd");
      waitDrain(1000);  // any further notifications
    }
    if (c->isConnected()) c->disconnect();
    uint32_t t0 = millis();
    while (c->isConnected() && millis() - t0 < 2000) delay(10);
    drainNotify();
    NimBLEDevice::deleteClient(c);
  }
  JLine("sbcmd_done").str("addr", addr).boolean("ok", !strcmp(reason, "complete")).str("reason", reason).emit();
  gBusy = false;
}

// ---------------------------------------------------------------------------
// commands
static void macStr(esp_mac_type_t t, char* out) {
  uint8_t m[6] = {0};
  esp_read_mac(m, t);
  snprintf(out, 18, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
}

static void cmdStatus() {
  char mac[18], bt[18];
  macStr(ESP_MAC_WIFI_STA, mac);
  macStr(ESP_MAC_BT, bt);
  JLine j("status");
  j.str("fw", SBM_FW_VERSION).unum("uptime_s", millis() / 1000).unum("heap", ESP.getFreeHeap())
      .unum("heap_min", ESP.getMinFreeHeap()).str("mac", mac).str("bt_mac", bt)
      .boolean("watch", gWatchOn).boolean("scanning", gScan->isScanning())
      .str("scanmode", scanModeName(gScanMode)).boolean("scan_active_now", gScan->isScanning() && watchActive())
      .unum("interval_s", gAggIntervalS).boolean("raw", gRaw)
      .unum("watch_emitted", gWatchEmitted).unum("adv_drops", gAdvDrops).unum("notify_drops", gNotifyDrops)
      .unum("adv_filtered", gAdvFiltered);
  {
    char b[12];
    snprintf(b, sizeof(b), "%08lx", (unsigned long)gBootId);
    j.str("boot", b);
    uint16_t itv, win;
    scanParams(itv, win);
    // effective = parameters of the running scan; target = what it should be now
    j.unum("scan_interval_ms", gScanItvApplied).unum("scan_window_ms", gScanWinApplied)
        .unum("scan_window_target_ms", win).boolean("wifi_connecting", netConnecting());
    netAddStatus(j);
    StoreStats st;
    storeStats(st);
    j.boolean("store_ok", st.ok).unum("seq_first", st.first).unum("seq_last", st.last)
        .unum("rec_count", st.count).unum("rec_capacity", st.capacity).unum("rec_stored", gRecStored)
        .unum("fs_used", st.fsUsed).unum("fs_total", st.fsTotal);
  }
  {
    uint32_t nAgg = 0;
    for (auto& a : gAgg) if (a.used) nAgg++;
    j.unum("agg_devices", nAgg);
    if (gWatchOn) j.unum("agg_next_in_s", gNextBoundaryS > uptimeS() ? gNextBoundaryS - uptimeS() : 0);
    if (gScanMode == SBM_SCANMODE_AUTO) j.unum("last_active_s_ago", (millis() - gLastActiveMs) / 1000);
  }
  j.openArr("sb_known");
  bool trunc = false;
  for (int i = 0; i < ADDR_CACHE_N; i++) {
    if (!gAddrCache[i].addr[0] || !gAddrCache[i].sb) continue;
    if (j.remaining() < 80) { trunc = true; break; }  // keep the line valid
    j.str(nullptr, gAddrCache[i].addr);
  }
  j.closeArr();
  if (trunc) j.boolean("sb_known_truncated", true);
  j.emit();
}

static void cmdHelp() {
  JLine j("help");
  j.openArr("cmds");
  j.str(nullptr, "help").str(nullptr, "status").str(nullptr, "scan [secs=10] [passive|active]").str(nullptr, "watch on|off")
      .str(nullptr, "scanmode passive|active|auto").str(nullptr, "interval <secs 10..3600>").str(nullptr, "raw on|off")
      .str(nullptr, "gatt <mac> [public|random]").str(nullptr, "sbcmd <mac> <hex>")
      .str(nullptr, "records <since> [limit]").str(nullptr, "wifi").str(nullptr, "wifi setup").str(nullptr, "wifi scan")
      .str(nullptr, "wifi forget").str(nullptr, "token").str(nullptr, "diag [n|clear]").str(nullptr, "scanwin [<interval_ms> <window_ms>|auto]")
      .str(nullptr, "reboot");
  j.closeArr();
  j.emit();
}

// Drains watch advertisements during long serial output so BLE samples are
// not dropped (aggregation boundaries are handled after the command).
static void serviceWatchQueue() {
  if (!gWatchOn || gBusy) return;
  AdvRecord r;
  int budget = 16;
  while (budget-- > 0 && xQueueReceive(gAdvQ, &r, 0) == pdTRUE) processWatchRecord(r);
}

static void cmdRecords(uint32_t since, long limit) {
  static RecData buf[8];
  char line[REC_JSON_MAX];
  long sent = 0;
  uint32_t cur = since;
  while (sent < limit) {
    long want = limit - sent;
    if (want > 8) want = 8;
    int k = storeRead(cur, buf, (int)want);
    if (k <= 0) break;
    for (int i = 0; i < k; i++) {
      size_t l = storeFormat(buf[i], line, sizeof(line));
      if (l) outEmitLine(line, l);
      serviceWatchQueue();
    }
    cur = buf[k - 1].seq;
    sent += k;
  }
  StoreStats st;
  storeStats(st);
  JLine j("records_done");
  j.unum("count", (unsigned long)sent).unum("seq_last", st.last).unum("seq_first", st.first);
  j.emit();
}

static void devicesAllow(const char* mac) {
  if (gAllowN > 0 && isAllowed(mac)) { JLine("info").str("msg", "already allowed").str("addr", mac).emit(); return; }
  if (gAllowN >= SBM_AGG_MAX_DEVICES) { emitErr("allowlist_full", mac); return; }
  snprintf(gAllow[gAllowN++], 18, "%s", mac);
  saveAllow();
  DIAG_BEGIN(d, "allow_add");
  d.str("addr", mac);
  diagCommit(d);
  // start tracking now if the type is already known (else at the next advert)
  AggLock lk;
  int model = -1;
  for (auto& u : gUnknown)
    if (u.used && !strcmp(u.addr, mac)) { model = u.model; u.used = false; }
  if (model < 0) { const AddrInfo* ai = findAddr(mac); if (ai) model = ai->model; }
  if (sbIsMeterFamily(model) && !aggFind(mac)) {
    for (auto& a : gAgg) {
      if (a.used) continue;
      memset(&a, 0, sizeof(a));
      a.used = true;
      snprintf(a.addr, sizeof(a.addr), "%s", mac);
      a.model = model;
      aggResetInterval(a);
      diagMeter("meter_added", a, "allowlisted");
      saveKnownMeters();
      break;
    }
  }
}

static void devicesDeny(const char* mac) {
  int k = -1;
  for (int i = 0; i < gAllowN; i++)
    if (!strcmp(gAllow[i], mac)) k = i;
  if (k < 0) { JLine("info").str("msg", "not in allowlist").str("addr", mac).emit(); return; }
  for (int i = k; i + 1 < gAllowN; i++) memcpy(gAllow[i], gAllow[i + 1], 18);
  gAllowN--;
  saveAllow();
  DIAG_BEGIN(d, "allow_remove");
  d.str("addr", mac).num("remaining", gAllowN);
  diagCommit(d);
  if (gAllowN == 0) JLine("info").str("msg", "allowlist empty: all meters are tracked again").emit();
  AggLock lk;
  Agg* a = aggFind(mac);
  if (a && !isAllowed(mac)) {
    diagMeter("meter_removed", *a, "denied");
    a->used = false;
    saveKnownMeters();
  }
}

static void devTypeStr(int m, char* ty, size_t n) {
  if (m > 0x20 && m < 0x7f) snprintf(ty, n, "%c", m);
  else if (m >= 0) snprintf(ty, n, "0x%02x", (unsigned)(m & 0xff));
  else snprintf(ty, n, "?");
}

static void cmdDevices() {
  {
    JLine j("devices");
    j.openArr("allow");
    for (int i = 0; i < gAllowN; i++) j.str(nullptr, gAllow[i]);
    j.closeArr();
    j.boolean("allowlist_active", gAllowN > 0);
    j.emit();
  }
  LiveDev live[SBM_AGG_MAX_DEVICES];
  int nl = appLiveSnapshot(live, SBM_AGG_MAX_DEVICES);
  uint32_t now = millis();
  for (int i = 0; i < nl; i++) {
    char ty[8];
    devTypeStr(live[i].model, ty, sizeof(ty));
    JLine j("device");
    j.str("list", "tracked").str("addr", live[i].addr).str("type", ty);
    if (live[i].seen) j.unum("last_seen_s", (now - live[i].lastSeenMs) / 1000).num("rssi", live[i].rssi);
    else j.null("last_seen_s").null("rssi");
    j.unum("n_current", live[i].nCur).emit();
  }
  UnknownDev un[SBM_AGG_MAX_DEVICES];
  int nu = appUnknownSnapshot(un, SBM_AGG_MAX_DEVICES);
  for (int i = 0; i < nu; i++) {
    char ty[8];
    devTypeStr(un[i].model, ty, sizeof(ty));
    JLine("device").str("list", "unknown").str("addr", un[i].addr).str("type", ty).num("rssi_best", un[i].bestRssi)
        .unum("last_seen_s", un[i].lastSeenS).unum("count", un[i].count).emit();
  }
  JLine("devices_done").num("allow", gAllowN).num("tracked", nl).num("unknown", nu).emit();
}

static void diagSerialSink(const char* line, size_t len, void*) {
  outEmitLine(line, len);
  serviceWatchQueue();
}

static void handleCommand(char* line) {
  // tokenize
  char* argv[6];
  int argc = 0;
  for (char* tok = strtok(line, " \t"); tok && argc < 6; tok = strtok(nullptr, " \t")) argv[argc++] = tok;
  if (argc == 0) return;
  for (char* p = argv[0]; *p; p++) *p = tolower(*p);
  {
    // ack with the whole command (re-joined)
    char full[200] = {0};
    for (int i = 0; i < argc; i++) {
      if (i) strncat(full, " ", sizeof(full) - strlen(full) - 1);
      strncat(full, argv[i], sizeof(full) - strlen(full) - 1);
    }
    JLine("ack").str("cmd", full).emit();
  }
  const char* c = argv[0];
  if (!strcmp(c, "help")) {
    cmdHelp();
  } else if (!strcmp(c, "status")) {
    cmdStatus();
  } else if (!strcmp(c, "scan")) {
    long secs = argc > 1 ? atol(argv[1]) : 10;
    if (secs <= 0) secs = 10;
    int ov = -1;
    if (argc > 2) {
      if (!strcasecmp(argv[2], "passive")) ov = 0;
      else if (!strcasecmp(argv[2], "active")) ov = 1;
      else { emitErr("usage", "scan [secs] [passive|active]"); return; }
    }
    runScan((uint32_t)secs, nullptr, ov);
  } else if (!strcmp(c, "scanmode")) {
    int m = -1;
    if (argc > 1) {
      if (!strcasecmp(argv[1], "passive")) m = SBM_SCANMODE_PASSIVE;
      else if (!strcasecmp(argv[1], "active")) m = SBM_SCANMODE_ACTIVE;
      else if (!strcasecmp(argv[1], "auto")) m = SBM_SCANMODE_AUTO;
    }
    if (m < 0) { emitErr("usage", "scanmode passive|active|auto"); return; }
    gScanMode = (uint8_t)m;
    gBurst = false;
    if (gWatchOn && !gBusy) { stopScanning(); startWatchScan(); }
    JLine("scanmode").str("mode", scanModeName(gScanMode)).emit();
  } else if (!strcmp(c, "interval")) {
    long v = argc > 1 ? atol(argv[1]) : 0;
    if (v < SBM_AGG_INTERVAL_MIN_S || v > SBM_AGG_INTERVAL_MAX_S) {
      emitErr("usage", "interval <secs 10..3600>");
      return;
    }
    if (gWatchOn) emitAggs(uptimeS() - gIntervalStartS);  // flush the running interval
    gAggIntervalS = (uint32_t)v;
    aggStart();
    JLine("interval").unum("interval_s", gAggIntervalS).emit();
  } else if (!strcmp(c, "raw")) {
    if (argc > 1 && !strcasecmp(argv[1], "on")) gRaw = true;
    else if (argc > 1 && !strcasecmp(argv[1], "off")) gRaw = false;
    else { emitErr("usage", "raw on|off"); return; }
    JLine("raw").boolean("on", gRaw).emit();
  } else if (!strcmp(c, "watch")) {
    if (argc > 1 && !strcasecmp(argv[1], "on")) {
      gWatchOn = true;
      gBurst = false;
      stopScanning();
      startWatchScan();
      aggStart();
      JLine("watch").boolean("on", true).emit();
    } else if (argc > 1 && !strcasecmp(argv[1], "off")) {
      gWatchOn = false;
      stopScanning();
      JLine("watch").boolean("on", false).emit();
    } else {
      emitErr("usage", "watch on|off");
    }
  } else if (!strcmp(c, "gatt")) {
    if (argc < 2 || !validMac(argv[1])) {
      emitErr("usage", "gatt <aa:bb:cc:dd:ee:ff> [public|random]");
      return;
    }
    for (char* p = argv[1]; *p; p++) *p = tolower(*p);
    int t = -1;
    if (argc > 2) {
      if (!strcasecmp(argv[2], "public")) t = BLE_ADDR_PUBLIC;
      else if (!strcasecmp(argv[2], "random")) t = BLE_ADDR_RANDOM;
      else { emitErr("usage", "address type must be public or random"); return; }
    }
    runGatt(argv[1], t);
  } else if (!strcmp(c, "sbcmd")) {
    std::vector<uint8_t> bytes;
    if (argc < 3 || !validMac(argv[1]) || !hexToBytes(argv[2], bytes) || bytes.size() > 20) {
      emitErr("usage", "sbcmd <aa:bb:cc:dd:ee:ff> <hex, 1-20 bytes>");
      return;
    }
    for (char* p = argv[1]; *p; p++) *p = tolower(*p);
    runSbcmd(argv[1], bytes);
  } else if (!strcmp(c, "records")) {
    if (argc < 2) { emitErr("usage", "records <since> [limit]"); return; }
    uint32_t since = (uint32_t)strtoul(argv[1], nullptr, 10);
    long limit = argc > 2 ? atol(argv[2]) : SBM_RECORDS_LIMIT_DEFAULT;
    if (limit < 1) limit = 1;
    if (limit > SBM_RECORDS_LIMIT_MAX) limit = SBM_RECORDS_LIMIT_MAX;
    cmdRecords(since, limit);
  } else if (!strcmp(c, "wifi")) {
    if (argc == 1) netCmdStatus();
    else if (!strcasecmp(argv[1], "setup")) netCmdSetup();
    else if (!strcasecmp(argv[1], "forget")) netCmdForget();
    else if (!strcasecmp(argv[1], "scan")) netCmdScan();
    else emitErr("usage", "wifi [setup|forget|scan]");
  } else if (!strcmp(c, "token")) {
    netCmdToken();
  } else if (!strcmp(c, "scanwin")) {
    if (argc == 2 && !strcasecmp(argv[1], "auto")) {
      gScanItvOverride = gScanWinOverride = 0;
    } else if (argc == 3) {
      long itv = atol(argv[1]), win = atol(argv[2]);
      if (itv < 10 || itv > 10000 || win < 10 || win > itv) {
        emitErr("usage", "scanwin <interval_ms 10..10000> <window_ms 10..interval> | scanwin auto");
        return;
      }
      gScanItvOverride = (uint16_t)itv;
      gScanWinOverride = (uint16_t)win;
    } else if (argc != 1) {
      emitErr("usage", "scanwin [<interval_ms> <window_ms>|auto]");
      return;
    }
    if (argc > 1 && gWatchOn && !gBusy) { stopScanning(); startWatchScan(); }
    uint16_t itv, win;
    scanParams(itv, win);
    JLine("scanwin").unum("interval_ms", itv).unum("window_ms", win)
        .boolean("override", gScanItvOverride != 0).boolean("wifi", netRadioOn()).emit();
  } else if (!strcmp(c, "devices")) {
    if (argc == 1) {
      cmdDevices();
    } else if (argc == 3 && (!strcasecmp(argv[1], "allow") || !strcasecmp(argv[1], "deny")) && validMac(argv[2])) {
      for (char* q = argv[2]; *q; q++) *q = tolower(*q);
      if (!strcasecmp(argv[1], "allow")) devicesAllow(argv[2]);
      else devicesDeny(argv[2]);
      cmdDevices();
    } else {
      emitErr("usage", "devices | devices allow <mac> | devices deny <mac>");
    }
  } else if (!strcmp(c, "diag")) {
    if (argc > 1 && !strcasecmp(argv[1], "clear")) {
      diagClear();
      JLine("diag_done").boolean("cleared", true).emit();
    } else {
      long n = argc > 1 ? atol(argv[1]) : 50;
      if (n < 1) n = 1;
      if (n > 1000) n = 1000;
      int k = diagRead((int)n, diagSerialSink, nullptr);
      JLine("diag_done").num("count", k).emit();
    }
  } else if (!strcmp(c, "reboot")) {
    JLine("reboot").emit();
    diagFlush();
    Serial.flush();
    delay(100);
    ESP.restart();
  } else {
    emitErr("unknown_command", c);
  }
}

static char gLine[200];
static size_t gLineLen = 0;
static bool gLineOverflow = false;

static void pollSerial() {
  while (Serial.available()) {
    int ch = Serial.read();
    if (ch < 0) break;
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (gLineOverflow) {
        emitErr("command_too_long");
      } else {
        gLine[gLineLen] = 0;
        handleCommand(gLine);
      }
      gLineLen = 0;
      gLineOverflow = false;
      continue;
    }
    if (gLineLen < sizeof(gLine) - 1) gLine[gLineLen++] = (char)ch;
    else gLineOverflow = true;
  }
}

// ---------------------------------------------------------------------------
static void emitCandidate(JLine& j, const Candidate& c, const char* reason) {
  j.openObj().str("addr", c.addr).num("rssi_best", c.bestRssi).str("class", c.label);
  if (reason) j.str("reason", reason);
  j.closeObj();
}

static void runBootSequence() {
  std::vector<Candidate> cands;
  runScan(10, &cands);
  // eligibility: (a) SwitchBot [all cands], (b) meter-family or unknown type,
  // (c) best RSSI >= threshold, (d) at most SBM_BOOT_MAX_GATT strongest
  std::vector<Candidate> eligible;
  std::vector<std::pair<Candidate, const char*>> skipped;
  for (auto& c : cands) {
    if (c.cls == SB_CLASS_OTHER) skipped.push_back({c, "known_non_meter_type"});
    else if (c.bestRssi < SBM_BOOT_GATT_MIN_RSSI) skipped.push_back({c, "rssi_below_threshold"});
    else eligible.push_back(c);
  }
  std::sort(eligible.begin(), eligible.end(),
            [](const Candidate& x, const Candidate& y) { return x.bestRssi > y.bestRssi; });
  while (eligible.size() > SBM_BOOT_MAX_GATT) {
    skipped.push_back({eligible.back(), "beyond_max_count"});
    eligible.pop_back();
  }
  {
    JLine j("info");
    j.str("msg", "boot_gatt_selection").num("min_rssi", SBM_BOOT_GATT_MIN_RSSI)
        .unum("max", SBM_BOOT_MAX_GATT).unum("candidates", cands.size()).unum("skipped_count", skipped.size());
    j.openArr("selected");
    for (auto& c : eligible) emitCandidate(j, c, nullptr);
    j.closeArr();
    j.emit();
  }
  // skipped list in chunks to keep lines short
  for (size_t i = 0; i < skipped.size(); i += 8) {
    JLine j("info");
    j.str("msg", "boot_gatt_skipped").unum("from", i);
    j.openArr("skipped");
    for (size_t k = i; k < skipped.size() && k < i + 8; k++) emitCandidate(j, skipped[k].first, skipped[k].second);
    j.closeArr();
    j.emit();
  }
  for (auto& c : eligible) {
    JLine("info").str("msg", "boot gatt").str("addr", c.addr).num("model", c.model).emit();
    runGatt(c.addr, c.type);
    pollSerial();  // let queued commands (e.g. reboot) through between devices
  }
  // v0.4.0: Wi-Fi starts only now, so the boot scan / GATT run with the
  // radio to themselves exactly as in v0.3.0; the watch scan below already
  // uses the coexistence scan parameters.
  netStart();
  gWatchOn = true;
  gBurst = false;
  startWatchScan();
  aggStart();
  JLine("watch").boolean("on", true).str("src", "boot").emit();
}

void setup() {
  Serial.setRxBufferSize(1024);
  Serial.begin(SBM_SERIAL_BAUD);
  delay(300);
  outInit();
  gAdvQ = xQueueCreate(48, sizeof(AdvRecord));
  gNotifyQ = xQueueCreate(24, sizeof(NotifyRec));

  gAggMtx = xSemaphoreCreateMutex();

  NimBLEDevice::init("");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  gScan = NimBLEDevice::getScan();
  // the RF (BT) is enabled now, so esp_random() is a true RNG
  do { gBootId = esp_random(); } while (gBootId == 0);

  char mac[18], bt[18];
  macStr(ESP_MAC_WIFI_STA, mac);
  macStr(ESP_MAC_BT, bt);
  JLine j("boot");
  j.str("fw", SBM_FW_VERSION).str("build", __DATE__ " " __TIME__).str("sdk", ESP.getSdkVersion())
      .unum("chip_rev", ESP.getChipRevision()).num("reset_reason", (long)esp_reset_reason())
      .unum("heap", ESP.getFreeHeap()).str("mac", mac).str("bt_mac", bt);
  char b[12];
  snprintf(b, sizeof(b), "%08lx", (unsigned long)gBootId);
  j.str("boot", b);
  j.emit();

  storeInit();  // mounts LittleFS (formats on first boot), restores seq; emits "store"
  diagInit();   // persistent diag log: boot entry with reset reason (v0.4.3)
  loadAllow();        // v0.4.5: allowlist (seeded once from config.h)
  loadKnownMeters();  // v0.4.4: tracked meters survive reboots (non-allowlisted dropped)
  JLine("info").str("msg", "reset_reason").str("reset", resetReasonName((int)esp_reset_reason())).emit();
  netInit();    // NVS: Wi-Fi credentials / OTA token; the radio starts after the boot sequence
}

void loop() {
  if (!gBootDone) {
    gBootDone = true;
    runBootSequence();
  }
  pollSerial();
  diagTick();
  if (gWatchOn) {
    AdvRecord r;
    int budget = 16;
    while (budget-- > 0 && xQueueReceive(gAdvQ, &r, 0) == pdTRUE) processWatchRecord(r);
    if (!gBusy) {
      aggTick();
      if (gScanMode == SBM_SCANMODE_AUTO) {
        uint32_t now = millis();
        bool change = false;
        if (gBurst && now - gBurstStartMs >= SBM_AUTO_ACTIVE_BURST_S * 1000UL) {
          gBurst = false;
          change = true;
        } else if (!gBurst && now - gLastActiveMs >= SBM_AUTO_ACTIVE_PERIOD_S * 1000UL) {
          gBurst = true;
          gBurstStartMs = gLastActiveMs = now;
          change = true;
        }
        if (change) { stopScanning(); startWatchScan(); }
      }
    }
    // v0.4.1: restart the watch scan when the Wi-Fi connect state changes the
    // scan parameters (lower BLE duty during a STA attempt)
    static bool lastConnecting = false;
    bool connecting = netConnecting();
    if (connecting != lastConnecting && !gBusy && !gScanItvOverride) {
      lastConnecting = connecting;
      stopScanning();
      startWatchScan();
    }
    static uint32_t lastStart = 0;
    if (!gBusy && !gScan->isScanning() && millis() - lastStart > 1000) {
      // scan stopped (e.g. after a command or an internal stop) - resume
      lastStart = millis();
      startWatchScan();
    }
  } else {
    xQueueReset(gAdvQ);
  }
  delay(5);
}

// ---------------------------------------------------------------------------
// app.h: shared with the net task
int appLiveSnapshot(LiveDev* out, int max) {
  AggLock lk;
  int k = 0;
  for (auto& a : gAgg) {
    if (!a.used || k >= max) continue;
    LiveDev& d = out[k++];
    memcpy(d.addr, a.addr, sizeof(d.addr));
    d.addr[17] = 0;
    d.model = a.model;
    d.seen = a.seen;
    d.lastSeenMs = a.lastSeenMs;
    d.rssi = a.lastRssi;
    d.hasT = a.hasLastT;
    d.temp = a.lastT;
    d.hum = a.lastH;
    d.hasBat = a.hasBat;
    d.bat = a.bat;
    d.nCur = a.n;
  }
  return k;
}
uint32_t appIntervalS() { return gAggIntervalS; }
const char* appScanModeName() { return scanModeName(gScanMode); }
uint32_t appBootId() { return gBootId; }
uint32_t appUptimeS() { return uptimeS(); }
void appScanApplied(uint16_t* itv, uint16_t* win) {
  *itv = gScanItvApplied;
  *win = gScanWinApplied;
}

int appUnknownSnapshot(UnknownDev* out, int max) {
  AggLock lk;
  int k = 0;
  uint32_t now = millis();
  for (auto& u : gUnknown) {
    if (!u.used || k >= max) continue;
    UnknownDev& d = out[k++];
    memcpy(d.addr, u.addr, sizeof(d.addr));
    d.model = u.model;
    d.bestRssi = u.bestRssi;
    d.lastSeenS = (now - u.lastSeenMs) / 1000;
    d.count = u.count;
  }
  return k;
}

int appAllowList(char (*out)[18], int max) {
  int k = 0;
  for (int i = 0; i < gAllowN && k < max; i++) memcpy(out[k++], gAllow[i], 18);
  return k;
}
