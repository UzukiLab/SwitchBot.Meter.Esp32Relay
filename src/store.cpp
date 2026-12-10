// sbmeter firmware - persistent record ring on LittleFS
//
// Partition: min_spiffs "spiffs" (0x3D0000, 128 KB). Core 2.0.17's
// LittleFS.begin() uses partition label "spiffs" by default (checked in
// libraries/LittleFS/src/LittleFS.h), so no partition change is needed.
//
// Why segment files instead of one big ring file: LittleFS stores files as
// copy-on-write CTZ skip lists, so overwriting the middle of a large file
// rewrites every block after it. Append-only segment files of exactly one
// block (128 x 32 B = 4096 B) keep each record write to one block copy plus
// a metadata commit, and dropping the oldest data is a single file delete.
//
// Block budget (4 KB blocks): 32 total = 2 root metadata pair + 23 segment
// blocks + 1 block for the copy-on-write of the segment being appended
// + 2 diag log files (diag.cpp, v0.4.3) + 4 spare (metadata compaction /
// allocator slack). On upgrade from 24 segments the oldest one is dropped. Files live in the root
// directory to avoid a second metadata pair. The device table (64 B) is an
// inline file inside the root metadata.
//
// Wear: all records of one aggregation tick are appended with one
// open/write/close, i.e. ~144 block writes/day for 2 devices at 10 min,
// spread by LittleFS wear levelling over ~28 blocks (~5 erases/block/day:
// decades at 100k cycles). Power loss: LittleFS commits are atomic, so a
// record is either fully present or absent (at most the last tick is lost).
#include "store.h"

#include <Arduino.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "out.h"

#define DEV_FILE "/devs.bin"
#define DEV_TMP "/devs.tmp"
#define NVS_NS "sbmeter"
#define NVS_SEQRES "seqres"

struct DevEntry {
  uint8_t mac[6];
  uint8_t type;
  uint8_t used;
};

static SemaphoreHandle_t sMtx = nullptr;
static bool sOk = false;
static SegIndex sIdx;
static DevEntry sDev[REC_MAX_DEVICES];
static uint32_t sNext = 1;     // next seq to issue
static uint32_t sReserve = 0;  // NVS reserve (all issued seq < sReserve)

namespace {
struct Lock {
  Lock() { if (sMtx) xSemaphoreTake(sMtx, portMAX_DELAY); }
  ~Lock() { if (sMtx) xSemaphoreGive(sMtx); }
};
}  // namespace

static void segPath(uint32_t first, char* out, size_t n) { snprintf(out, n, "/r%08lx", (unsigned long)first); }

static bool parseMac(const char* s, uint8_t m[6]) {
  unsigned v[6];
  if (sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
  for (int i = 0; i < 6; i++) m[i] = (uint8_t)v[i];
  return true;
}

static void saveDevs() {
  File f = LittleFS.open(DEV_TMP, FILE_WRITE);
  if (!f) {
    emitErr("store_dev_write_failed");
    return;
  }
  f.write((const uint8_t*)sDev, sizeof(sDev));
  f.close();
  if (!LittleFS.rename(DEV_TMP, DEV_FILE)) {
    LittleFS.remove(DEV_FILE);
    if (!LittleFS.rename(DEV_TMP, DEV_FILE)) emitErr("store_dev_rename_failed");
  }
}

static void loadDevs() {
  memset(sDev, 0, sizeof(sDev));
  File f = LittleFS.open(DEV_FILE, FILE_READ);
  if (!f) return;
  if (f.size() == sizeof(sDev)) f.read((uint8_t*)sDev, sizeof(sDev));
  f.close();
}

static void saveReserve(uint32_t v) {
  Preferences p;
  if (p.begin(NVS_NS, false)) {
    p.putUInt(NVS_SEQRES, v);
    p.end();
  }
  sReserve = v;
}

// Reads one segment's records into a bitmap of referenced device indexes.
static uint8_t usedDevMask() {
  uint8_t mask = 0;
  uint8_t buf[REC_SIZE * 16];
  for (int s = 0; s < sIdx.n; s++) {
    char path[16];
    segPath(sIdx.first[s], path, sizeof(path));
    File f = LittleFS.open(path, FILE_READ);
    if (!f) continue;
    for (;;) {
      int got = f.read(buf, sizeof(buf));
      if (got < REC_SIZE) break;
      for (int i = 0; i + REC_SIZE <= got; i += REC_SIZE) {
        RecData r;
        if (recUnpack(buf + i, r)) mask |= (uint8_t)(1u << r.dev);
      }
    }
    f.close();
  }
  return mask;
}

static int devIndex(const char* addr, int model) {
  uint8_t mac[6];
  if (!parseMac(addr, mac)) return -1;
  uint8_t type = model >= 0 && model < 256 ? (uint8_t)model : 0;
  for (int i = 0; i < REC_MAX_DEVICES; i++) {
    if (sDev[i].used && !memcmp(sDev[i].mac, mac, 6)) {
      if (type && sDev[i].type != type) {
        sDev[i].type = type;
        saveDevs();
      }
      return i;
    }
  }
  int slot = -1;
  for (int i = 0; i < REC_MAX_DEVICES && slot < 0; i++)
    if (!sDev[i].used) slot = i;
  if (slot < 0) {
    // table full: reuse an index no longer referenced by any stored record
    uint8_t mask = usedDevMask();
    for (int i = 0; i < REC_MAX_DEVICES && slot < 0; i++)
      if (!(mask & (1u << i))) slot = i;
    if (slot < 0) {
      emitErr("store_device_table_full", addr);
      return -1;
    }
  }
  memcpy(sDev[slot].mac, mac, 6);
  sDev[slot].type = type;
  sDev[slot].used = 1;
  saveDevs();
  return slot;
}

static bool mountFs(bool* formatted) {
  *formatted = false;
  if (LittleFS.begin(false, "/littlefs", 4, "spiffs")) return true;
  emitErr("littlefs_mount_failed", "formatting spiffs partition");
  if (!LittleFS.format()) {
    emitErr("littlefs_format_failed");
    return false;
  }
  *formatted = true;
  if (!LittleFS.begin(false, "/littlefs", 4, "spiffs")) {
    emitErr("littlefs_mount_after_format_failed");
    return false;
  }
  return true;
}

static void rebuildIndex() {
  sIdx.clear();
  File root = LittleFS.open("/");
  uint32_t extra = 0;
  if (root && root.isDirectory()) {
    for (File f = root.openNextFile(); f; f = root.openNextFile()) {
      const char* nm = f.name();
      if (nm[0] == '/') nm++;
      size_t sz = f.size();
      bool isDir = f.isDirectory();
      f.close();
      unsigned long first;
      char tail;
      if (isDir || nm[0] != 'r' || strlen(nm) != 9 || sscanf(nm + 1, "%8lx%c", &first, &tail) != 1) continue;
      char path[16];
      segPath((uint32_t)first, path, sizeof(path));
      uint16_t cnt = (uint16_t)((sz / REC_SIZE) > SEG_RECS ? SEG_RECS : sz / REC_SIZE);
      if (cnt == 0) {
        LittleFS.remove(path);
        continue;
      }
      if (!sIdx.insert((uint32_t)first, cnt)) {
        extra++;  // more files than expected; handled below
        LittleFS.remove(path);
        continue;
      }
      if (sz % REC_SIZE) sIdx.lastSealed = true;  // only meaningful if it is the last one
      // keep within SEG_MAX: drop the oldest
      while (sIdx.n > SEG_MAX) {
        segPath(sIdx.first[0], path, sizeof(path));
        LittleFS.remove(path);
        sIdx.removeOldest();
      }
    }
  }
  if (root) root.close();
  if (extra) emitErr("store_extra_segments_removed");
  // verify the newest record's seq
  if (sIdx.n > 0) {
    int s = sIdx.n - 1;
    char path[16];
    segPath(sIdx.first[s], path, sizeof(path));
    File f = LittleFS.open(path, FILE_READ);
    uint8_t b[REC_SIZE];
    RecData r;
    bool ok = false;
    if (f) {
      size_t sz = f.size();
      if (sz % REC_SIZE) sIdx.lastSealed = true;
      if (f.seek((uint32_t)(sIdx.cnt[s] - 1) * REC_SIZE) && f.read(b, REC_SIZE) == REC_SIZE && recUnpack(b, r))
        ok = r.seq == sIdx.first[s] + sIdx.cnt[s] - 1;
      f.close();
    }
    if (!ok) {
      sIdx.lastSealed = true;
      emitErr("store_last_segment_inconsistent", path);
    }
  }
}

bool storeInit() {
  if (!sMtx) sMtx = xSemaphoreCreateMutex();
  Lock l;
  bool formatted = false;
  sOk = mountFs(&formatted);
  if (sOk) {
    rebuildIndex();
    loadDevs();
  } else {
    sIdx.clear();
  }
  Preferences p;
  uint32_t res = 0;
  if (p.begin(NVS_NS, true)) {
    res = p.getUInt(NVS_SEQRES, 0);
    p.end();
  }
  sReserve = res;
  bool has = sIdx.total() > 0;
  sNext = seqInitNext(has, has ? sIdx.seqLast() : 0, res);
  if (seqNeedReserve(sNext, sReserve)) saveReserve(seqNewReserve(sNext));
  JLine j("store");
  j.boolean("ok", sOk).boolean("formatted", formatted).unum("count", sIdx.total())
      .unum("capacity", sOk ? SEG_CAPACITY : 0).unum("segments", sIdx.n)
      .unum("seq_first", has ? sIdx.seqFirst() : sNext).unum("seq_next", sNext);
  if (sOk) j.unum("fs_used", LittleFS.usedBytes()).unum("fs_total", LittleFS.totalBytes());
  j.emit();
  return sOk;
}

int storeAppend(StoreIn* in, int n) {
  if (!sOk || n <= 0) return 0;
  Lock l;
  int stored = 0;
  File f;
  uint32_t openFirst = 0;
  for (int i = 0; i < n; i++) {
    int dev = devIndex(in[i].addr, in[i].model);
    if (dev < 0) continue;
    if (seqNeedReserve(sNext, sReserve)) saveReserve(seqNewReserve(sNext));
    RecData& r = in[i].r;
    r.seq = sNext;
    r.dev = (uint8_t)dev;
    uint8_t b[REC_SIZE];
    recPack(r, b);
    bool written = false;
    for (int attempt = 0; attempt < 2 && !written; attempt++) {
      bool nw, ev;
      sIdx.planAppend(r.seq, &nw, &ev);
      char path[16];
      if (ev) {
        if (f) f.close();
        segPath(sIdx.first[0], path, sizeof(path));
        LittleFS.remove(path);
      }
      uint32_t target = nw ? r.seq : sIdx.first[sIdx.n - 1];
      if (!f || openFirst != target) {
        if (f) f.close();
        segPath(target, path, sizeof(path));
        f = LittleFS.open(path, nw ? FILE_WRITE : FILE_APPEND);
        openFirst = target;
      }
      if (f && f.write(b, REC_SIZE) == REC_SIZE) {
        sIdx.commitAppend(r.seq, nw, ev);
        written = true;
      } else {
        // probably out of space: drop the oldest segment and retry once
        if (f) f.close();
        if (ev) sIdx.removeOldest();
        if (nw) {  // remove the possibly created empty/partial file
          segPath(r.seq, path, sizeof(path));
          LittleFS.remove(path);
        } else {
          sIdx.lastSealed = true;  // file state unknown: start a new segment
        }
        if (sIdx.n > 1) {
          segPath(sIdx.first[0], path, sizeof(path));
          LittleFS.remove(path);
          sIdx.removeOldest();
        }
      }
    }
    if (!written) {
      emitErr("store_write_failed");
      break;
    }
    sNext++;
    stored++;
  }
  if (f) f.close();  // close == sync: the records are durable now
  return stored;
}

int storeRead(uint32_t since, RecData* out, int max) {
  if (!sOk || max <= 0) return 0;
  Lock l;
  // Normally the first located segment yields records. If a segment yields
  // none (damaged file), continue with the next one.
  for (int guard = 0; guard <= SEG_MAX; guard++) {
    uint16_t off;
    int s = sIdx.locate(since, &off);
    if (s < 0) return 0;
    char path[16];
    segPath(sIdx.first[s], path, sizeof(path));
    int k = 0;
    File f = LittleFS.open(path, FILE_READ);
    if (f) {
      if (f.seek((uint32_t)off * REC_SIZE)) {
        uint8_t buf[REC_SIZE * 8];
        int remain = (int)sIdx.cnt[s] - (int)off;
        while (k < max && remain > 0) {
          int want = max - k;
          if (want > 8) want = 8;
          if (want > remain) want = remain;
          int got = f.read(buf, (size_t)want * REC_SIZE);
          if (got < REC_SIZE) break;
          for (int i = 0; i + REC_SIZE <= got; i += REC_SIZE) {
            remain--;
            RecData r;
            if (recUnpack(buf + i, r) && r.seq > since) out[k++] = r;
          }
          if (got < want * REC_SIZE) break;
        }
      }
      f.close();
    }
    if (k > 0) return k;
    // nothing usable in this segment: skip past it
    uint32_t segLast = sIdx.first[s] + sIdx.cnt[s] - 1;
    if (segLast <= since) return 0;
    since = segLast;
  }
  return 0;
}

bool storeDevInfo(uint8_t idx, char addr[18], uint8_t* type) {
  if (idx >= REC_MAX_DEVICES) return false;
  Lock l;
  if (!sDev[idx].used) return false;
  const uint8_t* m = sDev[idx].mac;
  snprintf(addr, 18, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
  *type = sDev[idx].type;
  return true;
}

void storeStats(StoreStats& s) {
  Lock l;
  s.ok = sOk;
  s.count = sIdx.total();
  s.first = s.count ? sIdx.seqFirst() : sNext;
  s.last = sNext - 1;
  s.capacity = sOk ? SEG_CAPACITY : 0;
  s.segments = (uint32_t)sIdx.n;
  s.fsUsed = sOk ? LittleFS.usedBytes() : 0;
  s.fsTotal = sOk ? LittleFS.totalBytes() : 0;
}

size_t storeFormat(const RecData& r, char* buf, size_t cap) {
  char addr[18];
  uint8_t type = 0;
  bool known = storeDevInfo(r.dev, addr, &type);
  return recFormatJson(r, known ? addr : nullptr, type, buf, cap);
}
