// sbmeter firmware - persistent diagnostic event log (see diag.h)
#include "diag.h"

#include <Arduino.h>
#include <LittleFS.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <time.h>

#include "app.h"
#include "config.h"
#include "store.h"

#define DIAG_FILE "/diag.log"
#define DIAG_OLD "/diag.old"
#define DIAG_FILE_MAX 4096        // one LittleFS block per file
#define DIAG_BUF 1536             // RAM buffer between flushes
#define DIAG_FLUSH_MS 60000UL     // <= 1 flash write per minute on average

static SemaphoreHandle_t sMtx = nullptr;
static char sBuf[DIAG_BUF];
static size_t sLen = 0;
static uint32_t sLastFlush = 0;
static bool sFsOk = false;

namespace {
struct Lock {
  Lock() { if (sMtx) xSemaphoreTake(sMtx, portMAX_DELAY); }
  ~Lock() { if (sMtx) xSemaphoreGive(sMtx); }
};
}  // namespace

const char* resetReasonName(int r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO: return "SDIO";
    default: return "UNKNOWN";
  }
}

void diagHeader(JLine& j, const char* ev) {
  char b[12];
  snprintf(b, sizeof(b), "%08lx", (unsigned long)appBootId());
  time_t t = time(nullptr);
  j.str("boot", b).unum("up", appUptimeS()).unum("ts", t > 1700000000 ? (unsigned long)t : 0UL).str("ev", ev);
}

// caller holds the lock
static void flushLocked() {
  if (!sLen || !sFsOk) {
    sLastFlush = millis();
    return;
  }
  File f = LittleFS.open(DIAG_FILE, FILE_APPEND);
  if (f && f.size() + sLen > DIAG_FILE_MAX) {
    f.close();
    LittleFS.remove(DIAG_OLD);
    LittleFS.rename(DIAG_FILE, DIAG_OLD);
    f = LittleFS.open(DIAG_FILE, FILE_WRITE);
  }
  if (f) {
    f.write((const uint8_t*)sBuf, sLen);
    f.close();
  }
  sLen = 0;
  sLastFlush = millis();
}

void diagCommit(JLine& j, bool flushNow) {
  size_t n;
  const char* s = j.finish(&n);
  if (!s || n + 1 > DIAG_BUF) return;
  Lock l;
  if (sLen + n + 1 > DIAG_BUF) flushLocked();
  memcpy(sBuf + sLen, s, n);
  sLen += n;
  sBuf[sLen++] = '\n';
  if (flushNow) flushLocked();
}

void diagInit() {
  if (!sMtx) sMtx = xSemaphoreCreateMutex();
  StoreStats st;
  storeStats(st);
  sFsOk = st.ok;
  DIAG_BEGIN(j, "boot");
  int rr = (int)esp_reset_reason();
  j.str("fw", SBM_FW_VERSION).str("reset", resetReasonName(rr)).num("reset_code", rr)
      .unum("heap", ESP.getFreeHeap()).unum("seq_last", st.last).boolean("fs_ok", st.ok);
  diagCommit(j, true);
}

void diagTick() {
  if (!sMtx) return;
  Lock l;
  if (sLen && millis() - sLastFlush >= DIAG_FLUSH_MS) flushLocked();
}

void diagFlush() {
  if (!sMtx) return;
  Lock l;
  flushLocked();
}

void diagClear() {
  if (!sMtx) return;
  Lock l;
  sLen = 0;
  if (sFsOk) {
    LittleFS.remove(DIAG_FILE);
    LittleFS.remove(DIAG_OLD);
  }
}

static size_t readFile(const char* path, char* dst, size_t cap) {
  File f = LittleFS.open(path, FILE_READ);
  if (!f) return 0;
  int n = f.read((uint8_t*)dst, cap);
  f.close();
  return n > 0 ? (size_t)n : 0;
}

int diagRead(int n, DiagSink sink, void* ctx) {
  if (!sMtx || n <= 0) return 0;
  const size_t cap = 2 * DIAG_FILE_MAX + DIAG_BUF + 2 * 512;  // files may slightly exceed 4 KB
  char* all = (char*)malloc(cap + 1);
  if (!all) return -1;
  size_t len = 0;
  {
    Lock l;
    if (sFsOk) {
      len += readFile(DIAG_OLD, all + len, cap - len);
      len += readFile(DIAG_FILE, all + len, cap - len);
    }
    size_t c = sLen < cap - len ? sLen : cap - len;
    memcpy(all + len, sBuf, c);
    len += c;
  }
  all[len] = 0;
  // count lines, then emit the last n (without the lock: the sink may block)
  int total = 0;
  for (size_t i = 0; i < len; i++)
    if (all[i] == '\n') total++;
  int skip = total > n ? total - n : 0, out = 0;
  size_t start = 0;
  for (size_t i = 0; i < len; i++) {
    if (all[i] != '\n') continue;
    if (skip > 0) {
      skip--;
    } else if (i > start && all[start] == '{') {
      sink(all + start, i - start, ctx);
      out++;
    }
    start = i + 1;
  }
  free(all);
  return out;
}
