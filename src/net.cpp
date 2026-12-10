// sbmeter firmware - Wi-Fi STA, setup portal, HTTP API, mDNS, NTP, OTA
//
// Everything here runs in the "net" task (core 1, priority 1, same as the
// Arduino loop task). Shared state with the loop task:
//  - records: store.cpp (mutex inside)
//  - live device view: appLiveSnapshot() (mutex in main.cpp)
//  - Wi-Fi status for serial commands: sSnap (spinlock)
//  - serial requests (`wifi setup` / `wifi forget`): volatile flags
//
// Security notes: the Wi-Fi password is only ever written to NVS and passed
// to WiFi.begin(); it is never printed, served or logged. The OTA token is
// only printed on serial (`token`), never served over HTTP.
#include "net.h"

#include <Arduino.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <stdarg.h>
#include <time.h>

#include "adv.h"
#include "app.h"
#include "config.h"
#include "diag.h"
#include "store.h"

#define NVS_NS "sbmeter"

static const IPAddress AP_IP(192, 168, 4, 1);
static const IPAddress AP_MASK(255, 255, 255, 0);

// ---------------------------------------------------------------------------
// credentials / token (NVS)
static char sSsid[33];
static char sPass[65];
static volatile bool sHasCreds = false;
static char sToken[33];

static volatile bool sStarted = false;
static volatile bool sReqPortal = false;
static volatile bool sReqForget = false;

struct NetSnap {
  bool connected;
  bool portal;
  char ip[16];
  char ssid[33];
  int rssi;
};
static NetSnap sSnap;
static portMUX_TYPE sMux = portMUX_INITIALIZER_UNLOCKED;

// net task state
static WebServer sServer(80);
static DNSServer sDns;
static bool sConnected = false;
static bool sPortal = false;
static uint32_t sPortalActivity = 0;
enum PortalConn { PC_IDLE, PC_CONNECTING, PC_OK, PC_FAILED };
static PortalConn sPc = PC_IDLE;
static uint32_t sPcStart = 0;
static uint32_t sPortalCloseAt = 0;
static uint32_t sLastAttempt = 0;
static uint32_t sBackoff = SBM_STA_RETRY_MIN_MS;
static bool sMdns = false;
static uint32_t sRebootAt = 0;

struct ApInfo {
  char ssid[33];
  int8_t rssi;
  bool open;
  uint8_t ch;
};
#define AP_LIST_MAX 20
static ApInfo sAps[AP_LIST_MAX];
static int sApN = 0;
static bool sScanRunning = false;
static volatile bool sReqScan = false;   // serial `wifi scan`
static bool sScanSerial = false;         // print the next scan result on serial

// STA attempts / disconnect diagnostics (v0.4.1)
static uint32_t sAttempts = 0;
static uint32_t sAttemptStart = 0;
static volatile bool sAttemptActive = false;  // an attempt is in progress (BLE duty lowered)
static uint32_t sLastAttemptLog = 0;
static bool sAttemptLogged = false;
// Filled by the Arduino WiFi event task, consumed by the net task.
static volatile uint16_t sDiscPending[256];
static uint32_t sDiscLastEmit[256];
static volatile bool sDiscAny = false;
static volatile bool sAssocEvt = false;
static uint32_t sHttpCount = 0;      // requests since the last diag "stat"
static uint32_t sDiscTotal = 0;      // disconnect events since the last diag "stat"
static uint32_t sStaleCount = 0;

// OTA
static bool sOtaAuth = false;
static bool sOtaStarted = false;
static bool sOtaBadType = false;
static char sOtaErr[48];
static size_t sOtaSize = 0;

static void staBegin();

static bool timeSynced() { return time(nullptr) > 1700000000; }

static void wipe(char* p, size_t n) {
  volatile char* v = p;
  while (n--) *v++ = 0;
}

static void onWifiEvent(arduino_event_id_t ev, arduino_event_info_t info) {
  // Arduino event task: only record, never print here
  if (ev == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    uint8_t r = info.wifi_sta_disconnected.reason;
    portENTER_CRITICAL(&sMux);
    if (sDiscPending[r] < 65535) sDiscPending[r] = sDiscPending[r] + 1;
    sDiscAny = true;
    portEXIT_CRITICAL(&sMux);
  } else if (ev == ARDUINO_EVENT_WIFI_STA_CONNECTED) {
    sAssocEvt = true;
  }
}

static const char* authName(int a) {
  switch (a) {
    case WIFI_AUTH_OPEN: return "OPEN";
    case WIFI_AUTH_WEP: return "WEP";
    case WIFI_AUTH_WPA_PSK: return "WPA_PSK";
    case WIFI_AUTH_WPA2_PSK: return "WPA2_PSK";
    case WIFI_AUTH_WPA_WPA2_PSK: return "WPA_WPA2_PSK";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2_ENTERPRISE";
    case WIFI_AUTH_WPA3_PSK: return "WPA3_PSK";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2_WPA3_PSK";
    case WIFI_AUTH_WAPI_PSK: return "WAPI_PSK";
    default: return "UNKNOWN";
  }
}

static const char* cipherName(int c) {
  switch (c) {
    case WIFI_CIPHER_TYPE_NONE: return "NONE";
    case WIFI_CIPHER_TYPE_WEP40: return "WEP40";
    case WIFI_CIPHER_TYPE_WEP104: return "WEP104";
    case WIFI_CIPHER_TYPE_TKIP: return "TKIP";
    case WIFI_CIPHER_TYPE_CCMP: return "CCMP";
    case WIFI_CIPHER_TYPE_TKIP_CCMP: return "TKIP_CCMP";
    default: return "OTHER";
  }
}

void netInit() {
  Preferences p;
  if (!p.begin(NVS_NS, false)) {
    emitErr("nvs_open_failed");
    return;
  }
  sSsid[0] = sPass[0] = sToken[0] = 0;
  if (p.isKey("ssid")) p.getString("ssid", sSsid, sizeof(sSsid));
  if (p.isKey("pass")) p.getString("pass", sPass, sizeof(sPass));
  sHasCreds = sSsid[0] != 0;
  if (p.isKey("token")) p.getString("token", sToken, sizeof(sToken));
  if (strlen(sToken) != 32) {
    static const char HEX_[] = "0123456789abcdef";
    for (int i = 0; i < 32; i += 8) {
      uint32_t r = esp_random();  // RF (BLE) is already on -> true random
      for (int k = 0; k < 8; k++) sToken[i + k] = HEX_[(r >> (4 * k)) & 15];
    }
    sToken[32] = 0;
    p.putString("token", sToken);
  }
  p.end();
}

bool netRadioOn() { return sStarted; }

static void saveCreds(const char* ssid, const char* pass) {
  Preferences p;
  if (p.begin(NVS_NS, false)) {
    p.putString("ssid", ssid);
    p.putString("pass", pass);
    p.end();
  }
}

static void clearCreds() {
  Preferences p;
  if (p.begin(NVS_NS, false)) {
    p.remove("ssid");
    p.remove("pass");
    p.end();
  }
  wipe(sPass, sizeof(sPass));
  sSsid[0] = 0;
  sHasCreds = false;
}

// ---------------------------------------------------------------------------
// serial status lines
static void emitWifi(const char* state, const char* event) {
  JLine j("wifi");
  j.str("state", state);
  if (event) j.str("event", event);
  if (sPortal) j.str("ap_ssid", SBM_AP_SSID).str("ap_ip", "192.168.4.1");
  if (sConnected) {
    j.str("ssid", WiFi.SSID().c_str()).str("ip", WiFi.localIP().toString().c_str()).num("rssi", WiFi.RSSI())
        .num("ch", WiFi.channel()).str("bssid", WiFi.BSSIDstr().c_str());
  } else {
    j.str("ssid", sSsid);
  }
  // password LENGTH only (never content) so truncation can be ruled out
  j.boolean("has_creds", sHasCreds).boolean("portal", sPortal).unum("ssid_len", strlen(sSsid))
      .unum("pass_len", strlen(sPass));
  j.emit();
  DIAG_BEGIN(d, "wifi");
  d.str("state", state);
  if (event) d.str("event", event);
  if (sConnected) {
    d.str("ip", WiFi.localIP().toString().c_str()).num("rssi", WiFi.RSSI()).num("ch", WiFi.channel())
        .str("bssid", WiFi.BSSIDstr().c_str());
  }
  diagCommit(d);
}

static void emitDisconnects(uint32_t now) {
  if (!sDiscAny) return;
  bool more = false;
  for (int r = 0; r < 256; r++) {
    uint16_t cnt;
    portENTER_CRITICAL(&sMux);
    cnt = sDiscPending[r];
    portEXIT_CRITICAL(&sMux);
    if (!cnt) continue;
    if (sDiscLastEmit[r] && now - sDiscLastEmit[r] < 30000UL) {  // same reason: at most once per 30 s
      more = true;
      continue;
    }
    portENTER_CRITICAL(&sMux);
    sDiscPending[r] = 0;
    portEXIT_CRITICAL(&sMux);
    sDiscLastEmit[r] = now ? now : 1;
    JLine j("wifi");
    j.str("state", "disconnected").num("reason", r)
        .str("reason_name", WiFi.disconnectReasonName((wifi_err_reason_t)r)).unum("count", cnt)
        .str("ssid", sSsid).unum("attempt", sAttempts).boolean("portal", sPortal);
    j.emit();
    sDiscTotal += cnt;
    DIAG_BEGIN(d, "wifi_disc");
    d.str("reason_name", WiFi.disconnectReasonName((wifi_err_reason_t)r)).num("reason", r).unum("count", cnt);
    diagCommit(d);
  }
  sDiscAny = more;
}

static void updateSnap() {
  NetSnap s;
  memset(&s, 0, sizeof(s));
  s.connected = sConnected;
  s.portal = sPortal;
  if (sConnected) {
    strncpy(s.ip, WiFi.localIP().toString().c_str(), sizeof(s.ip) - 1);
    strncpy(s.ssid, WiFi.SSID().c_str(), sizeof(s.ssid) - 1);
    s.rssi = WiFi.RSSI();
  } else {
    strncpy(s.ssid, sSsid, sizeof(s.ssid) - 1);
  }
  portENTER_CRITICAL(&sMux);
  sSnap = s;
  portEXIT_CRITICAL(&sMux);
}

static NetSnap getSnap() {
  NetSnap s;
  portENTER_CRITICAL(&sMux);
  s = sSnap;
  portEXIT_CRITICAL(&sMux);
  return s;
}

void netCmdStatus() {
  NetSnap s = getSnap();
  JLine j("wifi");
  j.str("state", s.portal ? "portal" : (s.connected ? "connected" : "disconnected"));
  j.str("ssid", s.ssid);
  if (s.connected) j.str("ip", s.ip).num("rssi", s.rssi);
  if (s.portal) j.str("ap_ssid", SBM_AP_SSID).str("ap_ip", "192.168.4.1");
  j.boolean("sta_connected", s.connected).boolean("has_creds", sHasCreds).boolean("portal", s.portal)
      .boolean("started", sStarted).str("hostname", SBM_HOSTNAME ".local").unum("ssid_len", strlen(sSsid))
      .unum("pass_len", strlen(sPass)).unum("attempts", sAttempts);
  j.emit();
}

void netCmdSetup() {
  sReqPortal = true;
  JLine("info").str("msg", sStarted ? "portal opening" : "portal will open when Wi-Fi starts").emit();
}

void netCmdForget() {
  if (!sStarted) {
    clearCreds();
    JLine("wifi").str("state", "disconnected").str("event", "forgotten").str("ssid", "")
        .boolean("has_creds", false).emit();
  } else {
    sReqForget = true;
  }
}

void netCmdScan() {
  sReqScan = true;
  if (!sStarted) JLine("info").str("msg", "wifi scan runs when Wi-Fi starts (after the boot sequence)").emit();
}

void netCmdToken() { JLine("token").str("token", sToken).emit(); }

void netAddStatus(JLine& j) {
  NetSnap s = getSnap();
  j.str("wifi", s.portal ? "portal" : (s.connected ? "connected" : (sStarted ? "disconnected" : "off")));
  j.str("ssid", s.ssid);
  if (s.connected) j.str("ip", s.ip).num("wifi_rssi", s.rssi);
  else j.null("ip").null("wifi_rssi");
  j.boolean("time_synced", timeSynced());
}

// ---------------------------------------------------------------------------
// portal
static void startApScan() {
  if (sScanRunning) return;
  // async, no hidden networks, active scan 300 ms per channel
  int r = WiFi.scanNetworks(true, false, false, 300);
  sScanRunning = r == WIFI_SCAN_RUNNING || r >= 0;
}

static void pollApScan() {
  if (!sScanRunning) return;
  int r = WiFi.scanComplete();
  if (r == WIFI_SCAN_RUNNING) return;
  sScanRunning = false;
  if (r < 0) {
    if (sScanSerial) {
      sScanSerial = false;
      JLine("wifi_scan_done").num("count", 0).boolean("ok", false).emit();
    }
    return;
  }
  if (sScanSerial) {
    sScanSerial = false;
    for (int i = 0; i < r; i++) {
      wifi_ap_record_t* ap = (wifi_ap_record_t*)WiFi.getScanInfoByIndex(i);
      if (!ap) continue;
      char bssid[18], cc[4] = {0};
      snprintf(bssid, sizeof(bssid), "%02x:%02x:%02x:%02x:%02x:%02x", ap->bssid[0], ap->bssid[1], ap->bssid[2],
               ap->bssid[3], ap->bssid[4], ap->bssid[5]);
      memcpy(cc, ap->country.cc, 2);
      JLine j("wifi_ap");
      j.strn("ssid", (const char*)ap->ssid, strnlen((const char*)ap->ssid, 32)).num("rssi", ap->rssi)
          .unum("ch", ap->primary).str("auth", authName(ap->authmode))
          .str("cipher", cipherName(ap->pairwise_cipher)).str("bssid", bssid).str("country", cc)
          .boolean("configured", sHasCreds && !strncmp((const char*)ap->ssid, sSsid, 32));
      j.emit();
    }
    JLine("wifi_scan_done").num("count", r).boolean("ok", true).emit();
  }
  sApN = 0;
  for (int i = 0; i < r; i++) {
    String s = WiFi.SSID(i);
    if (!s.length() || s.length() > 32) continue;
    int8_t rssi = (int8_t)WiFi.RSSI(i);
    int dup = -1;
    for (int k = 0; k < sApN; k++)
      if (!strcmp(sAps[k].ssid, s.c_str())) dup = k;
    if (dup >= 0) {  // same SSID on several APs: show it once, with the strongest AP's data
      if (rssi > sAps[dup].rssi) {
        sAps[dup].rssi = rssi;
        sAps[dup].open = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
        sAps[dup].ch = (uint8_t)WiFi.channel(i);
      }
      continue;
    }
    if (sApN >= AP_LIST_MAX) {
      // replace the weakest if stronger
      int w = 0;
      for (int k = 1; k < sApN; k++)
        if (sAps[k].rssi < sAps[w].rssi) w = k;
      if (sAps[w].rssi >= rssi) continue;
      dup = w;
    } else {
      dup = sApN++;
    }
    strncpy(sAps[dup].ssid, s.c_str(), 32);
    sAps[dup].ssid[32] = 0;
    sAps[dup].rssi = rssi;
    sAps[dup].open = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
    sAps[dup].ch = (uint8_t)WiFi.channel(i);
  }
  WiFi.scanDelete();
  // sort by RSSI, strongest first
  for (int i = 1; i < sApN; i++)
    for (int k = i; k > 0 && sAps[k].rssi > sAps[k - 1].rssi; k--) {
      ApInfo t = sAps[k];
      sAps[k] = sAps[k - 1];
      sAps[k - 1] = t;
    }
}

static void portalOpen(const char* why) {
  sPortalActivity = millis();
  if (sPortal) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
  if (!WiFi.softAP(SBM_AP_SSID, SBM_AP_PASS)) {
    emitErr("portal_ap_start_failed");
    WiFi.mode(WIFI_STA);
    return;
  }
  sDns.setErrorReplyCode(DNSReplyCode::NoError);
  sDns.start(53, "*", AP_IP);  // captive DNS: every name -> 192.168.4.1
  sPortal = true;
  sPc = PC_IDLE;
  sPortalCloseAt = 0;
  sApN = 0;
  startApScan();
  emitWifi("portal", why);
}

static void portalClose(const char* why) {
  if (!sPortal) return;
  sDns.stop();
  WiFi.softAPdisconnect(true);  // AP off -> STA only
  sPortal = false;
  sPc = PC_IDLE;
  sPortalCloseAt = 0;
  emitWifi(sConnected ? "connected" : "disconnected", why);
}

static bool fromAp() {
  if (!sPortal) return false;
  return sServer.client().localIP() == AP_IP;
}

static void touch() {
  sHttpCount++;
  if (fromAp()) sPortalActivity = millis();
}

// ---------------------------------------------------------------------------
// HTML output (chunked, small static buffer; net task only)
class Html {
 public:
  void begin(int code, const char* ctype = "text/html; charset=utf-8") {
    n_ = 0;
    sServer.sendHeader("Cache-Control", "no-store");
    sServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
    sServer.send(code, ctype, "");
  }
  void add(const char* s) {
    while (*s) {
      if (n_ >= sizeof(buf_)) flush();
      buf_[n_++] = *s++;
    }
  }
  void addf(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    char t[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(t, sizeof(t), fmt, ap);
    va_end(ap);
    add(t);
  }
  void esc(const char* s) {
    for (; *s; s++) {
      switch (*s) {
        case '&': add("&amp;"); break;
        case '<': add("&lt;"); break;
        case '>': add("&gt;"); break;
        case '"': add("&quot;"); break;
        case '\'': add("&#39;"); break;
        default: {
          char c[2] = {*s, 0};
          add(c);
        }
      }
    }
  }
  void end() { flush(); }

 private:
  void flush() {
    if (n_) sServer.sendContent(buf_, n_);
    n_ = 0;
  }
  char buf_[1024];
  size_t n_ = 0;
};
static Html sHtml;

static const char CSS[] =
    "<style>body{font-family:sans-serif;margin:0 auto;padding:12px 16px;max-width:560px;"
    "background:#f4f5f7;color:#222}h1{font-size:1.25em;margin:.4em 0}"
    ".c{background:#fff;border-radius:10px;padding:12px 14px;margin:10px 0;box-shadow:0 1px 3px #0002}"
    ".b{font-size:2em;font-weight:bold}.s{color:#666;font-size:.88em;line-height:1.5}"
    "label{display:block;margin-top:14px}select,input[type=text],input[type=password]{width:100%;"
    "font-size:1.1em;padding:8px;box-sizing:border-box}button{margin-top:18px;width:100%;font-size:1.15em;"
    "padding:11px;background:#1f8f5f;color:#fff;border:0;border-radius:8px}.e{color:#b00}</style>";

static void pageHead(const char* title, int refreshS) {
  sHtml.add("<!doctype html><html lang=\"ja\"><head><meta charset=\"utf-8\">"
            "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">");
  if (refreshS > 0) sHtml.addf("<meta http-equiv=\"refresh\" content=\"%d\">", refreshS);
  sHtml.add("<title>");
  sHtml.add(title);
  sHtml.add("</title>");
  sHtml.add(CSS);
  sHtml.add("</head><body>");
}

static const char* jpName(int m) {
  switch (m) {
    case 'T': case 't': return "温湿度計";
    case 'i': case 'I': return "温湿度計プラス";
    case 'w': case 'W': return "防水温湿度計";
    case '4': case 0x14: return "温湿度計Pro";
    case '5': case 0x15: return "温湿度計Pro CO2";
    default: return "SwitchBot";
  }
}

static void typeStr(int m, char* out, size_t n) {
  if (m > 0x20 && m < 0x7f && m != '"' && m != '\\') snprintf(out, n, "%c", m);
  else if (m >= 0) snprintf(out, n, "0x%02x", m);
  else out[0] = 0;
}

static void pageLive() {
  LiveDev devs[8];
  int nd = appLiveSnapshot(devs, 8);
  StoreStats st;
  storeStats(st);
  sHtml.begin(200);
  pageHead("sbmeter", 60);
  sHtml.add("<h1>温湿度（sbmeter）</h1><div class=\"s\">");
  if (timeSynced()) {
    time_t now = time(nullptr);
    struct tm tm;
    localtime_r(&now, &tm);
    char t[32];
    strftime(t, sizeof(t), "%Y/%m/%d %H:%M", &tm);
    sHtml.add(t);
  } else {
    sHtml.add("時刻未同期");
  }
  uint32_t up = appUptimeS();
  sHtml.addf("・稼働 %lu時間%lu分・集計 %lu分ごと</div>", (unsigned long)(up / 3600), (unsigned long)(up / 60 % 60),
             (unsigned long)(appIntervalS() / 60));
  if (nd == 0) sHtml.add("<div class=\"c\">まだ温湿度計を受信していません。</div>");
  uint32_t nowMs = millis();
  for (int i = 0; i < nd; i++) {
    const LiveDev& d = devs[i];
    char ty[8];
    typeStr(d.model, ty, sizeof(ty));
    sHtml.add("<div class=\"c\"><div class=\"s\">");
    sHtml.add(jpName(d.model));
    sHtml.addf("（%s）%s</div>", ty, d.addr);
    if (d.hasT) sHtml.addf("<div class=\"b\">%.1f ℃　%u %%</div>", (double)d.temp, d.hum);
    else sHtml.add("<div class=\"b\">--</div>");
    sHtml.add("<div class=\"s\">");
    if (d.hasBat) sHtml.addf("電池 %u%%・", d.bat);
    sHtml.addf("受信 %lu件（今の区間）・", (unsigned long)d.nCur);
    if (d.seen)
      sHtml.addf("最終受信 %lu秒前・RSSI %d dBm", (unsigned long)((nowMs - d.lastSeenMs) / 1000), d.rssi);
    else
      sHtml.add("起動後未受信");
    sHtml.add("</div></div>");
  }
  sHtml.add("<div class=\"c\"><a href=\"/chart\">📈 温度の推移（発芽適温の確認）</a></div>");
  sHtml.addf("<div class=\"s\">記録 %lu / %lu件（seq %lu〜%lu）<br>Wi-Fi ", (unsigned long)st.count,
             (unsigned long)st.capacity, (unsigned long)st.first, (unsigned long)st.last);
  if (sConnected) {
    sHtml.esc(WiFi.SSID().c_str());
    sHtml.addf(" %d dBm・%s", WiFi.RSSI(), WiFi.localIP().toString().c_str());
  } else {
    sHtml.add("未接続");
  }
  sHtml.add("<br>" SBM_FW_VERSION "・60秒ごとに自動更新</div>");
  // v0.4.5: discovery list of non-allowlisted meters (collapsed)
  UnknownDev un[8];
  int nu = appUnknownSnapshot(un, 8);
  if (nu > 0) {
    sHtml.addf("<details class=\"c s\"><summary>未登録の温湿度計（%d台）</summary>", nu);
    for (int i = 0; i < nu; i++) {
      char ty[8];
      typeStr(un[i].model, ty, sizeof(ty));
      sHtml.addf("<div>%s（%s）%s・最強 %d dBm・%lu回・最終 %lu秒前</div>", un[i].addr, ty, jpName(un[i].model),
                 un[i].bestRssi, (unsigned long)un[i].count, (unsigned long)un[i].lastSeenS);
    }
    sHtml.add("<div>記録には登録が必要です（シリアルで <code>devices allow &lt;MAC&gt;</code>）。</div></details>");
  }
  sHtml.add("</body></html>");
  sHtml.end();
}

static void pagePortal() {
  sHtml.begin(200);
  pageHead("sbmeter Wi-Fi設定", (sScanRunning && sApN == 0) ? 4 : 0);
  sHtml.add("<h1>sbmeter Wi-Fi設定</h1><div class=\"c s\">接続するWi-Fiを選び、パスワードを入力してください。"
            "<b>2.4GHz帯のネットワークだけ</b>が表示されます（5GHz帯には接続できません）。</div>"
            "<form class=\"c\" method=\"post\" action=\"/save\"><label>ネットワーク</label><select name=\"ssid\">");
  if (sApN == 0) sHtml.add("<option value=\"\">（スキャン中…数秒後に自動で再読み込み）</option>");
  for (int i = 0; i < sApN; i++) {
    sHtml.add("<option value=\"");
    sHtml.esc(sAps[i].ssid);
    sHtml.add("\"");
    if (sHasCreds && !strcmp(sAps[i].ssid, sSsid)) sHtml.add(" selected");
    sHtml.add(">");
    sHtml.esc(sAps[i].ssid);
    sHtml.addf("（%d dBm%s）</option>", sAps[i].rssi, sAps[i].open ? "・鍵なし" : "");
  }
  sHtml.add("</select><label>一覧にない場合はSSIDを入力</label>"
            "<input type=\"text\" name=\"ssid2\" maxlength=\"32\" autocapitalize=\"none\" autocorrect=\"off\">"
            "<label>パスワード</label><input type=\"password\" name=\"pass\" id=\"pw\" maxlength=\"64\" "
            "autocomplete=\"off\"><label class=\"s\"><input type=\"checkbox\" "
            "onclick=\"pw.type=this.checked?'text':'password'\"> パスワードを表示</label>"
            "<button type=\"submit\">保存して接続</button></form><div class=\"s\"><a href=\"/rescan\">再スキャン</a>");
  if (sHasCreds) {
    sHtml.add("・現在の設定: ");
    sHtml.esc(sSsid);
    sHtml.add(sConnected ? "（接続中）" : "（未接続）");
  }
  sHtml.add("<br>15分間操作がないと設定モードは終了します（Wi-Fi未設定の場合は継続）。</div></body></html>");
  sHtml.end();
}

static void pageMessage(int code, const char* title, const char* msgHtml) {
  sHtml.begin(code);
  pageHead(title, 0);
  sHtml.add("<h1>");
  sHtml.add(title);
  sHtml.add("</h1><div class=\"c\">");
  sHtml.add(msgHtml);
  sHtml.add("</div></body></html>");
  sHtml.end();
}

// ---------------------------------------------------------------------------
// handlers
// ---------------------------------------------------------------------------
// v0.4.6: /chart - temperature history drawn in the browser (inline SVG, no
// external libs). Data comes from /api/records (10-min aggregates in the ring).
// Germination bands per crop (sources noted in the page footer).
static const char CHART_BODY[] = R"SBMCHART(<h1>温度の推移</h1>
<div class="c"><div id="crop" class="bt"></div><div id="rng" class="bt"></div>
<svg id="g" viewBox="0 0 420 270" style="width:100%;height:auto;display:block;margin-top:8px"></svg>
<div id="lg" class="s"></div></div>
<div class="c s" id="sum">読み込み中…</div>
<div class="c s">帯：緑＝発芽適温、赤線＝高温の目安。測っているのは気温で、種のまわり（養液側）の温度とは差があります。<br>
出典：ルッコラ15〜20℃（コメリ）、サラダ菜（レタス）18〜20℃・高温限界25℃（長野県 野菜栽培指標）、小松菜15〜30℃（トーホク）、水菜15〜25℃（コメリ）。<br><a href="/">← 現在値に戻る</a></div>
<style>.bt{display:flex;flex-wrap:wrap;gap:6px;margin:4px 0}.bt button{margin:0;width:auto;font-size:.9em;padding:5px 10px;border:1px solid #bbb;border-radius:14px;background:#fff;color:#333}.bt button.on{background:#2e7d32;color:#fff;border-color:#2e7d32}</style>
<script>
var CROPS=[["ルッコラ",15,20,25],["サラダ菜",18,20,25],["小松菜",15,30,35],["水菜",15,25,null]];
var RNG=[["24時間",1],["3日",3],["10日",10]],COL=["#d84315","#1565c0","#6a1b9a","#00838f"];
var ci=+(localStorage.sbCrop||0),ri=0,D={};
function nm(t){return t=="w"||t=="W"?"防水温湿度計":t=="i"||t=="I"?"温湿度計プラス":"温湿度計";}
function btns(id,a,cur,f){var e=document.getElementById(id);e.innerHTML="";a.forEach(function(x,i){var b=document.createElement("button");b.textContent=x[0];if(i==cur)b.className="on";b.onclick=function(){f(i)};e.appendChild(b);});}
function ui(){btns("crop",CROPS,ci,function(i){ci=i;try{localStorage.sbCrop=i}catch(e){}ui();});btns("rng",RNG,ri,function(i){ri=i;ui();});draw();}
function load(since,n){fetch("/api/records?since="+since+"&limit=1000").then(function(r){return r.text()}).then(function(tx){var k=0,last=since;tx.split("\n").forEach(function(l){if(!l)return;var o;try{o=JSON.parse(l)}catch(e){return}k++;last=o.seq+1;if(!o.addr||o.t_avg==null||o.ts<1.6e9)return;(D[o.addr]=D[o.addr]||{ty:o.type,p:[]}).p.push([o.ts,o.t_avg,o.t_min,o.t_max]);});if(k>=1000&&n<5)load(last,n+1);else ui();}).catch(function(){document.getElementById("sum").textContent="データを取得できませんでした";});}
function el(t,a,x){var e=document.createElementNS("http://www.w3.org/2000/svg",t);for(var k in a)e.setAttribute(k,a[k]);if(x!=null)e.textContent=x;return e;}
function draw(){var g=document.getElementById("g");while(g.firstChild)g.removeChild(g.firstChild);
var now=Date.now()/1e3,t0=now-RNG[ri][1]*86400,c=CROPS[ci],ks=Object.keys(D),lo=1e9,hi=-1e9;
ks.forEach(function(a){D[a].p.forEach(function(p){if(p[0]>=t0){lo=Math.min(lo,p[2]);hi=Math.max(hi,p[3]);}});});
if(lo>hi){lo=10;hi=25;}lo=Math.floor(Math.min(lo,c[1])-1);hi=Math.ceil(Math.max(hi,c[3]||c[2])+1);
var L=34,R=414,T=8,B=244,X=function(t){return L+(t-t0)/(now-t0)*(R-L)},Y=function(v){return B-(v-lo)/(hi-lo)*(B-T)};
g.appendChild(el("rect",{x:L,y:Y(c[2]),width:R-L,height:Y(c[1])-Y(c[2]),fill:"#43a04733"}));
if(c[3])g.appendChild(el("line",{x1:L,x2:R,y1:Y(c[3]),y2:Y(c[3]),stroke:"#e53935","stroke-dasharray":"5 4"}));
var st=(hi-lo)>16?5:2;for(var v=Math.ceil(lo/st)*st;v<=hi;v+=st){g.appendChild(el("line",{x1:L,x2:R,y1:Y(v),y2:Y(v),stroke:"#0001"}));g.appendChild(el("text",{x:L-4,y:Y(v)+5,"text-anchor":"end","font-size":14,fill:"#666"},v));}
var dd=new Date(t0*1e3);dd.setHours(0,0,0,0);var hs=RNG[ri][1]==1?6:RNG[ri][1]==3?12:48;
for(var t=dd/1e3;t<=now;t+=hs*3600){if(t<t0)continue;var d=new Date(t*1e3),x=X(t),lb=d.getHours()?d.getHours()+"時":(d.getMonth()+1)+"/"+d.getDate();g.appendChild(el("line",{x1:x,x2:x,y1:T,y2:B,stroke:"#0001"}));g.appendChild(el("text",{x:x,y:B+20,"text-anchor":"middle","font-size":14,fill:"#666"},lb));}
var lg="",sm="<b>"+c[0]+"</b>の発芽適温 "+c[1]+"〜"+c[2]+"℃（直近"+RNG[ri][0]+"）<br>";
ks.forEach(function(a,i){var ps=D[a].p.filter(function(p){return p[0]>=t0}),col=COL[i%4];if(!ps.length)return;
var band="",line="",inb=0;ps.forEach(function(p,j){var x=X(p[0]).toFixed(1),br=j&&p[0]-ps[j-1][0]>1500;line+=(j&&!br?"L":"M")+x+" "+Y(p[1]).toFixed(1);if(p[1]>=c[1]&&p[1]<=c[2])inb++;});
var up=ps.map(function(p){return X(p[0]).toFixed(1)+" "+Y(p[3]).toFixed(1)}),dn=ps.map(function(p){return X(p[0]).toFixed(1)+" "+Y(p[2]).toFixed(1)}).reverse();
g.appendChild(el("path",{d:"M"+up.join("L")+"L"+dn.join("L")+"Z",fill:col,"fill-opacity":.12}));
g.appendChild(el("path",{d:line,fill:"none",stroke:col,"stroke-width":2}));
var la=ps[ps.length-1],mn=Math.min.apply(null,ps.map(function(p){return p[2]})),mx=Math.max.apply(null,ps.map(function(p){return p[3]}));
lg+="<span style='color:"+col+"'>━</span> "+nm(D[a].ty)+"（…"+a.slice(-5)+"）　";
sm+="<span style='color:"+col+"'>━</span> "+nm(D[a].ty)+"：現在 "+la[1].toFixed(1)+"℃・最低 "+mn.toFixed(1)+"・最高 "+mx.toFixed(1)+"・適温内 <b>"+Math.round(inb*100/ps.length)+"%</b><br>";});
document.getElementById("lg").innerHTML=lg;document.getElementById("sum").innerHTML=ks.length?sm:"まだ記録がありません（時刻同期後の記録だけ表示します）";}
load(0,0);
</script></body></html>)SBMCHART";

static void pageChart() {
  sHtml.begin(200);
  pageHead("sbmeter 温度の推移", 0);
  sHtml.add(CHART_BODY);
  sHtml.end();
}

static void hChart() {
  touch();
  if (sPortal && fromAp()) {
    sServer.sendHeader("Location", "/");
    sServer.send(302, "text/plain", "");
    return;
  }
  pageChart();
}

static void hRoot() {
  touch();
  if (fromAp()) pagePortal();
  else pageLive();
}

static void hRescan() {
  touch();
  if (sPortal) startApScan();
  sServer.sendHeader("Location", "/");
  sServer.send(302, "text/plain", "");
}

static void hSave() {
  touch();
  if (!fromAp()) {
    sServer.send(403, "application/json", "{\"ok\":false,\"err\":\"portal_only\"}");
    return;
  }
  String ssid = sServer.arg("ssid2");
  ssid.trim();
  if (!ssid.length()) ssid = sServer.arg("ssid");
  String pass = sServer.arg("pass");
  size_t pl = pass.length();
  bool ok = ssid.length() >= 1 && ssid.length() <= 32 && (pl == 0 || (pl >= 8 && pl <= 64));
  if (ok) {
    strncpy(sSsid, ssid.c_str(), sizeof(sSsid) - 1);
    sSsid[sizeof(sSsid) - 1] = 0;
    strncpy(sPass, pass.c_str(), sizeof(sPass) - 1);
    sPass[sizeof(sPass) - 1] = 0;
  }
  for (size_t i = 0; i < pl; i++) pass.setCharAt(i, 0);  // best effort wipe of the request copy
  if (!ok) {
    pageMessage(400, "入力エラー",
                "SSIDは1〜32文字、パスワードは8〜63文字（または空欄）で入力してください。"
                "<br><a href=\"/\">戻る</a>");
    return;
  }
  saveCreds(sSsid, sPass);
  sHasCreds = true;
  WiFi.disconnect(false, false);
  sAttemptLogged = false;  // always log this attempt (with the chosen BSSID)
  staBegin();
  sPc = PC_CONNECTING;
  sPcStart = millis();
  emitWifi("portal", "credentials_saved");  // includes pass_len (length only)
  sHtml.begin(200);
  pageHead("接続中", 0);
  sHtml.add("<h1>接続を試しています</h1><div class=\"c\" id=\"m\">「");
  sHtml.esc(sSsid);
  sHtml.add("」に接続中です…（最大20秒）</div><div class=\"s\">この画面が切れた場合は、スマホを再度"
            " sbmeter-setup に接続して http://192.168.4.1/ を開いてください。</div><script>"
            "function f(){fetch('/portal/state').then(function(r){return r.json()}).then(function(j){"
            "if(j.state=='connected'){m.innerHTML='接続しました。IPアドレス: <b>'+j.ip+'</b><br>'+"
            "'PCからは http://'+j.ip+'/ （または http://sbmeter.local/ ）で見られます。<br>'+"
            "'約10秒後に設定用Wi-Fi（sbmeter-setup）は停止します。';}"
            "else if(j.state=='failed'){m.innerHTML='接続できませんでした。SSIDとパスワードを確認して'+"
            "'<a href=\"/\">やり直してください</a>。';}else setTimeout(f,2000);})"
            ".catch(function(){setTimeout(f,2000);});}setTimeout(f,2000);</script></body></html>");
  sHtml.end();
}

static void hPortalState() {
  touch();
  static const char* names[] = {"idle", "connecting", "connected", "failed"};
  JLine j(nullptr);
  j.str("state", names[sPc]).str("ssid", sSsid);
  if (sConnected) j.str("ip", WiFi.localIP().toString().c_str());
  else j.str("ip", "");
  size_t n;
  const char* s = j.finish(&n);
  sServer.sendHeader("Cache-Control", "no-store");
  sServer.send(200, "application/json", s ? s : "{}");
}

static void hStatus() {
  touch();
  StoreStats st;
  storeStats(st);
  LiveDev devs[8];
  int nd = appLiveSnapshot(devs, 8);
  bool synced = timeSynced();
  char boot[12];
  snprintf(boot, sizeof(boot), "%08lx", (unsigned long)appBootId());
  JLine j(nullptr);
  j.str("fw", SBM_FW_VERSION).str("boot", boot).unum("up", appUptimeS())
      .unum("ts_now", synced ? (unsigned long)time(nullptr) : 0UL).boolean("time_synced", synced);
  if (sConnected) {
    j.str("ip", WiFi.localIP().toString().c_str()).str("ssid", WiFi.SSID().c_str()).num("wifi_rssi", WiFi.RSSI());
  } else {
    j.str("ip", "").str("ssid", sSsid).null("wifi_rssi");
  }
  j.unum("seq_first", st.first).unum("seq_last", st.last).unum("rec_capacity", st.capacity)
      .unum("rec_count", st.count).unum("interval_s", appIntervalS()).str("scanmode", appScanModeName());
  j.openArr("devices");
  uint32_t nowMs = millis();
  for (int i = 0; i < nd; i++) {
    char ty[8];
    typeStr(devs[i].model, ty, sizeof(ty));
    j.openObj().str("addr", devs[i].addr);
    if (ty[0]) j.str("type", ty); else j.null("type");
    if (devs[i].seen) j.unum("last_seen_s", (nowMs - devs[i].lastSeenMs) / 1000).num("rssi", devs[i].rssi);
    else j.null("last_seen_s").null("rssi");
    j.unum("n_current", devs[i].nCur);
    j.closeObj();
  }
  j.closeArr();
  {
    uint16_t itv, win;
    appScanApplied(&itv, &win);
    j.unum("scan_interval_ms", itv).unum("scan_window_ms", win).boolean("wifi_connecting", netConnecting());
  }
  j.unum("heap", ESP.getFreeHeap()).unum("heap_min", ESP.getMinFreeHeap());
  size_t n;
  const char* s = j.finish(&n);
  sServer.sendHeader("Cache-Control", "no-store");
  if (s) sServer.send(200, "application/json", s);
  else sServer.send(500, "application/json", "{\"ok\":false,\"err\":\"overflow\"}");
}

static RecData sRecBuf[16];
static char sRecTxt[16 * (REC_JSON_MAX + 1)];

static void hRecords() {
  touch();
  uint32_t since = 0;
  if (sServer.hasArg("since")) since = (uint32_t)strtoul(sServer.arg("since").c_str(), nullptr, 10);
  long limit = SBM_RECORDS_LIMIT_DEFAULT;
  if (sServer.hasArg("limit")) limit = atol(sServer.arg("limit").c_str());
  if (limit < 1) limit = 1;
  if (limit > SBM_RECORDS_LIMIT_MAX) limit = SBM_RECORDS_LIMIT_MAX;
  StoreStats st;
  storeStats(st);
  char t[16];
  if (st.count && st.first > 0 && since < st.first - 1) {
    snprintf(t, sizeof(t), "%lu", (unsigned long)st.first);
    sServer.sendHeader("X-Seq-First", t);
  }
  snprintf(t, sizeof(t), "%lu", (unsigned long)st.last);
  sServer.sendHeader("X-Seq-Last", t);
  sServer.sendHeader("Cache-Control", "no-store");
  sServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
  sServer.send(200, "application/x-ndjson", "");
  long sent = 0;
  uint32_t cur = since;
  while (sent < limit) {
    long want = limit - sent;
    if (want > 16) want = 16;
    int k = storeRead(cur, sRecBuf, (int)want);
    if (k <= 0) break;
    size_t n = 0;
    for (int i = 0; i < k; i++) {
      size_t l = storeFormat(sRecBuf[i], sRecTxt + n, sizeof(sRecTxt) - n - 1);
      if (l) {
        n += l;
        sRecTxt[n++] = '\n';
      }
    }
    if (n) sServer.sendContent(sRecTxt, n);
    cur = sRecBuf[k - 1].seq;
    sent += k;
    if (!sServer.client().connected()) break;
  }
  // terminating chunk is sent by WebServer::_finalizeResponse()
}

static bool tokenOk(const String& h) {
  if (h.length() != 32 || strlen(sToken) != 32) return false;
  uint8_t diff = 0;
  for (int i = 0; i < 32; i++) diff |= (uint8_t)(h[i] ^ sToken[i]);
  return diff == 0;
}

static void otaFail(const char* e) {
  if (!sOtaErr[0]) {
    strncpy(sOtaErr, e, sizeof(sOtaErr) - 1);
    sOtaErr[sizeof(sOtaErr) - 1] = 0;
  }
}

static void hOtaBody() {
  if (sServer.header("Content-Type").startsWith("multipart/")) {
    // upload() path: server.raw() is not valid here; reject in hOtaDone
    sOtaBadType = true;
    return;
  }
  HTTPRaw& raw = sServer.raw();
  switch (raw.status) {
    case RAW_START: {
      sOtaAuth = tokenOk(sServer.header("X-Token"));
      sOtaStarted = false;
      sOtaBadType = false;
      sOtaErr[0] = 0;
      sOtaSize = 0;
      if (!sOtaAuth) return;
      int len = sServer.clientContentLength();
      if (len <= 0) {
        otaFail("content_length_required");
        return;
      }
      if (!Update.begin((size_t)len, U_FLASH)) {
        otaFail(Update.errorString());
        return;
      }
      sOtaStarted = true;
      JLine("ota").str("state", "start").num("size", len).emit();
      {
        DIAG_BEGIN(d, "ota");
        d.str("state", "start").num("size", len);
        diagCommit(d);
      }
      break;
    }
    case RAW_WRITE:
      if (sOtaStarted && !sOtaErr[0]) {
        if (Update.write(raw.buf, raw.currentSize) != raw.currentSize) {
          otaFail(Update.errorString());
          Update.abort();
        } else {
          sOtaSize += raw.currentSize;
        }
      }
      break;
    case RAW_END:
      if (sOtaStarted && !sOtaErr[0] && !Update.end(true)) otaFail(Update.errorString());
      break;
    case RAW_ABORTED:
      if (sOtaStarted) Update.abort();
      otaFail("upload_aborted");
      JLine("ota").str("state", "error").str("err", sOtaErr).unum("received", sOtaSize).emit();
      break;
  }
}

static void hOtaDone() {
  sHttpCount++;
  JLine j(nullptr);
  int code = 200;
  if (sOtaBadType) {
    code = 415;
    j.boolean("ok", false).str("err", "use application/octet-stream body");
    sOtaBadType = false;
  } else if (!sOtaAuth) {
    code = 401;
    j.boolean("ok", false).str("err", "bad_token");
    JLine("ota").str("state", "rejected").str("err", "bad_token").emit();
  } else if (sOtaErr[0] || !sOtaStarted || !Update.isFinished()) {
    code = 500;
    if (!sOtaErr[0]) otaFail("incomplete");
    j.boolean("ok", false).str("err", sOtaErr);
    JLine("ota").str("state", "error").str("err", sOtaErr).unum("received", sOtaSize).emit();
    DIAG_BEGIN(d, "ota");
    d.str("state", "error").str("err", sOtaErr).unum("received", sOtaSize);
    diagCommit(d, true);
  } else {
    j.boolean("ok", true).unum("size", sOtaSize);
    JLine("ota").str("state", "ok").unum("size", sOtaSize).str("msg", "rebooting in 3 s").emit();
    DIAG_BEGIN(d, "ota");
    d.str("state", "ok").unum("size", sOtaSize);
    diagCommit(d, true);
    sRebootAt = millis() + 3000;
    if (!sRebootAt) sRebootAt = 1;
  }
  sOtaAuth = sOtaStarted = false;
  size_t n;
  const char* s = j.finish(&n);
  sServer.send(code, "application/json", s ? s : "{}");
}

static void diagHttpSink(const char* line, size_t len, void*) {
  sServer.sendContent(line, len);
  sServer.sendContent("\n", 1);
}

static void hDiag() {
  touch();
  long n = sServer.hasArg("n") ? atol(sServer.arg("n").c_str()) : 200;
  if (n < 1) n = 1;
  if (n > 1000) n = 1000;
  diagFlush();  // the newest events are in the file too (cheap; rare request)
  sServer.sendHeader("Cache-Control", "no-store");
  sServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
  sServer.send(200, "application/x-ndjson", "");
  diagRead((int)n, diagHttpSink, nullptr);
}

static void hDevices() {
  touch();
  char allow[8][18];
  int na = appAllowList(allow, 8);
  LiveDev live[8];
  int nl = appLiveSnapshot(live, 8);
  UnknownDev un[8];
  int nu = appUnknownSnapshot(un, 8);
  uint32_t nowMs = millis();
  char ty[8];
  sHtml.begin(200, "application/json");
  sHtml.addf("{\"allowlist_active\":%s,\"allow\":[", na ? "true" : "false");
  for (int i = 0; i < na; i++) sHtml.addf("%s\"%s\"", i ? "," : "", allow[i]);
  sHtml.add("],\"tracked\":[");
  for (int i = 0; i < nl; i++) {
    typeStr(live[i].model, ty, sizeof(ty));
    sHtml.addf("%s{\"addr\":\"%s\",\"type\":\"%s\",", i ? "," : "", live[i].addr, ty);
    if (live[i].seen)
      sHtml.addf("\"last_seen_s\":%lu,\"rssi\":%d,", (unsigned long)((nowMs - live[i].lastSeenMs) / 1000),
                 live[i].rssi);
    else
      sHtml.add("\"last_seen_s\":null,\"rssi\":null,");
    sHtml.addf("\"n_current\":%lu}", (unsigned long)live[i].nCur);
  }
  sHtml.add("],\"unknown\":[");
  for (int i = 0; i < nu; i++) {
    typeStr(un[i].model, ty, sizeof(ty));
    sHtml.addf("%s{\"addr\":\"%s\",\"type\":\"%s\",\"rssi_best\":%d,\"last_seen_s\":%lu,\"count\":%lu}",
               i ? "," : "", un[i].addr, ty, un[i].bestRssi, (unsigned long)un[i].lastSeenS,
               (unsigned long)un[i].count);
  }
  sHtml.add("]}");
  sHtml.end();
}

static void hNotFound() {
  touch();
  if (fromAp()) {  // captive portal: send OS connectivity checks to the setup page
    sServer.sendHeader("Location", "http://192.168.4.1/");
    sServer.send(302, "text/plain", "");
    return;
  }
  sServer.send(404, "application/json", "{\"ok\":false,\"err\":\"not_found\"}");
}

static void setupServer() {
  static const char* hdrs[] = {"X-Token", "Content-Type"};
  sServer.collectHeaders(hdrs, 2);
  sServer.on("/", HTTP_GET, hRoot);
  sServer.on("/chart", HTTP_GET, hChart);
  sServer.on("/rescan", HTTP_GET, hRescan);
  sServer.on("/save", HTTP_POST, hSave);
  sServer.on("/portal/state", HTTP_GET, hPortalState);
  sServer.on("/api/status", HTTP_GET, hStatus);
  sServer.on("/api/records", HTTP_GET, hRecords);
  sServer.on("/api/ota", HTTP_POST, hOtaDone, hOtaBody);
  sServer.on("/api/diag", HTTP_GET, hDiag);
  sServer.on("/api/devices", HTTP_GET, hDevices);
  sServer.onNotFound(hNotFound);
  sServer.begin();
}

// ---------------------------------------------------------------------------
static void staBegin() {
  if (!sHasCreds) return;
  uint32_t now = millis();
  sAttempts++;
  sAttemptStart = now;
  sAttemptActive = true;
  sLastAttempt = now;
  // v0.4.2: several APs can share the SSID (seen: user's router ch2 -47 dBm and
  // an unknown one ch1 -79 dBm). Core 2.0.17 defaults to WIFI_FAST_SCAN, which
  // takes the FIRST match in channel order (ch1). Do a short targeted scan and
  // pin the strongest BSSID/channel; fall back to all-channel/by-signal.
  uint8_t bssid[6];
  int32_t ch = 0;
  int apRssi = 0;
  bool pinned = false;
  if (!sScanRunning) {
    int n = WiFi.scanNetworks(false, false, false, 120, 0, sSsid);
    int best = -1;
    for (int i = 0; i < n; i++)
      if (WiFi.SSID(i) == sSsid && (best < 0 || WiFi.RSSI(i) > WiFi.RSSI(best))) best = i;
    if (best >= 0) {
      memcpy(bssid, WiFi.BSSID(best), 6);
      ch = WiFi.channel(best);
      apRssi = WiFi.RSSI(best);
      pinned = true;
    }
    WiFi.scanDelete();
    sAttemptStart = sLastAttempt = millis();
  }
  if (!sAttemptLogged || now - sLastAttemptLog >= 60000UL) {  // at most once per minute
    sAttemptLogged = true;
    sLastAttemptLog = now;
    JLine j("wifi");
    j.str("state", "disconnected").str("event", "attempt").unum("attempt", sAttempts).str("ssid", sSsid)
        .unum("pass_len", strlen(sPass)).unum("next_retry_s", sBackoff / 1000).boolean("portal", sPortal);
    if (pinned) {
      char b[18];
      snprintf(b, sizeof(b), "%02x:%02x:%02x:%02x:%02x:%02x", bssid[0], bssid[1], bssid[2], bssid[3], bssid[4],
               bssid[5]);
      j.str("bssid", b).num("ch", ch).num("ap_rssi", apRssi);
    } else {
      j.null("bssid").null("ch").null("ap_rssi").str("msg", "ssid not found in pre-scan; all-channel scan");
    }
    j.emit();
    DIAG_BEGIN(d, "wifi_attempt");
    d.unum("attempt", sAttempts).boolean("found", pinned);
    if (pinned) d.num("ch", ch).num("ap_rssi", apRssi);
    diagCommit(d);
  }
  if (pinned) WiFi.begin(sSsid, sPass, ch, bssid);
  else WiFi.begin(sSsid, sPass);
}

bool netConnecting() {
  return sAttemptActive;
}

static void netTask(void*) {
  WiFi.persistent(false);       // credentials live in our own NVS keys only
  WiFi.setAutoReconnect(false); // reconnects are scheduled below (keeps the portal AP channel stable)
  WiFi.setHostname(SBM_HOSTNAME);
  // Accept WPA (TKIP) / WPA2 / WPA3-transition routers; PMF capable, not required
  // (Arduino's default pmf_cfg). WEP / open networks with a password are rejected.
  WiFi.setMinSecurity(WIFI_AUTH_WPA_PSK);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);      // v0.4.2: not FAST_SCAN (first match wins)
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_CONNECTED);
  WiFi.mode(WIFI_STA);
  {
    // Japan: channels 1..13 (14 is 11b only and not used by home routers).
    // AUTO policy additionally follows the AP's country IE.
    wifi_country_t c;
    memset(&c, 0, sizeof(c));
    memcpy(c.cc, "JP", 3);
    c.schan = 1;
    c.nchan = 13;
    c.policy = WIFI_COUNTRY_POLICY_AUTO;
    if (esp_wifi_set_country(&c) != ESP_OK) emitErr("wifi_set_country_failed");
  }
  // Modem sleep stays at the default WIFI_PS_MIN_MODEM (mandatory with BT; see config.h).
  // WiFi.setSleep() is intentionally never called.
  configTzTime(SBM_TZ, SBM_NTP1, SBM_NTP2);
  setupServer();
  if (sHasCreds) {
    emitWifi("disconnected", "connecting");
    staBegin();
  } else {
    portalOpen("no_credentials");
  }
  pinMode(SBM_BOOT_BUTTON_PIN, INPUT_PULLUP);
  bool btnArmed = false, btnDown = false, btnFired = false;
  uint32_t btnSince = 0, lastBtn = 0, lastSnap = 0;
  uint32_t lastStat = millis(), lastLinkCheck = 0;
  bool wasSynced = false, everConnected = false;
  int staleStrikes = 0;

  for (;;) {
    uint32_t now = millis();
    if (sReqForget) {
      sReqForget = false;
      clearCreds();
      WiFi.disconnect(false, false);
      emitWifi("disconnected", "forgotten");
      portalOpen("no_credentials");
    }
    if (sReqPortal) {
      sReqPortal = false;
      portalOpen("serial");
    }
    // BOOT button: GPIO0 is a strapping pin, but it is only sampled by the ROM
    // at reset; reading it here (long after boot) cannot affect booting.
    if (now - lastBtn >= 20) {
      lastBtn = now;
      bool low = digitalRead(SBM_BOOT_BUTTON_PIN) == LOW;
      if (!low) {
        btnArmed = true;  // must be seen released once (ignores a line held low from start)
        btnDown = false;
      } else if (btnArmed) {
        if (!btnDown) {
          btnDown = true;
          btnFired = false;
          btnSince = now;
        } else if (!btnFired && now - btnSince >= SBM_BOOT_BUTTON_HOLD_MS) {
          btnFired = true;  // once per press
          portalOpen("button");
        }
      }
    }

    sServer.handleClient();
    if (sPortal) sDns.processNextRequest();
    if (sReqScan) {
      sReqScan = false;
      sScanSerial = true;
      if (!sConnected && sAttemptActive) {
        WiFi.disconnect(false, false);  // a running connect attempt makes the scan fail
        sAttemptActive = false;
      }
      startApScan();
      if (!sScanRunning) {
        sScanSerial = false;
        JLine("wifi_scan_done").num("count", 0).boolean("ok", false).str("err", "scan_start_failed").emit();
      }
      sLastAttempt = millis();  // postpone the next reconnect until the scan is over
    }
    if (sScanRunning) {
      pollApScan();
      if (sScanRunning) sLastAttempt = millis();
    }
    // v0.4.1 fix: handlers above (hSave) set timestamps with millis(); `now`
    // read before them would make "now - start" underflow (that is why
    // connect_failed fired immediately after credentials_saved in v0.4.0).
    now = millis();
    emitDisconnects(now);
    if (sAssocEvt) {
      sAssocEvt = false;
      JLine("wifi").str("state", "disconnected").str("event", "associated").str("ssid", sSsid)
          .str("msg", "link up, waiting for DHCP").emit();
    }
    if (sAttemptActive && (sConnected || now - sAttemptStart >= SBM_STA_ATTEMPT_WINDOW_MS)) sAttemptActive = false;

    if (now - lastSnap >= 250) {
      lastSnap = now;
      bool conn = WiFi.status() == WL_CONNECTED && (uint32_t)WiFi.localIP() != 0;
      if (conn != sConnected) {
        sConnected = conn;
        if (conn) {
          // v0.4.3: re-create the listening socket after every reconnect so a
          // socket left in a bad state by the link drop cannot keep HTTP dead
          if (everConnected) {
            sServer.stop();
            sServer.begin();
          }
          everConnected = true;
          staleStrikes = 0;
          sBackoff = SBM_STA_RETRY_MIN_MS;
          sAttemptActive = false;
          sAttemptLogged = false;  // log the next attempt immediately after a future drop
          if (!sMdns) {
            sMdns = MDNS.begin(SBM_HOSTNAME);
            if (sMdns) MDNS.addService("http", "tcp", 80);
          }
          emitWifi("connected", nullptr);
        } else {
          emitWifi("disconnected", nullptr);
          sBackoff = SBM_STA_RETRY_MIN_MS;
          sLastAttempt = now - SBM_STA_RETRY_MIN_MS + 5000;  // first retry after ~5 s
        }
      }
      updateSnap();
      bool synced = timeSynced();
      if (synced != wasSynced) {
        wasSynced = synced;
        if (synced) {
          DIAG_BEGIN(d, "ntp");
          d.str("state", "synced");
          diagCommit(d);
        }
      }
    }
    // v0.4.3: "connected" but the AP is gone (no beacons yet no disconnect
    // event): esp_wifi_sta_get_ap_info() fails -> WiFi.RSSI() returns 0.
    // Two consecutive failures 15 s apart force a disconnect -> normal retry path.
    if (sConnected && now - lastLinkCheck >= 15000UL) {
      lastLinkCheck = now;
      if (WiFi.RSSI() == 0 || WiFi.status() != WL_CONNECTED) {
        if (++staleStrikes >= 2) {
          staleStrikes = 0;
          sStaleCount++;
          JLine("wifi").str("state", "connected").str("event", "link_stale_reconnect").emit();
          DIAG_BEGIN(d, "wifi_stale");
          d.unum("count", sStaleCount);
          diagCommit(d);
          WiFi.disconnect(false, false);
        }
      } else {
        staleStrikes = 0;
      }
    }
    // v0.4.3: 10-minute statistics for the diag log
    if (now - lastStat >= 600000UL) {
      lastStat = now;
      DIAG_BEGIN(d, "stat");
      d.unum("http", sHttpCount).unum("heap", ESP.getFreeHeap()).unum("heap_min", ESP.getMinFreeHeap())
          .boolean("wifi", sConnected).unum("attempts", sAttempts).unum("disc", sDiscTotal)
          .unum("stale", sStaleCount);
      if (sConnected) d.num("rssi", WiFi.RSSI()).num("ch", WiFi.channel());
      else d.null("rssi");
      StoreStats st;
      storeStats(st);
      d.unum("seq_last", st.last);
      {
        uint16_t itv, win;
        appScanApplied(&itv, &win);
        d.unum("scan_win", win);
        LiveDev devs[8];
        int nd = appLiveSnapshot(devs, 8);
        d.openArr("devices");
        for (int i = 0; i < nd; i++) {
          char ty[8];
          typeStr(devs[i].model, ty, sizeof(ty));
          d.openObj().str("addr", devs[i].addr).str("type", ty);
          if (devs[i].seen) d.unum("last_seen_s", (millis() - devs[i].lastSeenMs) / 1000);
          else d.null("last_seen_s");
          d.unum("n", devs[i].nCur).closeObj();
        }
        d.closeArr();
      }
      diagCommit(d);
      sHttpCount = 0;
      sDiscTotal = 0;
    }

    if (sPortal) {
      if (sPc == PC_CONNECTING) {
        if (sConnected) {
          sPc = PC_OK;
          sPortalCloseAt = now + SBM_PORTAL_CLOSE_AFTER_OK_MS;
          if (!sPortalCloseAt) sPortalCloseAt = 1;
        } else if (now - sPcStart >= SBM_PORTAL_CONNECT_TIMEOUT_MS) {
          sPc = PC_FAILED;
          sAttemptActive = false;
          WiFi.disconnect(false, false);  // stop retrying so the AP channel stays put
          sLastAttempt = now;             // background retries resume after the backoff
          emitWifi("portal", "connect_failed");
        }
      }
      if (sPortalCloseAt && (int32_t)(now - sPortalCloseAt) >= 0) {
        portalClose("portal_closed_after_connect");
      } else if (sHasCreds && sPc != PC_CONNECTING && now - sPortalActivity >= SBM_PORTAL_IDLE_MS) {
        portalClose("portal_idle_timeout");
      }
    }
    // STA reconnect with backoff. While the portal is open, only when no phone
    // is attached to the setup AP (connection attempts hop channels and would
    // drop the phone) and no portal-initiated attempt is running.
    bool portalBusy = sPortal && (sPc == PC_CONNECTING || WiFi.softAPgetStationNum() > 0);
    if (sHasCreds && !sConnected && !portalBusy && !sScanRunning && now - sLastAttempt >= sBackoff) {
      WiFi.disconnect(false, false);
      staBegin();
      sBackoff = sBackoff * 2 > SBM_STA_RETRY_MAX_MS ? SBM_STA_RETRY_MAX_MS : sBackoff * 2;
    }

    if (sRebootAt && (int32_t)(now - sRebootAt) >= 0) {
      JLine("reboot").str("src", "ota").emit();
      diagFlush();
      Serial.flush();
      delay(100);
      ESP.restart();
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void netStart() {
  if (sStarted) return;
  sStarted = true;
  xTaskCreatePinnedToCore(netTask, "net", SBM_NET_TASK_STACK, nullptr, 1, nullptr, 1);
}
