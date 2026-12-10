// sbmeter firmware - advertisement parsing and SwitchBot decoding
#pragma once
#include <stdint.h>
#include <stddef.h>

#define ADV_MAX_PAYLOAD 64  // legacy adv (31) + scan response (31)

// A copy of one advertisement report (adv data + scan response appended),
// small enough to be passed through a FreeRTOS queue.
struct AdvRecord {
  char addr[18];      // "aa:bb:cc:dd:ee:ff"
  uint8_t addrType;   // BLE_ADDR_PUBLIC(0) / BLE_ADDR_RANDOM(1) ...
  int8_t rssi;
  int8_t bestRssi;    // best RSSI seen for this address during a scan
  uint8_t advType;    // HCI adv type (0=ADV_IND, 2=SCAN_IND, 3=NONCONN, ...)
  uint8_t len;
  uint8_t advLen;     // bytes of `data` that came from the primary advertisement
  bool truncated;
  uint8_t data[ADV_MAX_PAYLOAD];
};

struct AdvField {
  const uint8_t* p;
  uint8_t n;
};

struct SvcData {
  char uuid[37];
  AdvField d;
};

#define ADV_MAX_MFG 3
#define ADV_MAX_SVCDATA 6
#define ADV_MAX_UUIDS 8

struct ParsedAdv {
  bool hasName;
  AdvField name;
  bool hasFlags;
  uint8_t flags;
  bool hasTx;
  int8_t txPower;
  uint8_t mfgCount;
  AdvField mfg[ADV_MAX_MFG];  // includes 2-byte company id (LE)
  uint8_t svcDataCount;
  SvcData svcData[ADV_MAX_SVCDATA];
  uint8_t uuidCount;
  char uuids[ADV_MAX_UUIDS][37];
  bool malformed;
};

void advParse(const AdvRecord& r, ParsedAdv& out);

// SwitchBot detection per SPEC
bool sbIsSwitchBot(const ParsedAdv& p);
// Cheap pre-filter on the raw payload (no ParsedAdv, little stack), safe to
// call from the NimBLE host task. Superset of sbIsSwitchBot(): it never
// rejects an advertisement that sbIsSwitchBot() would accept.
bool advQuickIsSwitchBot(const uint8_t* data, uint8_t len);

// Returns the SwitchBot service data (FD3D preferred, then 0D00) or nullptr
const AdvField* sbServiceData(const ParsedAdv& p);
// Returns SwitchBot manufacturer data payload AFTER the company id (0x0969)
bool sbMfgData(const ParsedAdv& p, AdvField& out);

// device type byte (svc data byte0 bit6..0), -1 if unknown
int sbModelByte(const ParsedAdv& p);
const char* sbModelName(int modelByte);
bool sbIsMeterFamily(int modelByte);

// Decoded values. "valid" flags tell which fields are populated.
struct SbDecoded {
  int model;  // -1 unknown
  bool encrypted;
  bool hasBattery; uint8_t battery;
  bool hasStatus; uint8_t status;   // svc byte1 (raw)
  bool hasTemp; float tempC; uint8_t humidity; bool unitF; const char* tempSrc;
  bool hasSvcTemp; float svcTempC; uint8_t svcHumidity; bool svcUnitF;
  bool hasMfgTemp; float mfgTempC; uint8_t mfgHumidity; bool mfgUnitF;
  bool hasAlerts; uint8_t tempAlert; uint8_t humAlert;
  bool hasCo2; uint16_t co2;
  bool hasMfgMac; uint8_t mfgMac[6];
  bool guessed;  // values decoded from an unknown type using meter layout
};

void sbDecode(const ParsedAdv& p, SbDecoded& d);

// signature used for watch throttling (changes when decoded values change)
uint32_t sbSignature(const ParsedAdv& p, const SbDecoded& d);

// Classification used to gate the automatic boot-time gatt step
enum SbClass { SB_CLASS_METER = 0, SB_CLASS_UNKNOWN = 1, SB_CLASS_OTHER = 2 };
// label: short description (static string or written into buf, >= 24 bytes)
SbClass sbClassify(const ParsedAdv& p, char* buf, size_t bufLen);

extern const char* SB_SERVICE_UUID;
extern const char* SB_WRITE_CHR_UUID;
extern const char* SB_NOTIFY_CHR_UUID;
