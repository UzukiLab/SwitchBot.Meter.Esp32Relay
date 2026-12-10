// sbmeter firmware - advertisement parsing and SwitchBot decoding
//
// ============================================================================
// SwitchBot protocol facts - verification status (checked 2026-11-10)
// Sources:
//  [A] OpenWonderLabs/SwitchBotAPI-BLE, devicetypes/meter.md (GitHub, master)
//  [P] Danielhiversen/pySwitchbot (now sblibs/pySwitchbot), master:
//      switchbot/adv_parser.py, adv_parsers/meter.py, adv_parsers/_sensor_th.py,
//      devices/device.py, devices/meter_pro.py
//
// CONFIRMED from sources:
//  - Service data UUIDs 0xFD3D and 0x0D00 carry SwitchBot status [P
//    SERVICE_DATA_ORDER]. Byte0 bit6..0 = device type, bit7 = encrypted/
//    reserved [A, P isEncrypted]. Byte1 = status (meter: group bits 0..3) [A].
//    Byte2 bit6..0 = battery % [A, P].
//  - Meter (WoSensorTH) type 'T' (0x54) normal / 't' (0x74) add-mode [A, P].
//    Service data bytes 3..5 (Meter): b3 bit7..6 temp alert, bit5..4 humidity
//    alert, bit3..0 temp decimal; b4 bit7 sign (1=positive), bit6..0 integer
//    degC; b5 bit7 display unit (1=F), bit6..0 humidity % [A].
//  - Meter Plus 'i'/'I', Indoor/Outdoor Thermo-Hygrometer 'w'/'W' (W3400010),
//    Meter Pro '4'/0x14, Meter Pro CO2 '5'/0x15 [P SUPPORTED_TYPES].
//  - Manufacturer data, company id 0x0969 (Woan): payload after company id:
//    bytes 0..5 = device MAC, byte 8 bit3..0 temp decimal, byte 9 bit7 sign /
//    bit6..0 integer degC, byte 10 bit7 unit F / bit6..0 humidity; bytes
//    13..14 CO2 ppm big-endian (Meter Pro CO2 only) [A "Manufacturer Data",
//    P process_wosensorth / process_wosensorth_c]. pySwitchbot prefers mfg
//    data and falls back to service data bytes 3..5; battery always from
//    service data byte 2 [P].
//  - Outdoor meter W3400010 ('w'): readings are ONLY in manufacturer data
//    (service data is just 3 bytes: type, status, battery) [A "Other" section
//    (community provided) + P uses the same process_wosensorth].
//  - Old broadcast format / "SwitchBot mode": mfg company id 0x0059 (Nordic)
//    + service UUID cba20d00-... in scan response, name "WoSensorTH" [A].
//  - GATT: service cba20d00-224d-11e6-9fb8-0002a5d5c51b, write characteristic
//    cba20002-..., notify characteristic cba20003-... [A, P _sb_uuid
//    (tx=002 written, rx=003 notified)]. ([A] has a typo "88cba20d00...".)
//  - Request = 0x57, then command byte; response byte0 = status
//    (0x01 OK, 0x02 error, 0x03 busy, 0x05 unsupported, 0x07 encrypted ...) [A].
//  - 0x57 0x02 = Get Device Basic Info, no payload; Meter response payload:
//    battery, fw version (0x0A = initial), service_data[0], service_data[1]
//    [A]; "5702" used as basic-info key for all devices [P device.py].
//  - 0x57 0x0F = extend command; Meter sub-commands documented [A]:
//    0x14 read hardware version (read-only), 0x31 read display mode & value
//    (read-only; same 3-byte temp/hum layout), 0x30 SET temperature unit
//    (WRITE - never sent by this firmware).
//
// UNCONFIRMED / assumptions:
//  - The exact type byte of "SwitchBot MeterTH S1" (assumed to be the
//    original Meter 'T', product FCC id METERTH, but not verified). All
//    meter-family types are parsed, and unknown types get "guess_*" values
//    decoded with the meter layout, always with raw hex.
//  - Exact framing of extend sub-commands: [A] lists 0x14/0x31 under 0x0F
//    with empty payload; this firmware sends "57 0F 14" and "57 0F 31".
//    Not confirmed on the MeterTH S1 / outdoor meter firmware.
//  - Whether 0x0F 0x14 / 0x31 are supported by the outdoor meter ('w').
//  - Manufacturer-data bytes 6,7,11,12 meaning (not documented; raw only).
//  - Meter Pro time/datetime "get" commands (570f690506, 570f6901 in [P])
//    are Meter-Pro specific and are NOT sent automatically.
// ============================================================================
#include "adv.h"
#include <stdio.h>
#include <string.h>

const char* SB_SERVICE_UUID = "cba20d00-224d-11e6-9fb8-0002a5d5c51b";
const char* SB_WRITE_CHR_UUID = "cba20002-224d-11e6-9fb8-0002a5d5c51b";
const char* SB_NOTIFY_CHR_UUID = "cba20003-224d-11e6-9fb8-0002a5d5c51b";

static const uint16_t SB_COMPANY_WOAN = 0x0969;

static void fmtUuid(const uint8_t* p, uint8_t n, char* out) {
  // AD structures carry UUIDs little-endian
  if (n == 2) {
    snprintf(out, 37, "%02x%02x", p[1], p[0]);
  } else if (n == 4) {
    snprintf(out, 37, "%02x%02x%02x%02x", p[3], p[2], p[1], p[0]);
  } else if (n == 16) {
    char* o = out;
    for (int i = 15; i >= 0; i--) {
      o += sprintf(o, "%02x", p[i]);
      if (i == 12 || i == 10 || i == 8 || i == 6) *o++ = '-';
    }
    *o = 0;
  } else {
    strcpy(out, "?");
  }
}

void advParse(const AdvRecord& r, ParsedAdv& o) {
  memset(&o, 0, sizeof(o));
  size_t i = 0;
  while (i < r.len) {
    uint8_t l = r.data[i];
    if (l == 0) break;  // padding
    if (i + 1 + l > r.len) {
      o.malformed = true;
      break;
    }
    uint8_t type = r.data[i + 1];
    const uint8_t* d = &r.data[i + 2];
    uint8_t dn = l - 1;
    switch (type) {
      case 0x01:
        if (dn >= 1) { o.hasFlags = true; o.flags = d[0]; }
        break;
      case 0x08:
      case 0x09:
        if (!o.hasName || type == 0x09) { o.hasName = true; o.name = {d, dn}; }
        break;
      case 0x0A:
        if (dn >= 1) { o.hasTx = true; o.txPower = (int8_t)d[0]; }
        break;
      case 0xFF:
        if (o.mfgCount < ADV_MAX_MFG) o.mfg[o.mfgCount++] = {d, dn};
        break;
      case 0x16:
      case 0x20:
      case 0x21: {
        uint8_t ul = type == 0x16 ? 2 : (type == 0x20 ? 4 : 16);
        if (dn >= ul && o.svcDataCount < ADV_MAX_SVCDATA) {
          SvcData& s = o.svcData[o.svcDataCount++];
          fmtUuid(d, ul, s.uuid);
          s.d = {d + ul, (uint8_t)(dn - ul)};
        }
        break;
      }
      case 0x02: case 0x03: case 0x04: case 0x05: case 0x06: case 0x07: {
        uint8_t ul = (type <= 0x03) ? 2 : (type <= 0x05 ? 4 : 16);
        for (uint8_t k = 0; k + ul <= dn && o.uuidCount < ADV_MAX_UUIDS; k += ul) {
          fmtUuid(d + k, ul, o.uuids[o.uuidCount++]);
        }
        break;
      }
      default:
        break;
    }
    i += 1 + l;
  }
}

const AdvField* sbServiceData(const ParsedAdv& p) {
  for (uint8_t i = 0; i < p.svcDataCount; i++)
    if (!strcmp(p.svcData[i].uuid, "fd3d")) return &p.svcData[i].d;
  for (uint8_t i = 0; i < p.svcDataCount; i++)
    if (!strcmp(p.svcData[i].uuid, "0d00")) return &p.svcData[i].d;
  return nullptr;
}

bool sbMfgData(const ParsedAdv& p, AdvField& out) {
  for (uint8_t i = 0; i < p.mfgCount; i++) {
    const AdvField& m = p.mfg[i];
    if (m.n >= 2 && (uint16_t)(m.p[0] | (m.p[1] << 8)) == SB_COMPANY_WOAN) {
      out = {m.p + 2, (uint8_t)(m.n - 2)};
      return true;
    }
  }
  return false;
}

bool sbIsSwitchBot(const ParsedAdv& p) {
  AdvField m;
  if (sbMfgData(p, m)) return true;
  if (sbServiceData(p)) return true;
  for (uint8_t i = 0; i < p.uuidCount; i++)
    if (!strcmp(p.uuids[i], SB_SERVICE_UUID)) return true;
  return false;
}

bool advQuickIsSwitchBot(const uint8_t* data, uint8_t len) {
  // cba20d00-224d-11e6-9fb8-0002a5d5c51b, little-endian as in AD structures
  static const uint8_t SB_UUID128_LE[16] = {0x1b, 0xc5, 0xd5, 0xa5, 0x02, 0x00, 0xb8, 0x9f,
                                            0xe6, 0x11, 0x4d, 0x22, 0x00, 0x0d, 0xa2, 0xcb};
  size_t i = 0;
  while (i < len) {
    uint8_t l = data[i];
    if (l == 0 || i + 1 + l > len) break;
    uint8_t type = data[i + 1];
    const uint8_t* d = &data[i + 2];
    uint8_t dn = l - 1;
    if (type == 0xFF && dn >= 2 && (uint16_t)(d[0] | (d[1] << 8)) == SB_COMPANY_WOAN) return true;
    if (type == 0x16 && dn >= 2 && ((d[0] == 0x3d && d[1] == 0xfd) || (d[0] == 0x00 && d[1] == 0x0d))) return true;
    if (type == 0x06 || type == 0x07) {
      for (uint8_t k = 0; k + 16 <= dn; k += 16)
        if (!memcmp(d + k, SB_UUID128_LE, 16)) return true;
    }
    i += 1 + l;
  }
  return false;
}

int sbModelByte(const ParsedAdv& p) {
  const AdvField* s = sbServiceData(p);
  if (s && s->n >= 1) return s->p[0] & 0x7F;
  return -1;
}

const char* sbModelName(int b) {
  switch (b) {
    case 'T': return "Meter (WoSensorTH)";
    case 't': return "Meter (WoSensorTH, add mode)";
    case 'i': case 'I': return "Meter Plus";
    case 'w': case 'W': return "Indoor/Outdoor Thermo-Hygrometer (WoIOSensorTH)";
    case '4': case 0x14: return "Meter Pro";
    case '5': case 0x15: return "Meter Pro CO2";
    case 'H': return "Bot";
    case 'c': case 'C': return "Curtain";
    case 'd': case 'D': return "Contact Sensor";
    case 's': case 'S': return "Motion Sensor";
    case 'v': return "Hub 2";
    case 'L': case 'l': return "Hub";
    case 'P': case 'p': return "Hub Plus";
    case 'M': case 'm': return "Hub Mini";
    case -1: return "unknown (no service data)";
    default: return "unknown";
  }
}

bool sbIsMeterFamily(int b) {
  switch (b) {
    case 'T': case 't': case 'i': case 'I': case 'w': case 'W':
    case '4': case 0x14: case '5': case 0x15:
      return true;
    default:
      return false;
  }
}

static void decodeTH(const uint8_t* b, float& t, uint8_t& h, bool& f) {
  float sign = (b[1] & 0x80) ? 1.0f : -1.0f;
  t = sign * ((float)(b[1] & 0x7F) + (float)(b[0] & 0x0F) / 10.0f);
  h = b[2] & 0x7F;
  f = (b[2] & 0x80) != 0;
}

void sbDecode(const ParsedAdv& p, SbDecoded& d) {
  memset(&d, 0, sizeof(d));
  d.model = sbModelByte(p);
  const AdvField* s = sbServiceData(p);
  AdvField m;
  bool hasM = sbMfgData(p, m);
  bool meter = sbIsMeterFamily(d.model);
  bool unknown = !meter && !strncmp(sbModelName(d.model), "unknown", 7);

  if (s && s->n >= 1) d.encrypted = (s->p[0] & 0x80) != 0;
  if (s && s->n >= 2) { d.hasStatus = true; d.status = s->p[1]; }
  if (hasM && m.n >= 6) {
    d.hasMfgMac = true;
    memcpy(d.mfgMac, m.p, 6);
  }
  if (!meter && !unknown) return;  // other SwitchBot products: raw only
  d.guessed = unknown;

  if (s && s->n >= 3) { d.hasBattery = true; d.battery = s->p[2] & 0x7F; }
  if (s && s->n >= 6) {
    d.hasSvcTemp = true;
    decodeTH(s->p + 3, d.svcTempC, d.svcHumidity, d.svcUnitF);
    d.hasAlerts = true;
    d.tempAlert = (s->p[3] >> 6) & 3;
    d.humAlert = (s->p[3] >> 4) & 3;
  }
  if (hasM && m.n >= 11) {
    d.hasMfgTemp = true;
    decodeTH(m.p + 8, d.mfgTempC, d.mfgHumidity, d.mfgUnitF);
  }
  if (hasM && m.n >= 15 && (d.model == '5' || d.model == 0x15)) {
    uint16_t c = (uint16_t)((m.p[13] << 8) | m.p[14]);
    if (c <= 9999) { d.hasCo2 = true; d.co2 = c; }
  }
  // pySwitchbot order: manufacturer data first, then service data
  if (d.hasMfgTemp && !(d.mfgTempC == 0.0f && d.mfgHumidity == 0)) {
    d.hasTemp = true; d.tempC = d.mfgTempC; d.humidity = d.mfgHumidity;
    d.unitF = d.mfgUnitF; d.tempSrc = "mfg";
  } else if (d.hasSvcTemp && !(d.svcTempC == 0.0f && d.svcHumidity == 0)) {
    d.hasTemp = true; d.tempC = d.svcTempC; d.humidity = d.svcHumidity;
    d.unitF = d.svcUnitF; d.tempSrc = "svc";
  }
}

// Known NON-meter SwitchBot type bytes: every non-meter key of pySwitchbot
// SUPPORTED_TYPES (single-byte keys) plus the [A] device-type table
// (Bot H, WoButton B, Hub L/l, Hub Plus P/p, Fan F/f, Hub Mini M/m).
static const uint8_t SB_NON_METER_TYPES[] = {
    0x64, 0x44, 0x48, 0x73, 0x53, 0x72, 0x52, 0x7b, 0x5b, 0x63, 0x43, 0x76, 0x56,
    0x67, 0x47, 0x6a, 0x4a, 0x75, 0x55, 0x71, 0x51, 0x6e, 0x4e, 0x65, 0x45, 0x23,
    0x03, 0x6f, 0x4f, 0x24, 0x04, 0x78, 0x58, 0x26, 0x06, 0x79, 0x59, 0x3c, 0x1c,
    0x3b, 0x1b, 0x62, 0x42, 0x27, 0x07, 0x2c, 0x0c, 0x25, 0x05, 0x7e, 0x5e, 0x2e,
    0x0f, 0x7a, 0x5a, 0x33, 0x13, 0x7d, 0x5d, 0x28, 0x08, 0x2a, 0x0a, 0x2b, 0x0b,
    0x37, 0x17, 0x38, 0x18, 0x2d, 0x0d, 0x3e, 0x1e, 0x3d, 0x1d, 0x3f, 0x1f,
    0x4c, 0x6c, 0x50, 0x70, 0x46, 0x66, 0x4d, 0x6d};
// Newer products identified by a 4-byte model id at the end of the service
// data (pySwitchbot _find_model_from_service_data_suffix): 0x00/0x01 + these
// 3 bytes (Hub 3, locks, lights, vacuums, fans, climate panel, thermostat,
// presence sensor, art frame, keypads, weather station ...). All non-meter.
static const uint8_t SB_SUFFIX_IDS[][3] = {
    {0x10, 0xb9, 0x40}, {0x10, 0xa5, 0xb8}, {0x10, 0xd0, 0xb0}, {0x11, 0x22, 0xb8},
    {0x10, 0xd0, 0xb1}, {0x10, 0xd0, 0xb3}, {0x10, 0xd0, 0xb4}, {0x11, 0xbe, 0xf8},
    {0x11, 0xbb, 0x10}, {0x11, 0xb3, 0x40}, {0x10, 0xd0, 0xb7}, {0x10, 0xd0, 0xb5},
    {0x10, 0xd0, 0xb6}, {0x10, 0xfb, 0xa8}, {0x10, 0xf3, 0xd8}, {0x11, 0x36, 0x40},
    {0x10, 0xe0, 0x50}, {0x10, 0xcc, 0xc8}, {0x11, 0x3e, 0x10}, {0x11, 0x03, 0x78},
    {0x11, 0x51, 0x98}, {0x11, 0x69, 0x09}, {0x11, 0x69, 0x08}, {0x10, 0xff, 0x90},
    {0x11, 0x9f, 0xb8}, {0x11, 0x07, 0x60}, {0x10, 0x53, 0xb0}};

static bool suffixMatch(const uint8_t* q) {
  if (q[0] != 0x00 && q[0] != 0x01) return false;
  for (const auto& id : SB_SUFFIX_IDS)
    if (q[1] == id[0] && q[2] == id[1] && q[3] == id[2]) return true;
  return false;
}

SbClass sbClassify(const ParsedAdv& p, char* buf, size_t bufLen) {
  // same order as pySwitchbot: type byte, then mfg length, then suffix id
  int model = sbModelByte(p);
  if (sbIsMeterFamily(model)) {
    snprintf(buf, bufLen, "meter type 0x%02x", model);
    return SB_CLASS_METER;
  }
  if (model >= 0) {
    for (uint8_t t : SB_NON_METER_TYPES) {
      if (t == model) {
        snprintf(buf, bufLen, "non-meter type 0x%02x", model);
        return SB_CLASS_OTHER;
      }
    }
  }
  AdvField m;
  if (model < 0 && sbMfgData(p, m) && m.n == 6) {
    snprintf(buf, bufLen, "humidifier (mfg len 6)");
    return SB_CLASS_OTHER;
  }
  const AdvField* s = sbServiceData(p);
  if (s && s->n > 5 && (suffixMatch(s->p + s->n - 4) || suffixMatch(s->p + s->n - 5))) {
    snprintf(buf, bufLen, "non-meter model id");
    return SB_CLASS_OTHER;
  }
  if (model >= 0) snprintf(buf, bufLen, "unknown type 0x%02x", model);
  else snprintf(buf, bufLen, "unknown (no svc data)");
  return SB_CLASS_UNKNOWN;
}

static uint32_t fnv(uint32_t h, const uint8_t* p, size_t n) {
  for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 16777619u; }
  return h;
}

uint32_t sbSignature(const ParsedAdv& p, const SbDecoded& d) {
  uint32_t h = 2166136261u;
  if (d.hasTemp || d.hasBattery) {
    int16_t t10 = (int16_t)(d.tempC * 10.0f + (d.tempC >= 0 ? 0.5f : -0.5f));
    uint8_t v[10] = {(uint8_t)d.model, d.battery, (uint8_t)(t10 & 0xFF), (uint8_t)(t10 >> 8),
                     d.humidity, (uint8_t)d.unitF, d.tempAlert, d.humAlert,
                     (uint8_t)(d.co2 & 0xFF), (uint8_t)(d.co2 >> 8)};
    h = fnv(h, v, sizeof(v));
    h = fnv(h, &d.status, 1);
    return h;
  }
  const AdvField* s = sbServiceData(p);
  if (s) h = fnv(h, s->p, s->n);
  AdvField m;
  if (sbMfgData(p, m)) h = fnv(h, m.p, m.n);
  return h;
}
