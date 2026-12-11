// sbmeter firmware - build-wide configuration
#pragma once

#define SBM_FW_VERSION "sbmeter-fw 0.4.6"

#define SBM_SERIAL_BAUD 115200

// Max JSON line length emitted on serial (SPEC: keep under ~1500 chars)
#define SBM_MAX_LINE 1500

// Scan parameters (milliseconds).
//
// Without Wi-Fi (boot scan + boot GATT run before Wi-Fi is started, exactly
// as in v0.3.0): window == interval -> 100% duty cycle, the most aggressive
// setting for a distant meter with a weak signal.
#define SBM_SCAN_INTERVAL_MS 100
#define SBM_SCAN_WINDOW_MS 100
//
// With Wi-Fi on (v0.4.0, after netStart()): classic ESP32 has ONE 2.4 GHz
// radio; Wi-Fi and BLE share it through the software coexistence
// time-slicer (CONFIG_ESP32_WIFI_SW_COEXIST_ENABLE=y in core 2.0.17).
//  - A 100% BLE scan duty starves Wi-Fi (commonly reported: dropped
//    associations / very slow TCP), so the window must be < interval.
//  - The meters advertise every few seconds and we count ALL received
//    advertisements (n), so every percent of scan duty matters for the
//    weakest meter (around -95..-100 dBm): keep the duty as high as is safe.
//  - Wi-Fi traffic here is tiny (an HTTP poll every few minutes, NTP, mDNS)
//    and Wi-Fi stays in modem sleep between DTIM beacons, so Wi-Fi needs
//    short, regular gaps rather than a large share.
// Chosen: 120 ms window every 160 ms = 75% duty, a 40 ms radio gap at a
// 160 ms period (both multiples of the 0.625 ms BLE unit: 192 / 256). Beacon
// reception and TCP bursts fit in the gaps and the coexistence arbiter can
// still preempt BLE for Wi-Fi when needed. Expect n to drop by roughly 25%
// (plus a little more during HTTP transfers / OTA) compared with v0.3.0.
// The `scanwin <interval_ms> <window_ms>` serial command overrides this at
// run time (not persisted) so the trade-off can be tuned on the real setup.
//
// Wi-Fi modem sleep: kept ON (WIFI_PS_MIN_MODEM, the Arduino default). With
// BT enabled, ESP-IDF 4.4 refuses WIFI_PS_NONE ("Should enable WiFi modem
// sleep when both WiFi and Bluetooth are enabled", libcoexist/libpp), and
// the sleep periods are exactly what frees the radio for BLE scanning.
#define SBM_SCAN_INTERVAL_WIFI_MS 160
#define SBM_SCAN_WINDOW_WIFI_MS 120
// v0.4.1: during a STA connection attempt (auth / association / 4-way
// handshake / DHCP, at most SBM_STA_ATTEMPT_WINDOW_MS) the BLE duty drops to
// 20% so the handshake frames are not lost to the coexistence arbiter. With
// retries every 15 s .. 5 min this costs little BLE airtime overall.
#define SBM_SCAN_WINDOW_WIFI_CONNECT_MS 32
#define SBM_STA_ATTEMPT_WINDOW_MS 15000UL

// watch (only used when `raw on`): per-device re-emit interval when values
// did not change
#define SBM_WATCH_MIN_INTERVAL_MS 10000

// scan mode for watch: 0 = passive, 1 = active, 2 = auto
// auto = passive, plus an active burst of SBM_AUTO_ACTIVE_BURST_S seconds
// every SBM_AUTO_ACTIVE_PERIOD_S seconds (and one during the boot scan), so
// fields that only appear in scan responses get refreshed.
#define SBM_SCANMODE_PASSIVE 0
#define SBM_SCANMODE_ACTIVE 1
#define SBM_SCANMODE_AUTO 2
#define SBM_DEFAULT_SCANMODE SBM_SCANMODE_AUTO
#define SBM_AUTO_ACTIVE_PERIOD_S 3600
#define SBM_AUTO_ACTIVE_BURST_S 30

// watch aggregation: one `sb_agg` line per device per interval, interval
// boundaries are multiples of the interval in uptime seconds.
#define SBM_AGG_INTERVAL_DEFAULT_S 600
#define SBM_AGG_INTERVAL_MIN_S 10
#define SBM_AGG_INTERVAL_MAX_S 3600
#define SBM_AGG_MAX_DEVICES 8

// gatt: connect timeout (seconds), how long to collect notifications
#define SBM_CONNECT_TIMEOUT_S 10
#define SBM_NOTIFY_COLLECT_MS 5000
#define SBM_SBCMD_RESP_WAIT_MS 2500

// boot sequence: automatic gatt only for SwitchBot devices that are
// meter-family or unknown type, with best boot-scan RSSI >= threshold,
// and at most the N strongest (do not touch other people's devices nearby).
// Manual `gatt` / `sbcmd` are not restricted.
#define SBM_BOOT_GATT_MIN_RSSI (-65)
#define SBM_BOOT_MAX_GATT 2

// ---------------------------------------------------------------------------
// Phase 2 (v0.4.0): Wi-Fi, HTTP API, record ring. Contract: ../SPEC_WIFI.md
#define SBM_HOSTNAME "sbmeter"
#define SBM_AP_SSID "sbmeter-setup"
#define SBM_AP_PASS "sbmeter-setup"  // fixed, documented in README (SPEC_WIFI)
#define SBM_NTP1 "ntp.nict.jp"
#define SBM_NTP2 "pool.ntp.org"
#define SBM_TZ "JST-9"               // display only; rec.ts is UTC
#define SBM_PORTAL_IDLE_MS (15UL * 60UL * 1000UL)  // close portal after 15 min idle (if creds exist)
#define SBM_PORTAL_CLOSE_AFTER_OK_MS 10000UL     // AP stops 10 s after a successful connect
#define SBM_PORTAL_CONNECT_TIMEOUT_MS 30000UL
#define SBM_BOOT_BUTTON_PIN 0                    // GPIO0 = BOOT button (strapping pin, read only after boot)
#define SBM_BOOT_BUTTON_HOLD_MS 5000UL
#define SBM_STA_RETRY_MIN_MS 15000UL             // reconnect backoff 15 s .. 5 min
#define SBM_STA_RETRY_MAX_MS 300000UL
#define SBM_RECORDS_LIMIT_DEFAULT 500
#define SBM_RECORDS_LIMIT_MAX 1000
#define SBM_NET_TASK_STACK 12288
// v0.4.5: allowlist seed, written to NVS only on the first boot without an
// "allow" key (afterwards managed with `devices allow|deny <mac>`).
// Put your own meter MAC addresses in src/user_config.h (not committed; copy
// src/user_config.example.h). Without it the allowlist starts empty and
// meters are added at run time with `devices allow <mac>`.
#if __has_include("user_config.h")
#include "user_config.h"
#endif
#ifndef SBM_ALLOWLIST_SEED
#define SBM_ALLOWLIST_SEED ""
#endif
