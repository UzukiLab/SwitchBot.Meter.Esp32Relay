// sbmeter firmware - Wi-Fi STA, setup portal, HTTP API, mDNS, NTP, OTA
// Contract: ../SPEC_WIFI.md. Runs in its own FreeRTOS task so HTTP requests
// (record download, OTA upload) never block BLE aggregation in the loop task.
#pragma once
#include "out.h"

void netInit();      // setup(): load credentials / token from NVS (no radio yet)
void netStart();     // start Wi-Fi + network task (called after the boot sequence)
bool netRadioOn();   // Wi-Fi started (selects coexistence scan parameters)

// serial commands (called from the loop task)
void netCmdStatus();  // `wifi`
void netCmdSetup();   // `wifi setup`
void netCmdForget();  // `wifi forget`
void netCmdToken();   // `token`
void netCmdScan();    // `wifi scan`
bool netConnecting(); // STA connection attempt in progress (BLE scan duty is lowered)
void netAddStatus(JLine& j);  // wifi fields for `status`
