// sbmeter firmware - persistent diagnostic event log (v0.4.3)
//
// Compact JSON lines {"t":"diag","boot":"..","up":N,"ts":N,"ev":"..",...}
// buffered in RAM and appended to LittleFS at most once per minute
// (boot entries immediately). Two rotating files /diag.log + /diag.old of
// <= 4 KB each (= ~8 KB, oldest dropped), one flash block each.
#pragma once
#include <stddef.h>

#include "out.h"

// Starts an entry: JLine with t/boot/up/ts/ev filled in. Add fields, then
// pass it to diagCommit(). Callable from the loop and net tasks (not ISRs or
// the WiFi event task).
#define DIAG_BEGIN(j, ev) JLine j("diag"); diagHeader(j, ev)
void diagHeader(JLine& j, const char* ev);
void diagCommit(JLine& j, bool flushNow = false);

void diagInit();   // after storeInit(): logs the boot entry (reset reason) and flushes
void diagTick();   // loop task: periodic flush (<= 1 write/min)
void diagFlush();
void diagClear();
// Calls sink(line, len) for the newest `n` lines (oldest first). Returns count.
typedef void (*DiagSink)(const char* line, size_t len, void* ctx);
int diagRead(int n, DiagSink sink, void* ctx);
const char* resetReasonName(int r);
