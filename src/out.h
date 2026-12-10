// sbmeter firmware - JSON-lines output
//
// Every emitted line is one complete, valid JSON object terminated by '\n'.
// Strings are escaped; all non-ASCII / control bytes are written as \u00XX,
// so the output is pure ASCII.
//
// Output path: JLine::emit() -> outEmitLine() -> Serial + registered sinks.
// Phase 2 (Wi-Fi upload) should register a sink via outAddSink(); the sink
// must be non-blocking (copy into its own queue) because emit may be called
// from the NimBLE host task (notification callbacks).
#pragma once
#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>
#include <string>
#include "config.h"

typedef void (*LineSink)(const char* line, size_t len);

void outInit();
bool outAddSink(LineSink sink);
void outEmitLine(const char* line, size_t len);

class JLine {
 public:
  // type == nullptr: plain JSON object without the "t" member (HTTP bodies)
  explicit JLine(const char* type);
  // object members (key != nullptr) or array elements (key == nullptr)
  JLine& str(const char* key, const char* v);
  JLine& str(const char* key, const std::string& v) { return strn(key, v.data(), v.size()); }
  JLine& strn(const char* key, const char* v, size_t n);
  JLine& num(const char* key, long v);
  JLine& unum(const char* key, unsigned long v);
  JLine& flt(const char* key, float v, int decimals = 1);
  JLine& boolean(const char* key, bool v);
  JLine& null(const char* key);
  JLine& hex(const char* key, const uint8_t* d, size_t n);
  // printable ASCII rendering of bytes (non-printables -> '.')
  JLine& ascii(const char* key, const uint8_t* d, size_t n);
  JLine& hexByte(const char* key, uint8_t b);  // "0x54"
  JLine& openObj(const char* key = nullptr);
  JLine& closeObj();
  JLine& openArr(const char* key);
  JLine& closeArr();
  size_t length() const { return n_; }
  size_t remaining() const;
  void emit();
  // Closes the object and returns it (NUL-terminated) without emitting;
  // nullptr on overflow. Call at most once, instead of emit().
  const char* finish(size_t* len);

 private:
  void comma();
  void key(const char* k);
  void putc_(char c);
  void puts_(const char* s);
  void putEsc(const char* s, size_t n);
  char buf_[SBM_MAX_LINE + 8];
  size_t n_;
  bool overflow_;
  char type_[24];
  uint8_t depth_;
  bool first_[8];
};

// convenience
void emitErr(const char* msg, const char* detail = nullptr);
