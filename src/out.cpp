#include "out.h"
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

static SemaphoreHandle_t s_mutex = nullptr;
#define SBM_MAX_SINKS 4
static LineSink s_sinks[SBM_MAX_SINKS];
static uint8_t s_sinkCount = 0;

void outInit() {
  if (!s_mutex) s_mutex = xSemaphoreCreateMutex();
}

bool outAddSink(LineSink sink) {
  if (s_sinkCount >= SBM_MAX_SINKS) return false;
  s_sinks[s_sinkCount++] = sink;
  return true;
}

void outEmitLine(const char* line, size_t len) {
  if (s_mutex) xSemaphoreTake(s_mutex, portMAX_DELAY);
  Serial.write((const uint8_t*)line, len);
  Serial.write('\n');
  for (uint8_t i = 0; i < s_sinkCount; i++) s_sinks[i](line, len);
  if (s_mutex) xSemaphoreGive(s_mutex);
}

static const char HEXD[] = "0123456789abcdef";

JLine::JLine(const char* type) : n_(0), overflow_(false), depth_(0) {
  strncpy(type_, type ? type : "json", sizeof(type_) - 1);
  type_[sizeof(type_) - 1] = 0;
  putc_('{');
  first_[0] = true;
  if (type) str("t", type);
}

size_t JLine::remaining() const { return n_ >= SBM_MAX_LINE ? 0 : SBM_MAX_LINE - n_; }

void JLine::putc_(char c) {
  // keep room for closing brackets
  if (n_ + 1 + depth_ + 2 > SBM_MAX_LINE) {
    overflow_ = true;
    return;
  }
  buf_[n_++] = c;
}

void JLine::puts_(const char* s) {
  while (*s) putc_(*s++);
}

void JLine::putEsc(const char* s, size_t n) {
  putc_('"');
  for (size_t i = 0; i < n; i++) {
    uint8_t c = (uint8_t)s[i];
    if (c == '"') { putc_('\\'); putc_('"'); }
    else if (c == '\\') { putc_('\\'); putc_('\\'); }
    else if (c == '\n') { putc_('\\'); putc_('n'); }
    else if (c == '\r') { putc_('\\'); putc_('r'); }
    else if (c == '\t') { putc_('\\'); putc_('t'); }
    else if (c < 0x20 || c >= 0x7f) {
      puts_("\\u00");
      putc_(HEXD[c >> 4]);
      putc_(HEXD[c & 15]);
    } else putc_((char)c);
  }
  putc_('"');
}

void JLine::comma() {
  if (!first_[depth_]) putc_(',');
  first_[depth_] = false;
}

void JLine::key(const char* k) {
  comma();
  if (k) {
    putEsc(k, strlen(k));
    putc_(':');
  }
}

JLine& JLine::str(const char* k, const char* v) {
  key(k);
  if (!v) puts_("null");
  else putEsc(v, strlen(v));
  return *this;
}

JLine& JLine::strn(const char* k, const char* v, size_t n) {
  key(k);
  putEsc(v, n);
  return *this;
}

JLine& JLine::num(const char* k, long v) {
  char t[24];
  snprintf(t, sizeof(t), "%ld", v);
  key(k);
  puts_(t);
  return *this;
}

JLine& JLine::unum(const char* k, unsigned long v) {
  char t[24];
  snprintf(t, sizeof(t), "%lu", v);
  key(k);
  puts_(t);
  return *this;
}

JLine& JLine::flt(const char* k, float v, int dec) {
  char t[32];
  if (isnan(v) || isinf(v)) {
    key(k);
    puts_("null");
    return *this;
  }
  snprintf(t, sizeof(t), "%.*f", dec, (double)v);
  key(k);
  puts_(t);
  return *this;
}

JLine& JLine::boolean(const char* k, bool v) {
  key(k);
  puts_(v ? "true" : "false");
  return *this;
}

JLine& JLine::null(const char* k) {
  key(k);
  puts_("null");
  return *this;
}

JLine& JLine::hex(const char* k, const uint8_t* d, size_t n) {
  key(k);
  putc_('"');
  for (size_t i = 0; i < n; i++) {
    putc_(HEXD[d[i] >> 4]);
    putc_(HEXD[d[i] & 15]);
  }
  putc_('"');
  return *this;
}

JLine& JLine::ascii(const char* k, const uint8_t* d, size_t n) {
  key(k);
  putc_('"');
  for (size_t i = 0; i < n; i++) {
    uint8_t c = d[i];
    if (c < 0x20 || c >= 0x7f) c = '.';
    if (c == '"' || c == '\\') putc_('\\');
    putc_((char)c);
  }
  putc_('"');
  return *this;
}

JLine& JLine::hexByte(const char* k, uint8_t b) {
  char t[8];
  snprintf(t, sizeof(t), "0x%02x", b);
  return str(k, t);
}

JLine& JLine::openObj(const char* k) {
  key(k);
  putc_('{');
  if (depth_ < 7) depth_++;
  first_[depth_] = true;
  return *this;
}

JLine& JLine::closeObj() {
  if (depth_ > 0) depth_--;
  if (n_ < SBM_MAX_LINE + 6) buf_[n_++] = '}';
  return *this;
}

JLine& JLine::openArr(const char* k) {
  key(k);
  putc_('[');
  if (depth_ < 7) depth_++;
  first_[depth_] = true;
  return *this;
}

JLine& JLine::closeArr() {
  if (depth_ > 0) depth_--;
  if (n_ < SBM_MAX_LINE + 6) buf_[n_++] = ']';
  return *this;
}

void JLine::emit() {
  if (overflow_) {
    // Never emit a broken line: report the overflow instead.
    char t[160];
    int l = snprintf(t, sizeof(t), "{\"t\":\"err\",\"msg\":\"line_overflow\",\"type\":\"%s\"}", type_);
    outEmitLine(t, (size_t)l);
    return;
  }
  buf_[n_++] = '}';
  buf_[n_] = 0;
  outEmitLine(buf_, n_);
}

const char* JLine::finish(size_t* len) {
  if (overflow_) {
    if (len) *len = 0;
    return nullptr;
  }
  buf_[n_++] = '}';
  buf_[n_] = 0;
  if (len) *len = n_;
  return buf_;
}

void emitErr(const char* msg, const char* detail) {
  JLine j("err");
  j.str("msg", msg);
  if (detail) j.str("detail", detail);
  j.emit();
}
