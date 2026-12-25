#include "tc_gnss.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
namespace tc {
uint32_t crc24q(const uint8_t* d, size_t n) {
  uint32_t c = 0;
  while (n--) {
    c ^= uint32_t(*d++) << 16;
    for (int i = 0; i < 8; ++i) { c <<= 1; if (c & 0x1000000) c ^= 0x1864CFB; }
  }
  return c & 0xFFFFFF;
}
size_t nmeaCommand(char* out, size_t cap, const char* body) {
  uint8_t x = 0;
  for (const char* p = body; *p; ++p) x ^= uint8_t(*p);
  const int n = std::snprintf(out, cap, "$%s*%02X\r\n", body, x);
  return n > 0 && size_t(n) < cap ? size_t(n) : 0;
}

GnssBase::Event GnssBase::feed(uint8_t c) {
  if (mode_ == 0) {
    if (c == 0xD3) { mode_ = 1; n_ = 0; buf_[n_++] = c; }
    else if (c == '$') { mode_ = 2; n_ = 0; buf_[n_++] = c; }
    return NONE;
  }
  if (mode_ == 2) {
    if (c == '\r' || c == '\n') {
      mode_ = 0; buf_[n_] = 0;
      const char* star = std::strrchr(text(), '*');
      if (!star) return NONE;
      uint8_t x = 0;
      for (const char* p = text() + 1; p < star; ++p) x ^= uint8_t(*p);
      if (std::strtol(star + 1, nullptr, 16) != x) return NONE;
      parseText();
      return TEXT;
    }
    if (c < 32 || c > 126 || n_ > 250) { mode_ = 0; return c == 0xD3 ? feed(c) : NONE; }
    buf_[n_++] = c;
    return NONE;
  }
  buf_[n_++] = c;
  if (n_ == 2 && (c & 0xFC)) { mode_ = 0; ++rtcmBad; return NONE; }
  if (n_ < 3) return NONE;
  len_ = ((size_t(buf_[1] & 3) << 8) | buf_[2]) + 6;
  if (n_ < len_) return NONE;
  mode_ = 0;
  const uint32_t got = (uint32_t(buf_[len_ - 3]) << 16) | (uint32_t(buf_[len_ - 2]) << 8) | buf_[len_ - 1];
  if (crc24q(buf_, len_ - 3) != got) { ++rtcmBad; return NONE; }
  ++rtcmGood; parseRtcm();
  return RTCM;
}

static uint64_t bits(const uint8_t* d, int at, int n) {
  uint64_t v = 0;
  for (int i = at; i < at + n; ++i) v = (v << 1) | ((d[i >> 3] >> (7 - (i & 7))) & 1);
  return v;
}
void GnssBase::parseRtcm() {
  const uint8_t* p = buf_ + 3;
  if (len_ < 6 + 19) return;
  const int type = int(bits(p, 0, 12));
  if (type != 1005 && type != 1006) return;
  auto s38 = [&](int at) {
    int64_t v = int64_t(bits(p, at, 38));
    if (v & (int64_t(1) << 37)) v -= int64_t(1) << 38;
    return double(v) * 1e-4;
  };
  const Vec3 e{s38(34), s38(74), s38(114)};
  if (e.norm() < 6.2e6) return;  // all zero until the survey is finished
  base_ = e; haveBase_ = true;
}
void GnssBase::parseText() {
  const char* f[24]; int n = 0;
  static char tmp[256];
  std::strncpy(tmp, text(), sizeof tmp - 1); tmp[sizeof tmp - 1] = 0;
  if (char* s = std::strrchr(tmp, '*')) *s = 0;
  for (char* p = tmp; p && n < 24;) { f[n++] = p; p = std::strchr(p, ','); if (p) *p++ = 0; }
  if (n > 7 && std::strlen(f[0]) == 6 && !std::strcmp(f[0] + 3, "GGA")) {
    fixQuality = std::atoi(f[6]); satellites = std::atoi(f[7]);
  } else if (n > 11 && !std::strcmp(f[0], "$PQTMSVINSTATUS")) {
    surveyState = std::atoi(f[3]); surveySeconds = std::atoi(f[6]); surveyAccuracy = std::atof(f[11]);
  }
}
}  // namespace tc
