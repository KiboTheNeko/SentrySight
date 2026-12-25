// Splits the LG290P stream into NMEA text and RTCM 3 corrections.
#pragma once
#include "tc_geo.h"
namespace tc {
class GnssBase {
 public:
  enum Event { NONE, RTCM, TEXT };
  Event feed(uint8_t c);
  const uint8_t* rtcm() const { return buf_; }      // valid right after RTCM
  size_t rtcmLen() const { return len_; }
  const char* text() const { return reinterpret_cast<const char*>(buf_); }
  // The surveyed antenna point from message 1005/1006. The drone's RTK position is
  // relative to exactly this point, so it is the right origin for the tracker.
  bool haveBase() const { return haveBase_; }
  Vec3 baseEcef() const { return base_; }
  int fixQuality = 0, satellites = 0;               // from GGA
  int surveyState = 0, surveySeconds = 0;           // from PQTMSVINSTATUS: 1 running, 2 done
  double surveyAccuracy = 0;
  uint32_t rtcmGood = 0, rtcmBad = 0;
 private:
  void parseText(); void parseRtcm();
  uint8_t buf_[1100]; size_t n_ = 0, len_ = 0; int mode_ = 0;
  bool haveBase_ = false; Vec3 base_;
};
uint32_t crc24q(const uint8_t* d, size_t n);
size_t nmeaCommand(char* out, size_t cap, const char* body);  // adds $, checksum and CR LF
}  // namespace tc
