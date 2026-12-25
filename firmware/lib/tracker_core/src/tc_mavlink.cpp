#include "tc_mavlink.h"
#include <cstring>
namespace tc {
// Little-endian copies. The Teensy and every PC this runs on are little-endian.
#define GETTER(T) template <> T MavMessage::get<T>(size_t at) const { T v; std::memcpy(&v, payload + at, sizeof v); return v; }
GETTER(uint8_t) GETTER(uint16_t) GETTER(int16_t) GETTER(uint32_t) GETTER(int32_t) GETTER(int64_t)
#undef GETTER

static uint16_t crcAdd(uint16_t crc, uint8_t b) {
  uint8_t t = b ^ uint8_t(crc & 0xFF);
  t ^= uint8_t(t << 4);
  return uint16_t((crc >> 8) ^ (uint16_t(t) << 8) ^ (uint16_t(t) << 3) ^ (t >> 4));
}

static bool crcExtra(uint32_t id, uint8_t& e) {
  switch (id) {
    case MSG_HEARTBEAT: e = 50; return true;
    case MSG_GPS_RAW_INT: e = 24; return true;
    case MSG_GLOBAL_POSITION_INT: e = 104; return true;
    case MSG_COMMAND_LONG: e = 152; return true;
    case MSG_TIMESYNC: e = 34; return true;
    case MSG_GPS_RTCM_DATA: e = 35; return true;
  }
  return false;
}

bool MavParser::feed(uint8_t c) {
  if (n_ == 0) {
    if (c == 0xFD || c == 0xFE) { buf_[n_++] = c; need_ = 0; }
    else inStep_ = false;
    return false;
  }
  buf_[n_++] = c;
  if (n_ == 2) need_ = buf_[0] == 0xFD ? size_t(c) + 12 : size_t(c) + 8;
  if (n_ == 3 && buf_[0] == 0xFD) {
    if (c > 1) return rescan();            // no such flag, so this was not a real start
    if (c & 1) need_ += 13;                // signed frame
  }
  if (need_ == 0 || n_ < need_) return false;
  if (finish()) { n_ = 0; return true; }
  if (n_ == 0) return false;
  inStep_ = false;
  return rescan();
}

bool MavParser::rescan() {
  // Bad frame: the start byte may have been data. Look for a real start inside what we have.
  const size_t total = n_;
  uint8_t copy[300];
  std::memcpy(copy, buf_, total);
  n_ = 0;
  bool got = false;
  for (size_t i = 1; i < total; ++i)
    if (copy[i] == 0xFD || copy[i] == 0xFE) {
      for (size_t k = i; k < total; ++k) got |= feed(copy[k]);
      break;
    }
  return got;
}

bool MavParser::finish() {
  const bool v2 = buf_[0] == 0xFD;
  const size_t head = v2 ? 10 : 6, len = buf_[1];
  const uint32_t id = v2 ? (buf_[7] | (uint32_t(buf_[8]) << 8) | (uint32_t(buf_[9]) << 16)) : buf_[5];
  uint8_t extra;
  if (!crcExtra(id, extra)) {
    // Not a message we use, so it cannot be checked. Right after a good frame it is surely a real
    // one: skip it. Otherwise it may be noise that hides a real frame, so look inside.
    if (inStep_) n_ = 0;
    return false;
  }
  uint16_t crc = 0xFFFF;
  for (size_t i = 1; i < head + len; ++i) crc = crcAdd(crc, buf_[i]);
  crc = crcAdd(crc, extra);
  if (crc != (buf_[head + len] | (uint16_t(buf_[head + len + 1]) << 8))) { ++badCrc; return false; }
  msg_.id = id; msg_.len = uint8_t(len);
  msg_.sysid = v2 ? buf_[5] : buf_[3]; msg_.compid = v2 ? buf_[6] : buf_[4];
  std::memset(msg_.payload, 0, sizeof msg_.payload);
  std::memcpy(msg_.payload, buf_ + head, len);
  ++good; inStep_ = true;
  return true;
}

size_t MavWriter::frame(uint8_t* o, uint32_t id, const uint8_t* p, size_t len, uint8_t extra) {
  while (len > 1 && p[len - 1] == 0) --len;  // MAVLink 2 drops trailing zeros
  o[0] = 0xFD; o[1] = uint8_t(len); o[2] = 0; o[3] = 0; o[4] = seq_++; o[5] = sysid; o[6] = compid;
  o[7] = uint8_t(id); o[8] = uint8_t(id >> 8); o[9] = uint8_t(id >> 16);
  std::memcpy(o + 10, p, len);
  uint16_t crc = 0xFFFF;
  for (size_t i = 1; i < 10 + len; ++i) crc = crcAdd(crc, o[i]);
  crc = crcAdd(crc, extra);
  o[10 + len] = uint8_t(crc); o[11 + len] = uint8_t(crc >> 8);
  return 12 + len;
}

size_t MavWriter::heartbeat(uint8_t* o) {
  // custom_mode, type 5 = antenna tracker, autopilot 8 = none, base_mode, status 4 = active, version
  const uint8_t p[9] = {0, 0, 0, 0, 5, 8, 0, 4, 3};
  return frame(o, MSG_HEARTBEAT, p, 9, 50);
}
size_t MavWriter::timesync(uint8_t* o, int64_t tc1, int64_t ts1) {
  uint8_t p[16]; std::memcpy(p, &tc1, 8); std::memcpy(p + 8, &ts1, 8);
  return frame(o, MSG_TIMESYNC, p, 16, 34);
}
size_t MavWriter::requestInterval(uint8_t* o, uint8_t target, uint32_t msgid, float hz) {
  uint8_t p[33] = {};
  const float a = float(msgid), b = 1e6f / hz; const uint16_t cmd = 511;  // MAV_CMD_SET_MESSAGE_INTERVAL
  std::memcpy(p, &a, 4); std::memcpy(p + 4, &b, 4); std::memcpy(p + 28, &cmd, 2);
  p[30] = target; p[31] = 1; p[32] = 0;
  return frame(o, MSG_COMMAND_LONG, p, 33, 152);
}
size_t MavWriter::rtcmFrame(uint8_t* o, uint8_t flags, const uint8_t* d, uint8_t n) {
  uint8_t p[182] = {}; p[0] = flags; p[1] = n; std::memcpy(p + 2, d, n);
  return frame(o, MSG_GPS_RTCM_DATA, p, 182, 35);
}
}  // namespace tc
