// The few MAVLink messages the tracker needs, without the full generated library.
#pragma once
#include <cstdint>
#include <cstddef>
namespace tc {

enum : uint32_t {
  MSG_HEARTBEAT = 0, MSG_GPS_RAW_INT = 24, MSG_GLOBAL_POSITION_INT = 33,
  MSG_COMMAND_LONG = 76, MSG_TIMESYNC = 111, MSG_GPS_RTCM_DATA = 233,
};

struct MavMessage {
  uint32_t id = 0; uint8_t sysid = 0, compid = 0, len = 0;
  uint8_t payload[255] = {};           // zero-filled past len, as MAVLink 2 requires
  template <class T> T get(size_t at) const;
};
template <> uint8_t  MavMessage::get(size_t) const;
template <> uint16_t MavMessage::get(size_t) const;
template <> int16_t  MavMessage::get(size_t) const;
template <> uint32_t MavMessage::get(size_t) const;
template <> int32_t  MavMessage::get(size_t) const;
template <> int64_t  MavMessage::get(size_t) const;

class MavParser {
 public:
  bool feed(uint8_t c);                // true when message() holds a new, checked message
  const MavMessage& message() const { return msg_; }
  uint32_t good = 0, badCrc = 0;
 private:
  bool finish();
  bool rescan();
  bool inStep_ = false;
  uint8_t buf_[300]; size_t n_ = 0, need_ = 0; MavMessage msg_;
};

// Writes MAVLink 2 frames. Every function returns the frame length.
class MavWriter {
 public:
  uint8_t sysid = 254, compid = 97;
  // Any message: payload p of len bytes, extra = the checksum seed of that message type.
  size_t frame(uint8_t* out, uint32_t id, const uint8_t* p, size_t len, uint8_t extra);
  size_t heartbeat(uint8_t* out);
  size_t timesync(uint8_t* out, int64_t tc1, int64_t ts1);
  size_t requestInterval(uint8_t* out, uint8_t target, uint32_t msgid, float hz);
  // One RTCM message becomes 1 to 4 frames. Calls emit(frame, length) for each. False if too long.
  template <class Emit> bool rtcm(const uint8_t* data, size_t len, Emit emit) {
    if (len > 720) return false;
    uint8_t out[300];
    const uint8_t s = rtcmSeq_++ & 31;
    if (len <= 180) { emit(out, rtcmFrame(out, uint8_t(s << 3), data, uint8_t(len))); return true; }
    // A short last fragment marks the end. If the message fills every fragment
    // and there is room, an empty one is added.
    for (uint8_t frag = 0; frag < 4; ++frag) {
      const size_t at = size_t(frag) * 180;
      if (at > len) break;
      const size_t m = len - at < 180 ? len - at : 180;
      emit(out, rtcmFrame(out, uint8_t(1 | (frag << 1) | (s << 3)), data + at, uint8_t(m)));
      if (m < 180) break;
    }
    return true;
  }
 private:
  size_t rtcmFrame(uint8_t* out, uint8_t flags, const uint8_t* d, uint8_t n);
  uint8_t seq_ = 0, rtcmSeq_ = 0;
};
}  // namespace tc
