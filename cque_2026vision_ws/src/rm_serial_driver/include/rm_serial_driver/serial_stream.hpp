// Copyright (c) 2026
// Licensed under the Apache-2.0 License.
#ifndef RM_SERIAL_DRIVER__SERIAL_STREAM_HPP_
#define RM_SERIAL_DRIVER__SERIAL_STREAM_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rm_serial_driver/crc.hpp"
#include "rm_serial_driver/packet.hpp"

namespace rm_serial_driver
{
struct SerialReceiveStats
{
  uint64_t received_bytes = 0;
  uint64_t valid_frames = 0;
  uint64_t crc_errors = 0;
  uint64_t invalid_float_frames = 0;
  uint64_t discarded_bytes = 0;
};

// USB/UART reads are byte-stream fragments, not frame boundaries.
class FeedbackStreamParser
{
public:
  bool push(uint8_t byte, ReceivePacket & packet)
  {
    ++stats_.received_bytes;
    if (used_ == 0 && byte != 0x5A) {
      ++stats_.discarded_bytes;
      return false;
    }
    buffer_[used_++] = byte;
    if (used_ < buffer_.size()) {
      return false;
    }

    if (crc16::Verify_CRC16_Check_Sum(buffer_.data(), buffer_.size())) {
      ReceivePacket candidate;
      std::memcpy(&candidate, buffer_.data(), sizeof(candidate));
      if (std::isfinite(candidate.bullet_speed) && std::isfinite(candidate.gimbal_yaw) &&
        std::isfinite(candidate.gimbal_pitch))
      {
        packet = candidate;
        used_ = 0;
        ++stats_.valid_frames;
        return true;
      }
      ++stats_.invalid_float_frames;
    } else {
      ++stats_.crc_errors;
      last_bad_frame_ = buffer_;
    }

    // Retain a possible header inside this rejected candidate. Discarding the
    // entire candidate would lose the start of the next valid feedback frame.
    size_t next = 1;
    while (next < used_ && buffer_[next] != 0x5A) {
      ++next;
    }
    std::move(buffer_.begin() + next, buffer_.begin() + used_, buffer_.begin());
    used_ -= next;
    stats_.discarded_bytes += next;
    return false;
  }

  void reset()
  {
    stats_.discarded_bytes += used_;
    used_ = 0;
  }

  const SerialReceiveStats & stats() const {return stats_;}

  std::string lastBadFrameHex() const
  {
    std::ostringstream text;
    text << std::hex << std::setfill('0');
    for (size_t i = 0; i < last_bad_frame_.size(); ++i) {
      if (i) {text << ' ';}
      text << std::setw(2) << static_cast<unsigned int>(last_bad_frame_[i]);
    }
    return text.str();
  }

private:
  std::array<uint8_t, sizeof(ReceivePacket)> buffer_{};
  std::array<uint8_t, sizeof(ReceivePacket)> last_bad_frame_{};
  size_t used_ = 0;
  SerialReceiveStats stats_;
};

// The underlying SerialPort::send uses write_some and can return a short count.
// A zero/invalid count is a port error; never spin forever or claim success.
template<typename Sender>
void sendPacketFully(const std::vector<uint8_t> & packet, Sender sender)
{
  size_t offset = 0;
  while (offset < packet.size()) {
    const std::vector<uint8_t> remaining(packet.begin() + offset, packet.end());
    const size_t written = sender(remaining);
    if (written == 0 || written > remaining.size()) {
      throw std::runtime_error("Serial write made no progress or returned an invalid length");
    }
    offset += written;
  }
}
}  // namespace rm_serial_driver
#endif  // RM_SERIAL_DRIVER__SERIAL_STREAM_HPP_
