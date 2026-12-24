#ifndef QUADRUPED_HARDWARE_INTERFACE__STS3250_PROTOCOL_HPP_
#define QUADRUPED_HARDWARE_INTERFACE__STS3250_PROTOCOL_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "quadruped_hardware_interface/four_bar_cpp.hpp"

namespace quadruped_hardware_interface
{
namespace sts3250
{

// Feetech STS/SMS 1 Mbps half-duplex TTL protocol constants
inline constexpr uint8_t kHeader0 = 0xFF;
inline constexpr uint8_t kHeader1 = 0xFF;
inline constexpr uint8_t kBroadcastId = 0xFE;

inline constexpr uint8_t kInstPing = 0x01;
inline constexpr uint8_t kInstRead = 0x02;
inline constexpr uint8_t kInstWrite = 0x03;
inline constexpr uint8_t kInstSyncRead = 0x82;
inline constexpr uint8_t kInstSyncWrite = 0x83;

// STS3250 RAM register addresses
inline constexpr uint8_t kRegTorqueEnable = 0x28;
inline constexpr uint8_t kRegGoalPositionL = 0x2A;      // 2 bytes little-endian (0..4095)
inline constexpr uint8_t kRegPresentPositionL = 0x38;   // 0x38..0x39 Pos, 0x3A..0x3B Vel,
                                                        // 0x3C..0x3D Load, 0x3E Volt, 0x3F Temp,
                                                        // 0x45..0x46 Current
inline constexpr uint8_t kGoalPositionLen = 2;
inline constexpr uint8_t kTelemetryCompactLen = 8;      // 0x38..0x3F
inline constexpr uint8_t kTelemetryFullLen = 15;        // 0x38..0x46 (includes current)

inline constexpr uint16_t kEncoderResolution = 4096;
inline constexpr uint16_t kMaxTicks = 4095;
inline constexpr uint16_t kCenterTick = 2048;
inline constexpr double kRadPerTick = (2.0 * kPi) / static_cast<double>(kEncoderResolution);
inline constexpr double kTicksPerRad = static_cast<double>(kEncoderResolution) / (2.0 * kPi);
inline constexpr double kStallTorqueNm = 4.90;          // STS3250 @ 12 V

/// Compute exact 1's-complement checksum over `[ID, Length, Instruction/Error, Params...]`.
inline uint8_t compute_checksum(const uint8_t * data, std::size_t length) noexcept
{
  uint32_t sum = 0;
  for (std::size_t i = 0; i < length; ++i) {
    sum += data[i];
  }
  return static_cast<uint8_t>((~sum) & 0xFFu);
}

/// Convert servo shaft angle in radians to 12-bit STS3250 raw ticks [0..4095].
/// `center_rad` is the servo angle corresponding to `zero_tick` (2048).
inline uint16_t rad_to_ticks(
  double rad,
  uint16_t zero_tick = kCenterTick,
  double center_rad = 0.0) noexcept
{
  if (!std::isfinite(rad)) {
    return std::min(zero_tick, kMaxTicks);
  }
  const double raw = static_cast<double>(zero_tick) + (rad - center_rad) * kTicksPerRad;
  const double clamped = std::clamp(raw, 0.0, static_cast<double>(kMaxTicks));
  return static_cast<uint16_t>(std::llround(clamped));
}

/// Convert 12-bit STS3250 raw ticks [0..4095] to servo shaft angle in radians.
inline double ticks_to_rad(
  uint16_t ticks,
  uint16_t zero_tick = kCenterTick,
  double center_rad = 0.0) noexcept
{
  const uint16_t clamped = std::min(ticks, kMaxTicks);
  return center_rad +
         (static_cast<double>(clamped) - static_cast<double>(zero_tick)) * kRadPerTick;
}

/// Build Feetech SYNC_WRITE (0x83) packet for 2-byte Goal Position (`0x2A`).
/// Frame format:
///   [0xFF, 0xFF, 0xFE, LEN, 0x83, 0x2A, 0x02, (id_i, pos_L, pos_H)..., CSUM]
/// where LEN = 3 * N + 4.
inline std::vector<uint8_t> build_sync_write_positions(
  const std::vector<uint8_t> & ids,
  const std::vector<uint16_t> & raw_ticks)
{
  if (ids.empty() || ids.size() != raw_ticks.size()) {
    throw std::invalid_argument("ids and raw_ticks must be non-empty and equal length");
  }
  const std::size_t n = ids.size();
  const std::size_t pkt_len = (static_cast<std::size_t>(kGoalPositionLen) + 1U) * n + 4U;
  if (pkt_len > 255U) {
    throw std::invalid_argument("SYNC_WRITE packet exceeds 255-byte protocol limit");
  }

  std::vector<uint8_t> frame;
  frame.reserve(pkt_len + 4U);
  frame.push_back(kHeader0);
  frame.push_back(kHeader1);
  frame.push_back(kBroadcastId);
  frame.push_back(static_cast<uint8_t>(pkt_len));
  frame.push_back(kInstSyncWrite);
  frame.push_back(kRegGoalPositionL);
  frame.push_back(kGoalPositionLen);

  for (std::size_t i = 0; i < n; ++i) {
    const uint16_t ticks = std::min(raw_ticks[i], kMaxTicks);
    frame.push_back(ids[i]);
    frame.push_back(static_cast<uint8_t>(ticks & 0xFFu));
    frame.push_back(static_cast<uint8_t>((ticks >> 8U) & 0xFFu));
  }

  const uint8_t csum = compute_checksum(frame.data() + 2, frame.size() - 2);
  frame.push_back(csum);
  return frame;
}

/// Build Feetech SYNC_WRITE (0x83) packet for 1-byte Torque Enable (`0x28`).
/// Frame format:
///   [0xFF, 0xFF, 0xFE, LEN, 0x83, 0x28, 0x01, (id_i, enable)..., CSUM]
/// where LEN = 2 * N + 4.
inline std::vector<uint8_t> build_sync_write_torque_enable(
  const std::vector<uint8_t> & ids,
  bool enable)
{
  if (ids.empty()) {
    throw std::invalid_argument("ids must be non-empty");
  }
  const std::size_t n = ids.size();
  const std::size_t pkt_len = 2U * n + 4U;
  if (pkt_len > 255U) {
    throw std::invalid_argument("SYNC_WRITE packet exceeds 255-byte protocol limit");
  }

  std::vector<uint8_t> frame;
  frame.reserve(pkt_len + 4U);
  frame.push_back(kHeader0);
  frame.push_back(kHeader1);
  frame.push_back(kBroadcastId);
  frame.push_back(static_cast<uint8_t>(pkt_len));
  frame.push_back(kInstSyncWrite);
  frame.push_back(kRegTorqueEnable);
  frame.push_back(0x01);

  const uint8_t val = enable ? 0x01 : 0x00;
  for (uint8_t id : ids) {
    frame.push_back(id);
    frame.push_back(val);
  }

  const uint8_t csum = compute_checksum(frame.data() + 2, frame.size() - 2);
  frame.push_back(csum);
  return frame;
}

/// Build Feetech SYNC_READ (0x82) packet for contiguous telemetry block starting at `start_addr`.
/// Frame format:
///   [0xFF, 0xFF, 0xFE, LEN, 0x82, start_addr, read_len, id_0, ..., id_{N-1}, CSUM]
/// where LEN = N + 4.
inline std::vector<uint8_t> build_sync_read_telemetry(
  const std::vector<uint8_t> & ids,
  uint8_t start_addr = kRegPresentPositionL,
  uint8_t read_len = kTelemetryFullLen)
{
  if (ids.empty()) {
    throw std::invalid_argument("ids must be non-empty");
  }
  const std::size_t pkt_len = ids.size() + 4U;
  if (pkt_len > 255U) {
    throw std::invalid_argument("SYNC_READ packet exceeds 255-byte protocol limit");
  }

  std::vector<uint8_t> frame;
  frame.reserve(pkt_len + 4U);
  frame.push_back(kHeader0);
  frame.push_back(kHeader1);
  frame.push_back(kBroadcastId);
  frame.push_back(static_cast<uint8_t>(pkt_len));
  frame.push_back(kInstSyncRead);
  frame.push_back(start_addr);
  frame.push_back(read_len);

  for (uint8_t id : ids) {
    frame.push_back(id);
  }

  const uint8_t csum = compute_checksum(frame.data() + 2, frame.size() - 2);
  frame.push_back(csum);
  return frame;
}

/// Parsed STS3250 status packet returned by a servo.
struct StatusPacket
{
  uint8_t id = 0;
  uint8_t error = 0;
  std::vector<uint8_t> params;
  bool valid = false;
};

/// Parse and validate a single Feetech status packet:
///   [0xFF, 0xFF, ID, LEN, ERR, P0, ..., P_{LEN-3}, CSUM]
inline StatusPacket parse_status_packet(const std::vector<uint8_t> & frame)
{
  StatusPacket pkt;
  if (frame.size() < 6U) {
    return pkt;
  }
  if (frame[0] != kHeader0 || frame[1] != kHeader1) {
    return pkt;
  }

  const uint8_t declared_len = frame[3];
  if (declared_len < 2U || frame.size() != static_cast<std::size_t>(declared_len) + 4U) {
    return pkt;
  }

  const uint8_t expected_csum = compute_checksum(frame.data() + 2, frame.size() - 3U);
  if (frame.back() != expected_csum) {
    return pkt;
  }

  pkt.id = frame[2];
  pkt.error = frame[4];
  const std::size_t param_count = static_cast<std::size_t>(declared_len) - 2U;
  pkt.params.assign(frame.begin() + 5, frame.begin() + 5 + static_cast<std::ptrdiff_t>(param_count));
  pkt.valid = true;
  return pkt;
}

/// Decoded physical telemetry sample from a single STS3250 status packet.
struct ServoTelemetrySample
{
  double position_rad = 0.0;
  double velocity_rads = 0.0;
  double torque_nm = 0.0;
  double voltage_v = 12.0;
  double temperature_c = 25.0;
  double current_a = 0.0;
  bool valid = false;
};

/// Decode STS3250 telemetry block starting at `0x38` (8-byte compact or 15-byte full).
inline ServoTelemetrySample decode_telemetry(
  const StatusPacket & pkt,
  uint16_t zero_tick = kCenterTick,
  double center_rad = 0.0) noexcept
{
  ServoTelemetrySample out;
  if (!pkt.valid || pkt.params.size() < kTelemetryCompactLen) {
    return out;
  }

  const uint16_t pos_ticks = static_cast<uint16_t>(
    static_cast<uint16_t>(pkt.params[0]) |
    (static_cast<uint16_t>(pkt.params[1]) << 8U));
  out.position_rad = ticks_to_rad(pos_ticks, zero_tick, center_rad);

  const uint16_t spd_raw = static_cast<uint16_t>(
    static_cast<uint16_t>(pkt.params[2]) |
    (static_cast<uint16_t>(pkt.params[3]) << 8U));
  const int spd_mag = static_cast<int>(spd_raw & 0x7FFFu);
  const double spd_sign = (spd_raw & 0x8000u) ? -1.0 : 1.0;
  out.velocity_rads = spd_sign * static_cast<double>(spd_mag) * kRadPerTick;

  const uint16_t load_raw = static_cast<uint16_t>(
    static_cast<uint16_t>(pkt.params[4]) |
    (static_cast<uint16_t>(pkt.params[5]) << 8U));
  const int load_mag = static_cast<int>(load_raw & 0x03FFu);
  const double load_sign = (load_raw & 0x0400u) ? -1.0 : 1.0;
  // STS load is in 0.1% of max duty (0..1000) -> approximate torque fraction of stall
  out.torque_nm = load_sign * (static_cast<double>(load_mag) / 1000.0) * kStallTorqueNm;

  out.voltage_v = static_cast<double>(pkt.params[6]) * 0.1;
  out.temperature_c = static_cast<double>(pkt.params[7]);

  if (pkt.params.size() >= kTelemetryFullLen) {
    const uint16_t cur_raw = static_cast<uint16_t>(
      static_cast<uint16_t>(pkt.params[13]) |
      (static_cast<uint16_t>(pkt.params[14]) << 8U));
    out.current_a = static_cast<double>(cur_raw) * 0.0065;  // 6.5 mA / bit
  }

  out.valid = true;
  return out;
}

}  // namespace sts3250
}  // namespace quadruped_hardware_interface

#endif  // QUADRUPED_HARDWARE_INTERFACE__STS3250_PROTOCOL_HPP_
