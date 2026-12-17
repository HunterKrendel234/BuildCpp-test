#pragma once

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>

namespace clover_core
{

struct Px4Odometry
{
  uint64_t time_usec;
  double z;   // ENU, m
  double vz;  // ENU, m/s
  uint8_t reset_counter;  // Aggregate for attitude, velocity and position. No delta_z.
  double variance;  // PX4 pose_covariance[11] in m^2
};

struct Px4Range
{
  uint32_t time_boot_ms;
  double range;  // m, quantized on both MAVLink hops
};

namespace px4_wire
{

// mavros_msgs/Mavlink on /uasN/mavlink_source. The router has checked framing
// and CRC. Its payload64 contains exactly ceil(len / 8) little-endian words.
// Validate the envelope before accessing any fixed-offset field below.
template<class Msg>
bool valid(const Msg & msg, uint8_t sysid, uint8_t compid, uint32_t id, unsigned min, unsigned max)
{
  // In the RC3 single-FCU launch the first endpoint is the serial FCU.
  // Reject GCS traffic even if it carries the same system and component IDs.
  return msg.msgid == id && msg.header.frame_id == "ep:1000" && msg.magic == Msg::MAVLINK_V20 &&
         msg.framing_status == Msg::FRAMING_OK && msg.sysid == sysid && msg.compid == compid &&
         sysid != 0 && compid != 0 && msg.len >= min && msg.len <= max &&
         msg.payload64.size() == (msg.len + 7u) / 8u;
}

template<typename T, class Msg>
T field(const Msg & msg, std::size_t offset)
{
  static_assert(std::endian::native == std::endian::little);
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  T value;
  const auto * bytes = reinterpret_cast<const unsigned char *>(&msg.payload64[0]);
  std::memcpy(&value, bytes + offset, sizeof(value));
  return value;
}

}  // namespace px4_wire

// MAVLink common ODOMETRY. Require the estimator_type extension to distinguish
// PX4's own estimator from visual odometry loopback (MAV_ODOM_LP).
template<class Msg>
std::optional<Px4Odometry> decode_px4_odometry(
  const Msg & msg, uint8_t sysid = 1, uint8_t compid = 1)
{
  using px4_wire::field;
  if (!px4_wire::valid(msg, sysid, compid, 331, 232, 233) ||
    field<uint8_t>(msg, 228) != 1 ||   // MAV_FRAME_LOCAL_NED
    field<uint8_t>(msg, 229) != 12 ||  // MAV_FRAME_BODY_FRD
    field<uint8_t>(msg, 231) != 8 ||   // MAV_ESTIMATOR_TYPE_AUTOPILOT
    (msg.len == 233 && field<uint8_t>(msg, 232) > 100))  // includes -1 (failed)
  {
    return std::nullopt;
  }

  const auto stamp = field<uint64_t>(msg, 0);
  const double down = field<float>(msg, 16);
  const double w = field<float>(msg, 20), x = field<float>(msg, 24);
  const double y = field<float>(msg, 28), z = field<float>(msg, 32);
  const double norm2 = w * w + x * x + y * y + z * z;
  if (!stamp || !std::isfinite(down) || !std::isfinite(norm2) ||
    std::abs(norm2 - 1.0) > std::sqrt(std::numeric_limits<float>::epsilon()))
  {
    return std::nullopt;
  }

  // PX4 v1.13.3 streams/ODOMETRY.hpp rotates NED velocity into body FRD.
  // Project the whole vector onto Down with row 3 of R(q), then convert to Up.
  const double vx = field<float>(msg, 36), vy = field<float>(msg, 40);
  const double vz = field<float>(msg, 44);
  const double vd = (2 * (x * z - w * y) * vx + 2 * (y * z + w * x) * vy +
    (w * w - x * x - y * y + z * z) * vz) / norm2;
  if (!std::isfinite(vd)) {
    return std::nullopt;
  }
  const double variance = field<float>(msg, 60 + 11 * sizeof(float));
  // MAVLink marks the entire pose covariance unknown with NaN at index 0.
  if (!std::isfinite(field<float>(msg, 60)) || !std::isfinite(variance) || variance <= 0) {
    return std::nullopt;
  }
  return Px4Odometry{stamp, -down, -vd, field<uint8_t>(msg, 230), variance};
}

// MAVROS 2.16 maps Range.INFRARED to MAV_DISTANCE_SENSOR_LASER. PX4 reports
// the uORB instance index in id, which is 0 for this single downward sensor.
// Reception confirms a stream from the FCU. EKF2 fusion is not encoded here.
template<class Msg>
std::optional<Px4Range> decode_px4_range(
  const Msg & msg, uint8_t sysid = 1, uint8_t compid = 1)
{
  using px4_wire::field;
  // MAVLink 2 can truncate trailing zero bytes, including zero covariance.
  if (!px4_wire::valid(msg, sysid, compid, 132, 13, 39) ||
    field<uint8_t>(msg, 10) != 0 || field<uint8_t>(msg, 11) != 0 ||
    field<uint8_t>(msg, 12) != 25)  // MAV_SENSOR_ROTATION_PITCH_270
  {
    return std::nullopt;
  }
  const auto stamp = field<uint32_t>(msg, 0);
  const auto min_cm = field<uint16_t>(msg, 4), max_cm = field<uint16_t>(msg, 6);
  const auto cm = field<uint16_t>(msg, 8);
  const auto quality = msg.len == 39 ? field<uint8_t>(msg, 38) : 0;
  if (!stamp || min_cm >= max_cm || cm < min_cm || cm > max_cm ||
    cm < 5 || cm > 400 || quality == 1 || quality > 100)
  {
    return std::nullopt;
  }
  return Px4Range{stamp, cm / 100.0};
}

}  // namespace clover_core
