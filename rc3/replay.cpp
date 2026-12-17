// Standalone companion to replay_ulog.py. No ROS, sockets or flight commands.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <optional>
#include <string_view>

#include "height_guard.hpp"

using clover_core::HeightGuard;
using clover_core::Px4Odometry;

struct Row
{
  int64_t published_us;
  Px4Odometry odom;

  HeightGuard::Time now() const
  {
    // Recorded PX4 publication time is the replay clock, not a measured ROS delay.
    const auto ns = published_us * 1000;
    return {HeightGuard::Clock::time_point(
        std::chrono::duration_cast<HeightGuard::Clock::duration>(std::chrono::nanoseconds(ns))), ns};
  }

  void feed(HeightGuard & guard, bool local) const
  {
    if (local) {
      // PX4 LOCAL_POSITION_NED.time_boot_ms truncates the publication timestamp.
      guard.local(now(), published_us / 1000 * 1000000, odom.z);
    } else {
      guard.odometry(now(), odom.time_usec * 1000, odom);
    }
  }
};

int main()
{
  std::optional<Row> previous;
  HeightGuard readiness;
  int count = 0;
  Row row{};
  unsigned counter;
  while (std::cin >> row.published_us) {
    auto & sample = row.odom;
    if (!(std::cin >> sample.time_usec >> sample.z >> sample.vz >> sample.variance >> counter) ||
      counter > 255 || row.published_us <= 0 || !sample.time_usec ||
      (previous && sample.time_usec <= previous->odom.time_usec))
    {
      return 2;
    }
    sample.reset_counter = static_cast<uint8_t>(counter);
    row.feed(readiness, true);
    row.feed(readiness, false);
    const auto reason = readiness.problem(row.now(), true);
    if (!reason || std::string_view(reason) != "missing or stale primary range") {
      std::cerr << "Incomplete evidence accepted or wrong readiness reason\n";
      return 3;
    }
    if (previous) {
      // Probe each adjacent pair independently as if navigation were active.
      // This separates the EV event, the two Z resets and normal motion. A
      // latched fault on an earlier pair must not hide a later regression.
      HeightGuard position, odometry, idle;
      position.begin();
      odometry.begin();
      for (const Row * point : {&*previous, &row}) {
        point->feed(position, true);
        point->feed(odometry, false);
        point->feed(idle, false);
      }
      if (idle.faulted()) {
        std::cerr << "A passive observer latched an active navigation failure\n";
        return 4;
      }
      std::cout << count << '\t' << position.faulted() << '\t';
      if (odometry.faulted()) {
        std::cout << odometry.problem(row.now(), false);
      } else {
        std::cout << "continuous";
      }
      std::cout << '\n';
    }
    previous = row;
    ++count;
  }
  return std::cin.eof() && count >= 2 ? 0 : 5;
}
