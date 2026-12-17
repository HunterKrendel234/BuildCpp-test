#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include "height_guard.hpp"

namespace clover_core
{
namespace
{
using namespace std::chrono_literals;
using G = HeightGuard;

G::Time time_at(int ms)
{
  const auto elapsed = 30s + std::chrono::milliseconds(ms);
  return {G::Clock::time_point{} + elapsed, std::chrono::nanoseconds(elapsed).count()};
}

Px4Odometry odom(int ms, double z = .08, uint8_t count = 0, double vz = 0, double variance = .0025)
{
  return {static_cast<uint64_t>(10000 + ms) * 1000, z, vz, count, variance};
}

void sample(G & g, int ms, double z = .08, double r = .08, uint8_t count = 0,
  double variance = .0025, bool echo = true)
{
  const auto t = time_at(ms);
  g.local(t, t.ros, z);
  g.range(t, t.ros, r);
  if (echo) g.echo(t, t.ros, {static_cast<uint32_t>(10000 + ms), r});
  g.odometry(t, t.ros, odom(ms, z, count, 0, variance));
}

G ready()
{
  G g;
  for (int i = 0; i <= 2000; i += 100) sample(g, i);
  EXPECT_EQ(g.problem(time_at(2000), true), nullptr);
  return g;
}

TEST(HeightGuard, GroundNeedsContinuousEvidenceOnAllClocks)
{
  G g;
  for (int i = 0; i < 2000; i += 100) sample(g, i);
  EXPECT_NE(g.problem(time_at(1999), true), nullptr);
  sample(g, 2000);
  EXPECT_EQ(g.problem(time_at(2000), true), nullptr);
  EXPECT_NE(g.problem(time_at(2351), true), nullptr);
  EXPECT_NE(g.problem({time_at(2400).tick, time_at(2000).ros}, true), nullptr);
  EXPECT_NE(g.problem({time_at(2000).tick, time_at(1999).ros}, true), nullptr);
  sample(g, 2500);
  EXPECT_NE(g.problem(time_at(2500), true), nullptr);
  for (int i = 2600; i <= 4500; i += 100) sample(g, i);
  EXPECT_EQ(g.problem(time_at(4500), true), nullptr);
}

TEST(HeightGuard, RejectsNearOnlyBarometerUncertaintyAndMissingFcuEvidence)
{
  for (int variant = 0; variant < 5; ++variant) {
    G g;
    for (int i = 0; i <= 3000; i += 100) {
      sample(g, i, variant == 1 ? 3.47236 : .08,
        variant == 0 ? .03 : .08, 0, variant == 2 ? .08 : .0025, variant != 3);
      if (variant == 4 && i % 500 == 0) g.invalidate("near");
    }
    EXPECT_NE(g.problem(time_at(3000), true), nullptr) << variant;
  }
}

TEST(HeightGuard, InvalidateDuringWaitEvenWhenTheFeedReturnsBeforeCommit)
{
  auto g = ready();
  const auto revision = g.revision();
  sample(g, 2100, .08, .08, 1);
  EXPECT_NE(revision, g.revision());
  EXPECT_NE(g.problem(time_at(2100), true), nullptr);
  for (int i = 2200; i <= 4300; i += 100) sample(g, i, .08, .08, 1);
  EXPECT_EQ(g.problem(time_at(4300), true), nullptr);
}

TEST(HeightGuard, EitherSignAndCounterRolloverLatchUntilConnectedDisarm)
{
  for (const auto delta : {4.582596, -4.582596, .969161, .0}) {
    G g;
    sample(g, 100, 4.645487, .08, 255);
    ASSERT_EQ(g.problem(time_at(100), false), nullptr);
    g.begin();
    const auto t = time_at(200);
    g.odometry(t, t.ros, odom(200, 4.645487 - delta, 0));
    ASSERT_TRUE(g.faulted());
    g.end();
    g.state(true, true, false, false);
    g.state(false, false, true, true);
    for (int i = 300; i <= 3000; i += 100) sample(g, i);
    EXPECT_NE(g.problem(time_at(3000), false), nullptr);
    g.state(false, true, false, false);
    EXPECT_NE(g.problem(time_at(3000), true), nullptr);
    for (int i = 3100; i <= 5200; i += 100) sample(g, i);
    EXPECT_EQ(g.problem(time_at(5200), true), nullptr);
  }
}

TEST(HeightGuard, NormalMotionIsDistinctFromDiscontinuity)
{
  G g;
  for (int ms = 100; ms <= 2000; ms += 100) {
    const auto t = time_at(ms);
    const double z = .08 + ms * .001;
    g.range(t, t.ros, z);
    g.echo(t, t.ros, {static_cast<uint32_t>(10000 + ms), z});
    g.odometry(t, t.ros, odom(ms, z, 0, 1.0));
    g.local(t, t.ros, z);
    ASSERT_EQ(g.problem(t, false), nullptr);
    g.begin();
  }
  g.odometry(time_at(2100), time_at(2100).ros, odom(2100, .08, 0, 1.0));
  EXPECT_TRUE(g.faulted());
}

TEST(HeightGuard, DoesNotRecoverInFlightFromHiddenGapsInvalidOrReplayedSamples)
{
  for (int variant = 0; variant < 8; ++variant) {
    auto g = ready();
    g.begin();
    const auto t = time_at(2100);
    switch (variant) {
      case 0: g.range(t, t.ros, NAN); break;
      case 1: g.local(t, t.ros, 4.645); break;
      case 2: g.echo(t, t.ros, {12000, .08}); break;
      case 3: g.odometry(t, t.ros, odom(2000)); break;
      case 4: g.range(t, t.ros + 1, .08); break;
      case 5: g.invalidate("near"); break;
      case 6: sample(g, 2400); break;
      case 7: g.state(true, false, true, false); break;
    }
    EXPECT_TRUE(g.faulted()) << variant;
    sample(g, variant == 6 ? 2500 : 2200);
    EXPECT_TRUE(g.faulted()) << variant;
    EXPECT_NE(g.problem(time_at(2500), false), nullptr);
  }
}

TEST(HeightGuard, MovingOutOfTheGroundWindowDoesNotInvalidateAnArmedTfWait)
{
  auto g = ready();
  const auto revision = g.revision();
  const auto session = g.start_revision();
  g.begin();
  sample(g, 2100, .13, .13);
  EXPECT_EQ(g.problem(time_at(2100), false), nullptr);
  EXPECT_NE(g.problem(time_at(2100), true), nullptr);
  EXPECT_EQ(revision, g.revision());
  EXPECT_NE(session, g.start_revision());
}

TEST(HeightGuard, AsynchronousFlightStreamsWithIndependentRates)
{
  auto g = ready();
  g.begin();
  // Interleave ODOMETRY at about 30 Hz, pose at 20 Hz and range at 10 Hz.
  for (int i = 1; i <= 3500; ++i) {
    const auto t = time_at(2000 + i);
    const double z = .08 + 0.0005 * i;
    if (i % 33 == 0) g.odometry(t, t.ros, odom(2000 + i, z, 0, .5));
    if (i % 50 == 0) g.local(t, t.ros, z);
    if (i % 104 == 0) g.range(t, t.ros, z);
    if (i % 100 == 0) g.echo(t, t.ros, {static_cast<uint32_t>(12000 + i), z});
    ASSERT_EQ(g.problem(t, false), nullptr) << i;
  }
  const auto next = time_at(5510);
  g.echo(next, next.ros, {15510, 1.83});
  EXPECT_FALSE(g.faulted());
  g.odometry(time_at(5520), next.ros, odom(5520, 1.84, 1, .5));
  EXPECT_TRUE(g.faulted());
}
}  // namespace
}  // namespace clover_core
