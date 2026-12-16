// Copyright 2026 RMSim contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Adapted for the existing ROS 2 Humble navigation stack.

#include <gtest/gtest.h>

#include <array>
#include <chrono>

#include "pb_omni_pid_pursuit_controller/predictive.hpp"

namespace
{
using namespace pb_omni_pid_pursuit_controller::predictive;
struct Grid
{
  std::array<unsigned char, 160 * 160> cells{};
  double getResolution() const { return .05; }
  bool worldToMap(double x, double y, unsigned & i, unsigned & j) const
  {
    if (x < -4. || y < -4. || x >= 4. || y >= 4.) {
      return false;
    }
    i = static_cast<unsigned>((x + 4.) / .05);
    j = static_cast<unsigned>((y + 4.) / .05);
    return true;
  }
  void mapToWorld(unsigned i, unsigned j, double & x, double & y) const
  {
    x = -4. + (i + .5) * .05;
    y = -4. + (j + .5) * .05;
  }
  unsigned char getCost(unsigned i, unsigned j) const { return cells.at(160 * j + i); }
};
TEST(Predictive, CornerAndGoalBraking)
{
  Route line, turn;
  line.append({0, 0});
  line.append({3, 0});
  turn.append({0, 0});
  turn.append({.5, 0});
  turn.append({.5, 2});
  Limits c;
  EXPECT_LT(turn.speedAt(0., c), line.speedAt(0., c));
  EXPECT_LT(line.speedAt(2.9, c), .3);
  EXPECT_GT(c.stop(1.), .5);
}
TEST(Predictive, LongitudinalAndLateral)
{
  for (auto axis : {Vector{1, 0}, Vector{0, 1}, Vector{-1, 0}}) {
    Grid g;
    Route route;
    route.append({0, 0});
    route.append(axis * 3.);
    Limits c;
    State s{};
    double progress = 0.;
    Vector p{};
    for (int i = 0; i < 35; ++i) {
      auto old = s;
      ASSERT_TRUE(choose(g, route, p, old.command, c, .05, progress, s));
      EXPECT_LE(s.command.length(), 1. + 1.e-9);
      EXPECT_LE(s.accel.length(), 1.5 + 1.e-9);
      if (old.command.length() < .5) {
        EXPECT_LE(diff(s.accel, old.accel).length(), .30 + 1.e-9);
      }
      p = add(p, s.command * .05);
    }
    EXPECT_GT(p.dot(axis), .5);
  }
}
TEST(Predictive, RejectInertiaUnknownAndStale)
{
  Route r;
  r.append({0, 0});
  r.append({2., 0});
  Grid g;
  State s;
  double progress = 0.;
  ASSERT_TRUE(choose(g, r, {}, {}, {}, .05, progress, s));
  g.cells[94 * 160 + 80] = 255;
  EXPECT_FALSE(choose(g, r, {}, {0, 1.}, {}, .05, progress, s));
  EXPECT_DOUBLE_EQ(s.command.length(), 0.);
  g.cells.fill(0);
  EXPECT_FALSE(choose(g, r, {}, {}, {}, .3, progress, s));
  EXPECT_FALSE(choose(g, r, {3.91, 0}, {}, {}, .05, progress, s));
  g.cells[80 * 160 + 80] = 254;
  EXPECT_FALSE(choose(g, r, {}, {}, {}, .05, progress, s));
}
}  // namespace
