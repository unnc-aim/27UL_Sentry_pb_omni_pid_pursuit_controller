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

// Portable navigation profile for the existing Omni controller package.
// Derived from RMSim's two-stage sampled MPC and swept stopping checks.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "pb_omni_pid_pursuit_controller/swept_footprint.hpp"

namespace pb_omni_pid_pursuit_controller::predictive
{
using sweep::Vector;
inline Vector add(Vector a, Vector b) { return {a.x + b.x, a.y + b.y}; }
inline Vector diff(Vector a, Vector b) { return {a.x - b.x, a.y - b.y}; }
inline Vector rotate(Vector a, double theta)
{
  const double s = std::sin(theta), c = std::cos(theta);
  return {a.x * c - a.y * s, a.x * s + a.y * c};
}
inline Vector limit(Vector a, double cap)
{
  const double n = a.length();
  return n > cap && n > 0. ? a * (cap / n) : a;
}
inline Vector unit(Vector a)
{
  const double n = a.length();
  return n > 1.e-8 ? a * (1. / n) : Vector{};
}

struct Limits
{
  double speed = 1., acceleration = 1.5, deceleration = 1.5, lateral = 1.5;
  double jerk = 6., reaction = 0.25, radius = 0.382;
  bool valid() const
  {
    for (double v : {speed, acceleration, deceleration, lateral, jerk, reaction, radius}) {
      if (!std::isfinite(v) || v <= 0.) {
        return false;
      }
    }
    return true;
  }
  double stop(double v) const
  {
    return sweep::jerkLimitedStoppingDistance(v, reaction, deceleration, jerk);
  }
};

struct Projection
{
  Vector point{}, tangent{};
  double s = 0., d2 = std::numeric_limits<double>::infinity();
};

// Points, velocities and distances stay in the rolling costmap's metric frame.
struct Route
{
  std::vector<Vector> p;
  std::vector<double> arc;
  void append(Vector point)
  {
    const double ds = p.empty() ? 0. : diff(point, p.back()).length();
    if (!p.empty() && ds < 1.e-6) {
      return;
    }
    arc.push_back(p.empty() ? 0. : arc.back() + ds);
    p.push_back(point);
  }
  Projection nearest(Vector q, double from, double until) const
  {
    Projection best;
    for (size_t i = 1; i < p.size() && arc[i - 1] <= until; ++i) {
      if (arc[i] < from) {
        continue;
      }
      const auto u = unit(diff(p[i], p[i - 1]));
      const auto s = std::clamp(
        arc[i - 1] + diff(q, p[i - 1]).dot(u), std::max(arc[i - 1], from), std::min(arc[i], until));
      const auto point = add(p[i - 1], u * (s - arc[i - 1]));
      const auto e = diff(q, point);
      if (e.dot(e) < best.d2) {
        best = {point, u, s, e.dot(e)};
      }
    }
    return best;
  }
  Vector at(double s) const
  {
    const auto it = std::lower_bound(arc.begin(), arc.end(), s);
    if (it == arc.begin()) {
      return p.front();
    }
    if (it == arc.end()) {
      return p.back();
    }
    const size_t i = it - arc.begin();
    return add(p[i - 1], unit(diff(p[i], p[i - 1])) * (s - arc[i - 1]));
  }
  double speedAt(double s, const Limits & c) const
  {
    // Propagate corner and terminal limits backwards along the remaining path.
    const double remain = std::max(0., arc.back() - s);
    const double delay = c.reaction + c.deceleration / c.jerk;
    double v = std::min(c.speed, sweep::approachSpeed(remain, delay, c.deceleration));
    for (double d = 0.; d <= std::min(remain, c.stop(c.speed) + 0.8); d += 0.10) {
      const auto a = at(s + d - .20), b = at(s + d), z = at(s + d + .20);
      const auto left = diff(b, a), right = diff(z, b);
      const double ds = 0.5 * (left.length() + right.length());
      if (std::min(left.length(), right.length()) < 1.e-4) {
        continue;
      }
      const double k = std::acos(std::clamp(unit(left).dot(unit(right)), -1., 1.)) / ds;
      if (k > 1.e-4) {
        const double ahead = std::max(0., d - delay * v);
        v = std::min(v, std::sqrt(c.lateral / k + 2. * c.deceleration * ahead));
      }
    }
    return v;
  }
};

// Use a circumscribed footprint for all base orientations, including rotation
// independent of the odometry-aligned virtual navigation frame.
inline std::vector<Vector> footprint(Vector center, double radius)
{
  std::vector<Vector> shape;
  constexpr int sides = 16;
  shape.reserve(sides);
  const double step = 2. * std::acos(-1.) / sides;
  for (int i = 0; i < sides; ++i) {
    shape.push_back(add(center, rotate({radius / std::cos(step * .5), 0.}, i * step)));
  }
  return shape;
}

struct State
{
  Vector command{}, accel{};
  State step(Vector goal, double dt, const Limits & c) const
  {
    const Vector delta = diff(goal, command);
    const double cap = delta.dot(command) < 0. ? c.deceleration : c.acceleration;
    const double magnitude =
      std::min({cap, std::sqrt(2. * c.jerk * delta.length()), delta.length() / dt});
    Vector desired = unit(delta) * magnitude;
    // Bound lateral acceleration as well as the vector jerk.
    const auto axis = unit(command);
    const auto longitudinal = axis * desired.dot(axis);
    desired = add(longitudinal, limit(diff(desired, longitudinal), c.lateral));
    const auto next = add(accel, limit(diff(desired, accel), c.jerk * dt));
    const auto out = limit(add(command, next * dt), c.speed);
    return {out, diff(out, command) * (1. / dt)};
  }
};

template <class Grid>
bool choose(
  const Grid & grid, const Route & route, Vector pos, Vector measured, const Limits & c, double dt,
  double & progress, State & state)
{
  constexpr unsigned char lethal = 254;
  const auto stop = [&]() {
    state = {};
    return false;
  };
  if (
    !c.valid() || !std::isfinite(pos.length()) || !std::isfinite(measured.length()) ||
    !(dt > 0. && dt <= 0.25) || route.p.size() < 2) {
    return stop();
  }
  const auto near = route.nearest(pos, std::max(0., progress - .15), progress + 2.);
  if (!std::isfinite(near.d2) || near.d2 > 1.) {
    return stop();
  }
  progress = near.s;
  const auto body = footprint(pos, c.radius);
  const Vector inertia = unit(measured) * c.stop(measured.length());
  if (!sweep::clear(grid, body, inertia, {}, lethal)) {
    return stop();
  }
  const double vmax = route.speedAt(progress, c);
  const double look = std::clamp(.36 + measured.length() * .25, .36, .85);
  const Vector wanted = unit(diff(route.at(progress + look), pos));
  if (vmax < 1.e-4 || wanted.length() < .5) {
    return stop();
  }
  constexpr double h = .06;
  constexpr int steps = 9;
  // The current-pose search stays local to avoid jumps across path crossings.
  // Predicted poses can advance farther than 2 m during delay and rollout.
  const double horizon =
    measured.length() * c.reaction + std::max(measured.length(), c.speed) * (steps * h);
  const double preview_end = progress + std::max(2., horizon + look);
  double best = -std::numeric_limits<double>::infinity();
  State chosen{};
  const auto segment = [&](Vector from, Vector to) {
    return sweep::clear(grid, footprint(from, c.radius), diff(to, from), {}, lethal);
  };
  for (double angle : {0., -.30, .30, -.65, .65, -1.05, 1.05}) {
    for (double fraction : {1., .65, .30, 0.}) {
      if (fraction == 0. && angle != 0.) {
        continue;
      }
      const auto goal = rotate(wanted, angle) * (vmax * fraction);
      const auto first = state.step(goal, dt, c);
      const auto direction = unit(first.command);
      const auto displacement = direction * c.stop(first.command.length());
      if (!sweep::clear(
            grid, body, displacement, sweep::transverseDrift(inertia, direction), lethal)) {
        continue;
      }
      // Predict the delay, four open-loop intervals, then five path-corrected
      // intervals. Each interval is a swept segment, not a center-point test.
      Vector point = add(pos, measured * c.reaction);
      Vector v = measured;
      State predicted = state;
      Projection mid, end;
      double cost = 0.;
      bool blocked = false;
      for (int j = 0; j < steps; ++j) {
        Vector target = goal;
        if (j >= 4) {
          auto proj = route.nearest(point, std::max(0., progress - .25), preview_end);
          target = limit(add(proj.tangent * vmax, diff(proj.point, point) * 2.2), vmax);
        }
        predicted = predicted.step(target, h, c);
        const auto dv = diff(predicted.command, v);
        v = add(v, limit(dv, (dv.dot(v) < 0. ? c.deceleration : c.acceleration) * h));
        const auto next = add(point, v * h);
        unsigned int mx, my;
        if (!segment(point, next) || !grid.worldToMap(next.x, next.y, mx, my)) {
          blocked = true;
          break;
        }
        cost = std::max(cost, double(grid.getCost(mx, my)));
        point = next;
        if (j == 3) {
          mid = route.nearest(point, std::max(0., progress - .25), preview_end);
        }
      }
      if (blocked || !segment(point, add(point, unit(v) * c.stop(v.length())))) {
        continue;
      }
      end = route.nearest(point, std::max(0., progress - .25), preview_end);
      const auto change = diff(goal, state.command);
      const double score = 5. * ((end.s - progress) + .35 * (mid.s - progress)) - 2. * mid.d2 -
                           3. * end.d2 - .03 * change.dot(change) - .032 * std::max(0., cost - 90.);
      if (score > best) {
        best = score;
        chosen = first;
      }
    }
  }
  if (!std::isfinite(best)) {
    return stop();
  }
  state = chosen;
  return true;
}
}  // namespace pb_omni_pid_pursuit_controller::predictive
