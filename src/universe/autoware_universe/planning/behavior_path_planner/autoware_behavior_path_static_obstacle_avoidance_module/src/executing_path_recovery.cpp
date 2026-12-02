// Copyright 2026 BYD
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

#include "autoware/behavior_path_static_obstacle_avoidance_module/executing_path_recovery.hpp"

#include "autoware/behavior_path_planner_common/utils/path_shifter/lateral_segment.hpp"

#include <boost/geometry.hpp>
#include <boost/geometry/index/rtree.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

namespace autoware::behavior_path_planner::static_recovery
{
namespace
{
namespace bg = boost::geometry;
using XY = bg::model::d2::point_xy<double>;
using Polygon = bg::model::polygon<XY>;
constexpr double step = 0.25;
double angle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
double distance(const Point & a, const Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}
Point interpolate(const Point & a, const Point & b, double t)
{
  Point p;
  p.x = a.x + t * (b.x - a.x);
  p.y = a.y + t * (b.y - a.y);
  p.yaw = a.yaw + t * angle(b.yaw - a.yaw);
  p.curvature = a.curvature + t * (b.curvature - a.curvature);
  p.velocity = std::min(a.velocity, b.velocity);
  p.shift = a.shift + t * (b.shift - a.shift);
  return p;
}
std::vector<double> arc(const std::vector<Point> & path)
{
  std::vector<double> s(path.size(), 0.0);
  for (size_t i = 1; i < path.size(); ++i) s[i] = s[i - 1] + distance(path[i - 1], path[i]);
  return s;
}
struct Projection
{
  double s{}, lateral{};
  size_t index{};
};
Projection project(const std::vector<Point> & ref, const std::vector<double> & s, const Point & p)
{
  Projection best;
  double minimum = std::numeric_limits<double>::infinity();
  for (size_t i = 1; i < ref.size(); ++i) {
    const double dx = ref[i].x - ref[i - 1].x, dy = ref[i].y - ref[i - 1].y;
    const double length2 = dx * dx + dy * dy;
    if (length2 < 1e-9) continue;
    const double t =
      std::clamp(((p.x - ref[i - 1].x) * dx + (p.y - ref[i - 1].y) * dy) / length2, 0.0, 1.0);
    const double ex = p.x - ref[i - 1].x - t * dx, ey = p.y - ref[i - 1].y - t * dy;
    if (ex * ex + ey * ey < minimum) {
      minimum = ex * ex + ey * ey;
      best = {s[i - 1] + t * std::sqrt(length2), (dx * ey - dy * ex) / std::sqrt(length2), i - 1};
    }
  }
  return best;
}
Point at(const std::vector<Point> & path, const std::vector<double> & s, double x)
{
  auto it = std::lower_bound(s.begin(), s.end(), x);
  if (it == s.begin()) return path.front();
  if (it == s.end()) return path.back();
  const size_t i = std::distance(s.begin(), it);
  return interpolate(path[i - 1], path[i], (x - s[i - 1]) / std::max(1e-9, s[i] - s[i - 1]));
}
Polygon polygon(const std::vector<Point> & points)
{
  Polygon p;
  for (const auto & q : points) p.outer().emplace_back(q.x, q.y);
  bg::correct(p);
  return p;
}
Polygon body(const Point & p, const Input & in)
{
  Polygon out;
  for (const auto & xy : std::vector<std::pair<double, double>>{
         {in.front, in.width / 2},
         {in.front, -in.width / 2},
         {-in.rear, -in.width / 2},
         {-in.rear, in.width / 2}}) {
    out.outer().emplace_back(
      p.x + std::cos(p.yaw) * xy.first - std::sin(p.yaw) * xy.second,
      p.y + std::sin(p.yaw) * xy.first + std::cos(p.yaw) * xy.second);
  }
  bg::correct(out);
  return out;
}
Polygon hull(const Polygon & a, const Polygon & b)
{
  bg::model::multi_point<XY> pts;
  for (const auto & q : a.outer()) pts.push_back(q);
  for (const auto & q : b.outer()) pts.push_back(q);
  Polygon p;
  bg::convex_hull(pts, p);
  return p;
}
Polygon road(const std::vector<Point> & left, const std::vector<Point> & right)
{
  auto points = left;
  points.insert(points.end(), right.rbegin(), right.rend());
  return polygon(points);
}

std::optional<Polygon> alignRoadCaps(const Input & in)
{
  using Line = bg::model::linestring<XY>;
  const auto unique_side = [](std::vector<Point> side) {
    side.erase(
      std::unique(
        side.begin(), side.end(),
        [](const auto & a, const auto & b) { return distance(a, b) < 1e-6; }),
      side.end());
    return side;
  };
  auto left = unique_side(in.left_bound);
  auto right = unique_side(in.right_bound);
  if (left.size() < 2 || right.size() < 2) return std::nullopt;
  auto corrected = road(left, right);
  if (bg::is_valid(corrected)) return corrected;

  // Only repair caps. A crossing in either side or between sides is invalid road data.
  const auto make_line = [](const auto & side) {
    Line line;
    for (const auto & p : side) line.emplace_back(p.x, p.y);
    return line;
  };
  const auto l = make_line(left), r = make_line(right);
  if (!bg::is_simple(l) || !bg::is_simple(r) || bg::intersects(l, r)) return std::nullopt;

  const auto ref_s = arc(in.reference);
  const auto station = [&](const auto & side) {
    std::vector<double> stations;
    stations.reserve(side.size());
    for (const auto & p : side) {
      auto s = project(in.reference, ref_s, p).s;
      // A lateral join can project a few millimeters back along the reference.
      if (!stations.empty() && s < stations.back()) {
        if (stations.back() - s > 0.01) return std::vector<double>{};
        s = stations.back();
      }
      stations.push_back(s);
    }
    return stations;
  };
  const auto left_s = station(left), right_s = station(right);
  if (left_s.empty() || right_s.empty()) return std::nullopt;
  const double start = std::max(left_s.front(), right_s.front());
  const double end = std::min(left_s.back(), right_s.back());
  if (end <= start) return std::nullopt;

  const auto trim = [&](const auto & side, const auto & s) {
    std::vector<Point> out;
    if (start > s.front()) out.push_back(at(side, s, start));
    for (size_t i = 0; i < side.size(); ++i)
      if (start <= s[i] && s[i] <= end) out.push_back(side[i]);
    if (end < s.back()) out.push_back(at(side, s, end));
    return unique_side(std::move(out));
  };
  const auto trimmed_left = trim(left, left_s), trimmed_right = trim(right, right_s);
  if (trimmed_left.size() < 2 || trimmed_right.size() < 2) return std::nullopt;
  corrected = road(trimmed_left, trimmed_right);
  if (!bg::is_valid(corrected)) return std::nullopt;
  return corrected;
}
bool finite(const Point & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw) &&
         std::isfinite(p.curvature) && std::isfinite(p.velocity) && std::isfinite(p.shift);
}
std::vector<Point> dense(const std::vector<Point> & path)
{
  std::vector<Point> out;
  if (path.empty()) return out;
  out.push_back(path.front());
  for (size_t i = 1; i < path.size(); ++i) {
    const size_t count = std::max<size_t>(
      {1, size_t(std::ceil(distance(path[i - 1], path[i]) / step)),
       size_t(std::ceil(std::abs(angle(path[i].yaw - path[i - 1].yaw)) / 0.05))});
    if (count > 10000) return {};
    for (size_t k = 1; k <= count; ++k)
      out.push_back(interpolate(path[i - 1], path[i], double(k) / count));
  }
  return out;
}
Polygon prediction(const Obstacle & o, double t)
{
  // Union bracketing predictions (including every branch at the same time).
  double lower = -1, upper = std::numeric_limits<double>::infinity();
  for (const auto & p : o.predictions) {
    if (p.time <= t) lower = std::max(lower, p.time);
    if (p.time >= t) upper = std::min(upper, p.time);
  }
  Polygon out = polygon(o.polygon);
  for (const auto & p : o.predictions)
    if (p.time == lower || p.time == upper) out = hull(out, polygon(p.polygon));
  return out;
}
}  // namespace

void Parameters::validate() const
{
  for (double v :
       {max_return_extension_distance, return_extension_step, lateral_search_step,
        max_planning_time_ms, data_timeout})
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument("executing_path_recovery parameters must be finite and positive");
  if (
    return_extension_step > max_return_extension_distance ||
    max_return_extension_distance > 100.0 || lateral_search_step > 1.0)
    throw std::invalid_argument("invalid executing_path_recovery search bounds");
}
void ExecutingPathRecovery::reset()
{
  active_ = false;
  committed_.clear();
  side_ = 0;
  maximum_offset_ = 0;
  search_cursor_ = 0;
  search_conflict_.clear();
}
Result ExecutingPathRecovery::check(const Input & in, const std::vector<Point> & path) const
{
  return checkWithDeadline(in, path, std::chrono::steady_clock::time_point::max());
}
Result ExecutingPathRecovery::checkWithDeadline(
  const Input & in, const std::vector<Point> & path,
  std::chrono::steady_clock::time_point deadline) const
{
  Result out;
  out.path = path;
  out.min_clearance = std::numeric_limits<double>::infinity();
  const auto fail = [&](const std::string & reason) {
    out.state = State::BLOCKED;
    out.reason = reason;
    return out;
  };
  if (!in.fresh) return fail("stale_input");
  if (
    in.reference.size() < 2 || path.size() < 2 || in.left_bound.size() < 2 ||
    in.right_bound.size() < 2 || !finite(in.ego))
    return fail("invalid_geometry");
  for (double v :
       {in.front, in.rear, in.width, in.wheel_base, in.max_steer, in.max_steer_rate,
        in.max_lateral_acc, in.max_lateral_jerk})
    if (!std::isfinite(v) || v <= 0) return fail("invalid_vehicle_limits");
  if (!std::isfinite(in.speed) || in.speed < -0.05) return fail("reverse_or_invalid_speed");
  if (!std::isfinite(in.return_transition_length) || in.return_transition_length <= 0)
    return fail("invalid_return_interval");
  for (const auto & p : in.reference)
    if (!finite(p)) return fail("invalid_reference");
  for (const auto & p : in.left_bound)
    if (!finite(p)) return fail("invalid_road_corridor");
  for (const auto & p : in.right_bound)
    if (!finite(p)) return fail("invalid_road_corridor");
  for (const auto & p : path)
    if (!finite(p)) return fail("invalid_path");
  auto full_area = road(in.left_bound, in.right_bound);
  if (!bg::is_valid(full_area)) {
    const auto aligned = alignRoadCaps(in);
    if (!aligned || !bg::covered_by(body(in.ego, in), *aligned))
      return fail("invalid_road_corridor");
    full_area = *aligned;
  }
  // The full forward sweep still has to fit inside the repaired polygon.
  Polygon area;
  bg::simplify(full_area, area, 1e-6);
  bg::correct(area);
  // Query only nearby road edges. With no boundary crossing, one contained vertex
  // proves that a connected swept polygon is wholly inside this simple corridor.
  // A full polygon/polygon overlay for every 0.25 m sample exceeds the cycle budget
  // on curved roads with hundreds of boundary vertices.
  using Segment = bg::model::segment<XY>;
  std::vector<Segment> edges;
  for (size_t i = 1; i < area.outer().size(); ++i)
    edges.emplace_back(area.outer()[i - 1], area.outer()[i]);
  const boost::geometry::index::rtree<Segment, boost::geometry::index::quadratic<16>> boundary(
    edges.begin(), edges.end());
  std::vector<Polygon> objects;
  objects.reserve(in.obstacles.size());
  for (const auto & o : in.obstacles) {
    auto shape = polygon(o.polygon);
    if (
      !bg::is_valid(shape) || !std::isfinite(o.speed) || !std::isfinite(o.hard_margin) ||
      o.hard_margin < 0) {
      out.conflict_id = o.id;
      return fail("invalid_obstacle");
    }
    for (const auto & pred : o.predictions)
      if (!std::isfinite(pred.time) || !bg::is_valid(polygon(pred.polygon))) {
        out.conflict_id = o.id;
        return fail("invalid_prediction");
      }
    objects.push_back(std::move(shape));
  }
  const auto points = dense(path);
  if (points.empty()) return fail("invalid_sampling");
  const auto s = arc(points);
  const auto ego = project(points, s, in.ego);
  Polygon previous;
  bool have_previous = false;
  double time = 0;
  Point prev_point;
  double prev_acc = 0, prev_steer = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    if ((i % 8) == 0 && std::chrono::steady_clock::now() >= deadline) {
      out.state = State::SEARCHING;
      out.reason = "validation_budget_exceeded";
      out.stop_distance = 0;
      return out;
    }
    if (s[i] + 0.01 < ego.s) continue;
    const auto & p = points[i];
    const double velocity = std::max(std::abs(in.speed), std::min(2.0, std::abs(p.velocity)));
    const double ds = have_previous ? distance(prev_point, p) : 0;
    if (have_previous) time += ds / std::max(0.05, velocity);
    const auto current = body(p, in);
    const auto swept = have_previous ? hull(previous, current) : current;
    // Bound the corner's arc-to-chord bulge between the two oriented rectangles.
    const double sweep_error = have_previous
                                 ? std::hypot(std::max(in.front, in.rear), in.width / 2) *
                                     (1 - std::cos(angle(p.yaw - prev_point.yaw) / 2))
                                 : 0.0;
    out.stop_distance = std::max(
      0.0, s[i] - ego.s - std::max(0.2, std::abs(in.speed) * 0.5 + in.speed * in.speed / 2.0));
    if (!bg::covered_by(swept.outer().front(), area)) return fail("outside_corridor");
    bg::model::box<XY> nearby;
    bg::envelope(swept, nearby);
    const double margin = std::max(0.0, in.road_margin) + sweep_error;
    nearby.min_corner().x(nearby.min_corner().x() - margin);
    nearby.min_corner().y(nearby.min_corner().y() - margin);
    nearby.max_corner().x(nearby.max_corner().x() + margin);
    nearby.max_corner().y(nearby.max_corner().y() + margin);
    std::vector<Segment> neighbors;
    boundary.query(boost::geometry::index::intersects(nearby), std::back_inserter(neighbors));
    for (const auto & edge : neighbors) {
      if (bg::intersects(swept, edge)) return fail("outside_corridor");
      if (bg::distance(swept, edge) + 1e-6 < margin) return fail("road_margin");
    }
    const double steer = std::atan(in.wheel_base * p.curvature),
                 acc = velocity * velocity * p.curvature;
    if (std::abs(steer) > in.max_steer + 1e-6 || std::abs(acc) > in.max_lateral_acc + 1e-6)
      return fail("kinematic_limit");
    if (have_previous && ds > 1e-4) {
      if (
        std::abs(steer - prev_steer) * velocity / ds > in.max_steer_rate + 1e-6 ||
        std::abs(acc - prev_acc) * velocity / ds > in.max_lateral_jerk + 1e-6)
        return fail("steering_rate_or_jerk");
    }
    for (size_t j = 0; j < objects.size(); ++j) {
      const auto & o = in.obstacles[j];
      Polygon shape = objects[j];
      double uncertainty = 0;
      if (!o.stationary || !o.predictions.empty()) {
        if (o.predictions.empty())
          uncertainty = std::abs(o.speed) * time;
        else {
          shape = prediction(o, time);
          double horizon = 0;
          for (const auto & pred : o.predictions) horizon = std::max(horizon, pred.time);
          if (time > horizon) uncertainty = std::abs(o.speed) * (time - horizon);
        }
      }
      const double gap = bg::distance(swept, shape) - o.hard_margin - uncertainty - sweep_error;
      out.min_clearance = std::min(out.min_clearance, gap);
      if (bg::intersects(swept, shape) || gap < -1e-6) {
        out.conflict_id = o.id;
        return fail(o.stationary ? "obstacle_collision" : "moving_obstacle_conflict");
      }
    }
    previous = current;
    have_previous = true;
    prev_point = p;
    prev_acc = acc;
    prev_steer = steer;
  }
  out.stop_distance = 0;
  out.reason = "clear";
  return out;
}

Result ExecutingPathRecovery::update(const Input & in, const Parameters & config)
{
  config.validate();
  const auto started = std::chrono::steady_clock::now();
  const auto exhausted = [&]() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
             .count() >= config.max_planning_time_ms;
  };
  auto base = active_ ? committed_ : in.path;
  if (active_ && in.path.size() > 1 && in.reference.size() > 1) {
    const auto reference_arc = arc(in.reference);
    std::vector<double> latest_station;
    for (const auto & p : in.path)
      latest_station.push_back(project(in.reference, reference_arc, p).s);
    for (auto & p : base)
      p.velocity = at(in.path, latest_station, project(in.reference, reference_arc, p).s).velocity;
  }
  const auto deadline =
    started + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double, std::milli>(config.max_planning_time_ms));
  Result baseline = checkWithDeadline(in, base, deadline);
  if (baseline.reason == "kinematic_limit" || baseline.reason == "steering_rate_or_jerk") {
    auto geometry_only = in;
    geometry_only.max_steer = geometry_only.max_steer_rate = geometry_only.max_lateral_acc =
      geometry_only.max_lateral_jerk = 1e6;
    auto conflict = checkWithDeadline(geometry_only, base, deadline);
    // Recovery's motion limits apply to geometry it creates or owns. The incoming
    // normal path may have coarse/noisy pose derivatives; a kinematic-only failure
    // must not stop an unchanged, collision-free maneuver before recovery triggers.
    if (!active_ || !conflict.conflict_id.empty()) baseline = std::move(conflict);
  }
  if (in.reference.size() < 2) return baseline;
  const auto s = arc(in.reference);
  const auto ego = project(in.reference, s, in.ego);
  const double old_end = active_ ? project(in.reference, s, original_end_).s
                                 : project(in.reference, s, in.original_return_end).s;
  const double last_end = active_ ? project(in.reference, s, planned_end_).s : old_end;
  baseline.hold_offset = active_ ? side_ * maximum_offset_ : 0.0;
  baseline.original_return_s = old_end;
  baseline.planned_return_s = last_end;
  if (active_ && ego.s >= last_end && std::abs(ego.lateral) < 0.1 && !baseline.blocked()) {
    reset();
    baseline.state = State::COMPLETE;
    return baseline;
  }
  if (!baseline.blocked()) {
    if (active_) baseline.state = State::HOLDING;
    return baseline;
  }
  if (!in.approved) {
    baseline.reason = "approval_withdrawn";
    baseline.stop_distance = 0;
    return baseline;
  }
  if (
    !config.enable || !in.fresh || baseline.conflict_id.empty() ||
    baseline.reason == "invalid_obstacle" || baseline.reason == "invalid_prediction")
    return baseline;
  const auto obstacle = std::find_if(in.obstacles.begin(), in.obstacles.end(), [&](const auto & o) {
    return o.id == baseline.conflict_id;
  });
  if (obstacle == in.obstacles.end() || !obstacle->stationary) {
    baseline.reason = "secondary_object_not_static";
    return baseline;
  }
  double side = active_ ? side_ : (ego.lateral >= 0 ? 1.0 : -1.0);
  if (!active_ && std::abs(ego.lateral) < 0.1) {
    baseline.reason = "not_yet_shifted";
    return baseline;
  }
  // First try holding the measured offset, as continuous-return recovery does.
  // An obsolete future shift peak must not force an unnecessary outward maneuver.
  double hold = std::abs(ego.lateral);
  if (active_) hold = std::max(hold, maximum_offset_);
  const double maximum = side > 0 ? in.max_left_shift : in.max_right_shift;
  double far = ego.s;
  for (const auto & p : obstacle->polygon) far = std::max(far, project(in.reference, s, p).s);
  double clear = far + in.rear + obstacle->longitudinal_margin + 0.2;
  // Include connected blockers, not just the first UUID encountered by the checker.
  for (size_t pass = 0; pass < in.obstacles.size(); ++pass) {
    const double before = clear;
    for (const auto & object : in.obstacles) {
      if (!object.stationary) continue;
      double near = 1e9, end = -1e9, low = 1e9, high = -1e9;
      for (const auto & vertex : object.polygon) {
        const auto q = project(in.reference, s, vertex);
        near = std::min(near, q.s);
        end = std::max(end, q.s);
        low = std::min(low, q.lateral);
        high = std::max(high, q.lateral);
      }
      if (
        near <= clear + in.front + 0.2 && end >= ego.s && low < in.width / 2 + object.hard_margin &&
        high > -in.width / 2 - object.hard_margin)
        clear = std::max(clear, end + in.rear + object.longitudinal_margin + 0.2);
    }
    if (clear <= before + 1e-6) break;
  }
  const double max_end = std::min(
    {old_end + config.max_return_extension_distance, s.back() - in.front - 1.0,
     ego.s + in.return_deadline});
  const double return_length =
    std::max(3.0, active_ ? original_return_length_ : in.return_transition_length);
  const double first_end = std::max(last_end, clear + return_length);
  const size_t end_steps =
    max_end >= first_end
      ? size_t(std::floor((max_end - first_end) / config.return_extension_step)) + 1
      : 0;
  const size_t offsets =
    maximum >= hold ? size_t(std::floor((maximum - hold) / config.lateral_search_step)) + 1 : 0;
  if (!end_steps || !offsets) {
    baseline.reason = "extension_distance_insufficient";
    return baseline;
  }
  if (search_conflict_ != baseline.conflict_id) {
    search_cursor_ = 0;
    search_conflict_ = baseline.conflict_id;
  }
  const size_t total = end_steps * offsets;
  std::vector<double> base_station;
  for (const auto & p : base) base_station.push_back(project(in.reference, s, p).s);
  std::vector<Point> reference_samples, previous_samples;
  for (double st = 0; st <= s.back() + 1e-6; st += step) {
    auto point = at(in.reference, s, std::min(st, s.back()));
    reference_samples.push_back(point);
    previous_samples.push_back(at(base, base_station, st));
  }
  std::string failure;
  for (size_t count = 0; count < total; ++count) {
    if (exhausted()) {
      baseline.state = State::SEARCHING;
      baseline.reason = "planning_budget_exceeded";
      return baseline;
    }
    const size_t index = search_cursor_ % total;
    search_cursor_ = (index + 1) % total;
    const double offset = side * (hold + (index / end_steps) * config.lateral_search_step);
    const double end = first_end + (index % end_steps) * config.return_extension_step;
    double speed = std::max(0.3, std::min(2.0, std::abs(in.speed)));
    for (const auto & p : in.path) speed = std::max(speed, std::min(2.0, std::abs(p.velocity)));
    const double outward = std::max(
      {5.0, speed * std::cbrt(60.0 * std::abs(offset - ego.lateral) / in.max_lateral_jerk),
       speed * std::sqrt(6.0 * std::abs(offset - ego.lateral) / in.max_lateral_acc)});
    const double hold_end = std::max(clear, ego.s + outward);
    if (hold_end + 3.0 >= end) continue;
    const double reference_curvature = in.reference[ego.index].curvature;
    const double longitudinal_scale = 1.0 - reference_curvature * ego.lateral;
    if (longitudinal_scale <= 0.1) {
      failure = "invalid_frenet_geometry";
      continue;
    }
    const double slope =
      std::tan(angle(in.ego.yaw - in.reference[ego.index].yaw)) * longitudinal_scale;
    double curvature_derivative = 0.0;
    if (ego.index + 1 < in.reference.size())
      curvature_derivative = (in.reference[ego.index + 1].curvature - reference_curvature) /
                             std::max(1e-6, s[ego.index + 1] - s[ego.index]);
    const double second =
      (in.ego.curvature * std::pow(longitudinal_scale * longitudinal_scale + slope * slope, 1.5) -
       reference_curvature * (longitudinal_scale * longitudinal_scale + 2 * slope * slope) -
       slope * curvature_derivative * ego.lateral) /
      longitudinal_scale;
    const lateral_transition::LateralSegment outgoing(ego.lateral, slope, second, offset, outward);
    const lateral_transition::LateralSegment returning(offset, 0, 0, 0, end - hold_end);
    std::vector<Point> candidate;
    for (size_t j = 0; j < reference_samples.size(); ++j) {
      const double st = j * step;
      Point point = reference_samples[j];
      double shift = 0, derivative = 0;
      if (st < ego.s) {
        candidate.push_back(previous_samples[j]);
        continue;
      }
      if (st < ego.s + outward) {
        shift = outgoing.value(st - ego.s);
        derivative = outgoing.slope(st - ego.s);
      } else if (st < hold_end)
        shift = offset;
      else if (st < end) {
        shift = returning.value(st - hold_end);
        derivative = returning.slope(st - hold_end);
      }
      point.x -= std::sin(point.yaw) * shift;
      point.y += std::cos(point.yaw) * shift;
      point.yaw += std::atan2(derivative, 1.0 - point.curvature * shift);
      point.shift = shift;
      point.velocity = std::copysign(
        std::min({2.0, std::abs(point.velocity), std::abs(previous_samples[j].velocity)}),
        point.velocity);
      candidate.push_back(point);
    }
    for (size_t i = 1; i + 1 < candidate.size(); ++i)
      candidate[i].curvature = angle(candidate[i + 1].yaw - candidate[i - 1].yaw) /
                               std::max(1e-6, distance(candidate[i - 1], candidate[i + 1]));
    // Reference-station sampling alone does not bound Euclidean output spacing on a shift.
    // Commit the same dense geometry that is validated below and emitted by the adapter.
    candidate = dense(candidate);
    const auto candidate_arc = arc(candidate);
    const auto current = at(candidate, candidate_arc, project(candidate, candidate_arc, in.ego).s);
    if (distance(current, in.ego) > 0.1 || std::abs(angle(current.yaw - in.ego.yaw)) > 0.1) {
      failure = "position_or_heading_discontinuity";
      continue;
    }
    Input testing = in;
    testing.path = candidate;
    auto result = checkWithDeadline(testing, candidate, deadline);
    if (result.state == State::SEARCHING) {
      search_cursor_ = index;
      baseline.state = State::SEARCHING;
      baseline.reason = result.reason;
      return baseline;
    }
    if (result.blocked()) {
      failure = result.reason;
      continue;
    }
    if (!active_) {
      original_end_ = in.original_return_end;
      original_return_length_ = in.return_transition_length;
    }
    active_ = true;
    side_ = side;
    maximum_offset_ = std::abs(offset);
    planned_end_ = at(in.reference, s, end);
    committed_ = candidate;
    result.state = State::RECOVERED;
    result.reason = "return_extended_for_obstacle";
    result.changed = true;
    result.conflict_id = baseline.conflict_id;
    result.original_return_s = old_end;
    result.planned_return_s = end;
    result.hold_until_s = hold_end;
    result.hold_offset = offset;
    search_cursor_ = 0;
    return result;
  }
  baseline.reason = "no_safe_delayed_return:" + failure;
  return baseline;
}
}  // namespace autoware::behavior_path_planner::static_recovery
