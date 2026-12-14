// Copyright 2025 BYD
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

#include "borrow_sources.hpp"

#include "autoware/behavior_path_simple_avoidance_module/scene.hpp"

#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/marker_utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp"
#include "autoware/behavior_path_planner_common/utils/path_shifter/lateral_segment.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"
#include "autoware/behavior_path_simple_avoidance_module/utils.hpp"

#include <autoware/motion_utils/trajectory/path_shift.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils_uuid/uuid_helper.hpp>
#include <tf2/utils.hpp>

#include <boost/geometry/algorithms/convex_hull.hpp>
#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/covered_by.hpp>
#include <boost/geometry/algorithms/disjoint.hpp>
#include <boost/geometry/algorithms/distance.hpp>
#include <boost/geometry/algorithms/envelope.hpp>
#include <boost/geometry/algorithms/intersection.hpp>
#include <boost/geometry/algorithms/intersects.hpp>
#include <boost/geometry/algorithms/is_valid.hpp>
#include <boost/geometry/index/rtree.hpp>

#include <lanelet2_core/primitives/LineString.h>
#include <lanelet2_routing/RoutingGraph.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <unordered_set>
#include <vector>

namespace autoware::behavior_path_planner
{

struct SimpleAvoidanceBoundaryClearanceDetails
{
  double minimum_clearance{std::numeric_limits<double>::max()};
  size_t path_index{0};
  std::string side{"none"};
  autoware_utils::Point2d nearest_footprint_vertex{};
  std::vector<autoware_utils::Point2d> area_vertices;
  bool valid{false};
};

struct SimpleAvoidanceBoundaryValidationCache
{
  using BoundaryRTree =
    boost::geometry::index::rtree<autoware_utils::Segment2d, boost::geometry::index::rstar<16>>;

  autoware_utils::LineString2d left_bound;
  autoware_utils::LineString2d right_bound;
  autoware_utils::Polygon2d corridor;
  BoundaryRTree side_boundary_rtree;
  BoundaryRTree corridor_boundary_rtree;
  std::uint64_t context_hash{0};
  std::uint64_t path_hash{0};
  bool context_valid{false};
  bool path_result_valid{false};
  InfeasibleReason path_result{InfeasibleReason::BOUNDARY_UNAVAILABLE};
  double minimum_boundary_clearance{std::numeric_limits<double>::max()};
  SimpleAvoidanceBoundaryClearanceDetails minimum_clearance_details;
};

namespace
{
using BoundaryRTree = SimpleAvoidanceBoundaryValidationCache::BoundaryRTree;

void hashCombine(std::uint64_t & seed, const std::uint64_t value)
{
  // A small, deterministic hash is sufficient here: the cache is deliberately a one-entry
  // optimization and all geometry is still checked when the fingerprint changes.
  seed ^= value + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
}

void hashCombine(std::uint64_t & seed, const double value)
{
  hashCombine(seed, std::hash<double>{}(value));
}

std::uint64_t hashLineString(const autoware_utils::LineString2d & line)
{
  std::uint64_t result = line.size();
  for (const auto & point : line) {
    hashCombine(result, point.x());
    hashCombine(result, point.y());
  }
  return result;
}

std::uint64_t hashPath(const PathWithLaneId & path, const size_t ego_index)
{
  std::uint64_t result = path.points.size();
  hashCombine(result, ego_index);
  for (const auto & path_point : path.points) {
    const auto & pose = path_point.point.pose;
    hashCombine(result, pose.position.x);
    hashCombine(result, pose.position.y);
    hashCombine(result, pose.position.z);
    hashCombine(result, pose.orientation.x);
    hashCombine(result, pose.orientation.y);
    hashCombine(result, pose.orientation.z);
    hashCombine(result, pose.orientation.w);
  }
  return result;
}

std::uint64_t hashFootprint(const autoware_utils::LinearRing2d & footprint)
{
  std::uint64_t result = footprint.size();
  for (const auto & point : footprint) {
    hashCombine(result, point.x());
    hashCombine(result, point.y());
  }
  return result;
}

template <class Line>
void insertLineSegments(const Line & line, BoundaryRTree & rtree)
{
  constexpr double duplicate_point_tolerance = 1.0e-6;
  std::vector<autoware_utils::Segment2d> segments;
  segments.reserve(line.size() > 1 ? line.size() - 1 : 0);
  for (size_t i = 1; i < line.size(); ++i) {
    if (boost::geometry::distance(line.at(i - 1), line.at(i)) <= duplicate_point_tolerance) {
      continue;
    }
    segments.emplace_back(line.at(i - 1), line.at(i));
  }
  rtree.insert(segments.begin(), segments.end());
}

autoware_utils::Box2d expandBox(const autoware_utils::Box2d & box, const double margin)
{
  return autoware_utils::Box2d{
    autoware_utils::Point2d{
      boost::geometry::get<boost::geometry::min_corner, 0>(box) - margin,
      boost::geometry::get<boost::geometry::min_corner, 1>(box) - margin},
    autoware_utils::Point2d{
      boost::geometry::get<boost::geometry::max_corner, 0>(box) + margin,
      boost::geometry::get<boost::geometry::max_corner, 1>(box) + margin}};
}

bool hasBoundaryIntersection(
  const autoware_utils::Polygon2d & area,
  const SimpleAvoidanceBoundaryValidationCache::BoundaryRTree & rtree)
{
  const auto box = boost::geometry::return_envelope<autoware_utils::Box2d>(area);
  std::vector<autoware_utils::Segment2d> candidates;
  candidates.reserve(8);
  rtree.query(boost::geometry::index::intersects(box), std::back_inserter(candidates));
  return std::any_of(candidates.begin(), candidates.end(), [&area](const auto & segment) {
    return boost::geometry::intersects(area, segment);
  });
}

bool hasSideBoundaryViolation(
  const autoware_utils::Polygon2d & area,
  const SimpleAvoidanceBoundaryValidationCache::BoundaryRTree & rtree, const double margin,
  double & minimum_clearance, const size_t path_index,
  const autoware_utils::LineString2d & left_bound, const autoware_utils::LineString2d & right_bound,
  SimpleAvoidanceBoundaryClearanceDetails * details)
{
  if (details != nullptr) {
    const auto update_details =
      [&](const autoware_utils::LineString2d & bound, const char * const side) {
        const double clearance = boost::geometry::distance(area, bound);
        if (clearance >= details->minimum_clearance) {
          return;
        }

        minimum_clearance = std::min(minimum_clearance, clearance);
        details->minimum_clearance = clearance;
        details->path_index = path_index;
        details->side = side;
        details->area_vertices.assign(area.outer().begin(), area.outer().end());
        details->valid = true;

        double nearest_vertex_distance = std::numeric_limits<double>::max();
        for (const auto & vertex : area.outer()) {
          const double vertex_distance = boost::geometry::distance(vertex, bound);
          if (vertex_distance < nearest_vertex_distance) {
            nearest_vertex_distance = vertex_distance;
            details->nearest_footprint_vertex = vertex;
          }
        }
      };
    update_details(left_bound, "left");
    update_details(right_bound, "right");
  }

  const auto area_box = boost::geometry::return_envelope<autoware_utils::Box2d>(area);
  const auto query_box = expandBox(area_box, margin);
  std::vector<autoware_utils::Segment2d> candidates;
  candidates.reserve(8);
  rtree.query(boost::geometry::index::intersects(query_box), std::back_inserter(candidates));
  for (const auto & segment : candidates) {
    const double clearance = boost::geometry::distance(area, segment);
    minimum_clearance = std::min(minimum_clearance, clearance);
    if (clearance < margin || boost::geometry::intersects(area, segment)) {
      return true;
    }
  }
  return false;
}

struct PathSteeringDetails
{
  double maximum_abs_curvature{0.0};
  double signed_curvature{0.0};
  double equivalent_steering_angle_rad{0.0};
  size_t path_index{0};
  double path_arclength{0.0};
  double path_x{0.0};
  double path_y{0.0};
  bool valid{false};
};

PathSteeringDetails calculatePathSteeringDetails(
  const PathWithLaneId & path, const size_t first_index, const double wheel_base)
{
  PathSteeringDetails details;
  if (path.points.size() < 3 || first_index >= path.points.size()) {
    return details;
  }

  const auto curvatures = autoware::motion_utils::calcCurvature(path.points);
  double arclength = 0.0;
  const size_t begin = std::max<size_t>(1, first_index);
  for (size_t i = 1; i < path.points.size(); ++i) {
    arclength += autoware_utils::calc_distance2d(
      path.points.at(i - 1).point.pose.position, path.points.at(i).point.pose.position);
    if (i < begin || i >= curvatures.size() || !std::isfinite(curvatures.at(i))) {
      continue;
    }

    const double curvature = curvatures.at(i);
    if (!details.valid || std::abs(curvature) > details.maximum_abs_curvature) {
      details.valid = true;
      details.maximum_abs_curvature = std::abs(curvature);
      details.signed_curvature = curvature;
      details.equivalent_steering_angle_rad = std::atan(wheel_base * curvature);
      details.path_index = i;
      details.path_arclength = arclength;
      details.path_x = path.points.at(i).point.pose.position.x;
      details.path_y = path.points.at(i).point.pose.position.y;
    }
  }
  return details;
}

void logPathSteeringDiagnostics(
  const rclcpp::Logger & logger, const char * const stage, const PathWithLaneId & path,
  const size_t first_index, const double wheel_base)
{
  const auto details = calculatePathSteeringDetails(path, first_index, wheel_base);
  if (!details.valid) {
    RCLCPP_INFO(
      logger, "[DEBUG-SA-STEER] stage=%s path_points=%zu metrics=unavailable first_index=%zu",
      stage, path.points.size(), first_index);
    return;
  }

  RCLCPP_INFO(
    logger,
    "[DEBUG-SA-STEER] stage=%s path_points=%zu first_index=%zu max_abs_curvature=%.6f "
    "signed_curvature=%.6f equivalent_front_wheel_angle_rad=%.6f "
    "equivalent_front_wheel_angle_deg=%.3f max_index=%zu path_arclength=%.3f "
    "max_point=(%.3f,%.3f) wheel_base=%.3f",
    stage, path.points.size(), first_index, details.maximum_abs_curvature, details.signed_curvature,
    details.equivalent_steering_angle_rad, details.equivalent_steering_angle_rad * 180.0 / M_PI,
    details.path_index, details.path_arclength, details.path_x, details.path_y, wheel_base);
}

void logBoundaryClearanceDiagnostics(
  const rclcpp::Logger & logger, const char * const stage, const InfeasibleReason result,
  const double minimum_clearance, const double required_margin,
  const SimpleAvoidanceBoundaryClearanceDetails & details)
{
  RCLCPP_INFO(
    logger,
    "[DEBUG-SA-STEER] stage=%s result=%s minimum_boundary_clearance=%.3f "
    "required_margin=%.3f clearance_shortfall=%.3f boundary_side=%s path_index=%zu "
    "nearest_footprint_vertex=(%.3f,%.3f) footprint_vertices=%zu",
    stage, toString(result), minimum_clearance, required_margin,
    std::max(0.0, required_margin - minimum_clearance),
    details.valid ? details.side.c_str() : "none", details.valid ? details.path_index : 0U,
    details.nearest_footprint_vertex.x(), details.nearest_footprint_vertex.y(),
    details.area_vertices.size());

  if (!details.valid) {
    return;
  }
  for (size_t i = 0; i < details.area_vertices.size(); ++i) {
    const auto & vertex = details.area_vertices.at(i);
    RCLCPP_INFO(
      logger, "[DEBUG-SA-STEER] stage=%s footprint_vertex[%zu]=(%.3f,%.3f)", stage, i, vertex.x(),
      vertex.y());
  }
}

template <class Points>
autoware_utils::LineString2d makeLineString(const Points & points)
{
  autoware_utils::LineString2d line;
  for (const auto & point : points) {
    line.emplace_back(point.x, point.y);
  }
  return line;
}

struct OriginalRoadBoundaries
{
  autoware_utils::LineString2d left;
  autoware_utils::LineString2d right;
  bool from_lanelets{false};
};

void appendLaneletBoundary(
  autoware_utils::LineString2d & output, const lanelet::ConstLineString3d & boundary)
{
  constexpr double duplicate_point_tolerance = 1.0e-3;
  for (const auto & point : boundary) {
    const autoware_utils::Point2d converted{point.x(), point.y()};
    if (
      output.empty() ||
      std::hypot(output.back().x() - converted.x(), output.back().y() - converted.y()) >
        duplicate_point_tolerance) {
      output.push_back(converted);
    }
  }
}

std::optional<OriginalRoadBoundaries> makeOriginalRoadBoundaries(
  const lanelet::ConstLanelets & lanelets, const lanelet::ConstLanelets & adjacent_lanelets,
  const std::optional<bool> adjacent_lane_is_left, const PathWithLaneId & path)
{
  OriginalRoadBoundaries boundaries;
  if (!lanelets.empty()) {
    for (const auto & source : lanelets) {
      auto left = source.leftBound();
      auto right = source.rightBound();
      for (const auto & neighbor : adjacent_lanelets) {
        if (adjacent_lane_is_left == true && neighbor.rightBound().id() == left.id()) {
          left = neighbor.leftBound();
          break;
        }
        if (adjacent_lane_is_left == false && neighbor.leftBound().id() == right.id()) {
          right = neighbor.rightBound();
          break;
        }
      }
      appendLaneletBoundary(boundaries.left, left);
      appendLaneletBoundary(boundaries.right, right);
    }
    boundaries.from_lanelets = true;
  } else {
    // Unit tests and isolated module users may not have a RouteHandler. This fallback is only
    // accepted when the caller explicitly supplies both bounds. In the production planner the
    // lanelet-derived bounds above are authoritative and cannot be drivable-area-expanded here.
    boundaries.left = makeLineString(path.left_bound);
    boundaries.right = makeLineString(path.right_bound);
  }

  if (boundaries.left.size() < 2 || boundaries.right.size() < 2) {
    return std::nullopt;
  }
  return boundaries;
}

void extendLineStringEnds(autoware_utils::LineString2d & line, const double distance)
{
  if (line.size() < 2) {
    return;
  }
  const auto extend_from = [distance](
                             const autoware_utils::Point2d & end,
                             const autoware_utils::Point2d & neighbor) {
    const double dx = end.x() - neighbor.x();
    const double dy = end.y() - neighbor.y();
    const double norm = std::hypot(dx, dy);
    if (norm < 1.0e-6) {
      return end;
    }
    return autoware_utils::Point2d{end.x() + distance * dx / norm, end.y() + distance * dy / norm};
  };
  line.front() = extend_from(line.front(), line.at(1));
  line.back() = extend_from(line.back(), line.at(line.size() - 2));
}

std::optional<autoware_utils::Polygon2d> makeLaneCorridor(
  autoware_utils::LineString2d left_bound, autoware_utils::LineString2d right_bound,
  const double longitudinal_extension)
{
  if (left_bound.size() < 2 || right_bound.size() < 2) {
    return std::nullopt;
  }
  extendLineStringEnds(left_bound, longitudinal_extension);
  extendLineStringEnds(right_bound, longitudinal_extension);

  autoware_utils::Polygon2d corridor;
  for (const auto & point : left_bound) {
    corridor.outer().push_back(point);
  }
  for (auto itr = right_bound.rbegin(); itr != right_bound.rend(); ++itr) {
    corridor.outer().push_back(*itr);
  }
  corridor.outer().push_back(corridor.outer().front());
  boost::geometry::correct(corridor);
  if (!boost::geometry::is_valid(corridor)) {
    return std::nullopt;
  }
  return corridor;
}

template <class PathPoints>
bool isOnDrivableSide(
  const autoware_utils::Polygon2d & area, const autoware_utils::LineString2d & bound,
  const PathPoints & reference_points)
{
  if (bound.size() < 2 || reference_points.empty()) {
    return false;
  }

  for (const auto & point : area.outer()) {
    size_t nearest_segment_index = 0;
    double nearest_segment_distance = std::numeric_limits<double>::max();
    for (size_t i = 1; i < bound.size(); ++i) {
      const autoware_utils::Segment2d segment{bound.at(i - 1), bound.at(i)};
      const double distance = boost::geometry::distance(point, segment);
      if (distance < nearest_segment_distance) {
        nearest_segment_distance = distance;
        nearest_segment_index = i - 1;
      }
    }

    const auto & segment_start = bound.at(nearest_segment_index);
    const auto & segment_end = bound.at(nearest_segment_index + 1);
    const autoware_utils::Segment2d segment{segment_start, segment_end};
    const auto cross_product = [&](const autoware_utils::Point2d & candidate) {
      return (segment_end.x() - segment_start.x()) * (candidate.y() - segment_start.y()) -
             (segment_end.y() - segment_start.y()) * (candidate.x() - segment_start.x());
    };

    double reference_side = 0.0;
    double nearest_reference_distance = std::numeric_limits<double>::max();
    for (const auto & reference_point : reference_points) {
      const autoware_utils::Point2d candidate{
        reference_point.point.pose.position.x, reference_point.point.pose.position.y};
      const double distance = boost::geometry::distance(candidate, segment);
      if (distance < nearest_reference_distance) {
        nearest_reference_distance = distance;
        reference_side = cross_product(candidate);
      }
    }
    constexpr double side_tolerance = 1.0e-6;
    if (
      std::abs(reference_side) <= side_tolerance ||
      cross_product(point) * reference_side <= side_tolerance) {
      return false;
    }
  }
  return true;
}

double getObjectHalfWidth(const autoware_perception_msgs::msg::Shape & shape)
{
  if (shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX) {
    return shape.dimensions.y / 2.0;
  }
  if (shape.type == autoware_perception_msgs::msg::Shape::CYLINDER) {
    return shape.dimensions.x / 2.0;
  }
  return 0.5;
}

double getObjectHalfLength(const autoware_perception_msgs::msg::Shape & shape)
{
  if (shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX) {
    return shape.dimensions.x / 2.0;
  }
  if (shape.type == autoware_perception_msgs::msg::Shape::CYLINDER) {
    return shape.dimensions.x / 2.0;
  }
  return 0.5;
}

bool isObjectOverlappingLanelets(
  const autoware_perception_msgs::msg::PredictedObject & object,
  const lanelet::ConstLanelets & lanelets)
{
  return std::any_of(lanelets.begin(), lanelets.end(), [&](const auto & lanelet) {
    return utils::path_safety_checker::isPolygonOverlapLanelet(
      object, lanelet.polygon2d().basicPolygon());
  });
}

std::vector<autoware_utils::Point2d> collectClippedVerticesInLanelets(
  const autoware_utils::Polygon2d & raw_footprint, const lanelet::ConstLanelets & lanelets)
{
  std::vector<autoware_utils::Point2d> result;
  if (lanelets.empty()) {
    return result;
  }

  autoware_utils::Polygon2d footprint = raw_footprint;
  boost::geometry::correct(footprint);
  if (!boost::geometry::is_valid(footprint)) {
    return result;
  }

  for (const auto & ll : lanelets) {
    autoware_utils::Polygon2d lane_poly;
    for (const auto & p : ll.polygon2d().basicPolygon()) {
      lane_poly.outer().emplace_back(p.x(), p.y());
    }
    boost::geometry::correct(lane_poly);
    if (!boost::geometry::is_valid(lane_poly)) {
      continue;
    }
    std::vector<autoware_utils::Polygon2d> clipped;
    boost::geometry::intersection(footprint, lane_poly, clipped);
    for (const auto & poly : clipped) {
      for (const auto & v : poly.outer()) {
        result.push_back(v);
      }
    }
  }
  return result;
}

void logNoTargetDiagnosisDetails(
  const rclcpp::Logger & logger, rclcpp::Clock & clock, const char * prefix,
  const NoTargetDiagnosis & d, const SimpleAvoidanceParameters & parameters,
  const size_t reference_path_points, const int throttle_ms)
{
  if (d.precondition == NoTargetPrecondition::NO_DYNAMIC_OBJECT) {
    RCLCPP_WARN_THROTTLE(
      logger, clock, throttle_ms,
      "[SIMPLE_AVOIDANCE] %s | precondition=%s (planner has no perception input yet)", prefix,
      toString(d.precondition));
    return;
  }

  if (d.precondition == NoTargetPrecondition::EMPTY_REFERENCE_PATH) {
    RCLCPP_WARN_THROTTLE(
      logger, clock, throttle_ms, "[SIMPLE_AVOIDANCE] %s | precondition=%s ref_path_pts=%zu",
      prefix, toString(d.precondition), reference_path_points);
    return;
  }

  if (d.precondition == NoTargetPrecondition::EMPTY_CURRENT_LANELETS) {
    RCLCPP_WARN_THROTTLE(
      logger, clock, throttle_ms,
      "[SIMPLE_AVOIDANCE] %s | precondition=%s objects=%zu ref_path_pts=%zu", prefix,
      toString(d.precondition), d.total_objects, reference_path_points);
    return;
  }

  if (!d.has_nearest_rejection) {
    RCLCPP_WARN_THROTTLE(
      logger, clock, throttle_ms,
      "[SIMPLE_AVOIDANCE] %s | objects=%zu rejected: moving=%zu out_of_lane=%zu lon_range=%zu "
      "no_overlap=%zu infeasible_no_room=%zu infeasible_distance=%zu | ref_path_pts=%zu",
      prefix, d.total_objects, d.rejected_moving, d.rejected_out_of_lane, d.rejected_longitudinal,
      d.rejected_no_overlap, d.rejected_no_room, d.rejected_insufficient_distance,
      reference_path_points);
    return;
  }

  switch (d.nearest_reject_reason) {
    case TargetRejectReason::MOVING:
      RCLCPP_WARN_THROTTLE(
        logger, clock, throttle_ms,
        "[SIMPLE_AVOIDANCE] %s | objects=%zu rejected: moving=%zu out_of_lane=%zu lon_range=%zu "
        "no_overlap=%zu | nearest_rejected uuid=%s reason=%s speed=%.2f th=%.2f "
        "(exceeds by %.2fm/s) pos=(%.2f,%.2f) lon=%.2fm lat=%.2fm",
        prefix, d.total_objects, d.rejected_moving, d.rejected_out_of_lane, d.rejected_longitudinal,
        d.rejected_no_overlap, d.nearest_uuid.c_str(), toString(d.nearest_reject_reason),
        d.nearest_speed, parameters.th_moving_speed, d.nearest_shortfall, d.nearest_obj_x,
        d.nearest_obj_y, d.nearest_lon, d.nearest_lat);
      return;
    case TargetRejectReason::OUT_OF_LANE:
      RCLCPP_WARN_THROTTLE(
        logger, clock, throttle_ms,
        "[SIMPLE_AVOIDANCE] %s | objects=%zu rejected: moving=%zu out_of_lane=%zu lon_range=%zu "
        "no_overlap=%zu | nearest_rejected uuid=%s reason=%s pos=(%.2f,%.2f) lon=%.2fm lat=%.2fm "
        "(not in current route lanelet)",
        prefix, d.total_objects, d.rejected_moving, d.rejected_out_of_lane, d.rejected_longitudinal,
        d.rejected_no_overlap, d.nearest_uuid.c_str(), toString(d.nearest_reject_reason),
        d.nearest_obj_x, d.nearest_obj_y, d.nearest_lon, d.nearest_lat);
      return;
    case TargetRejectReason::LONGITUDINAL:
      RCLCPP_WARN_THROTTLE(
        logger, clock, throttle_ms,
        "[SIMPLE_AVOIDANCE] %s | objects=%zu rejected: moving=%zu out_of_lane=%zu lon_range=%zu "
        "no_overlap=%zu | nearest_rejected uuid=%s reason=%s lon=%.2fm allowed=[%.2f,%.2f]m "
        "shortfall=%.2fm pos=(%.2f,%.2f) lat=%.2fm",
        prefix, d.total_objects, d.rejected_moving, d.rejected_out_of_lane, d.rejected_longitudinal,
        d.rejected_no_overlap, d.nearest_uuid.c_str(), toString(d.nearest_reject_reason),
        d.nearest_lon, parameters.min_forward_distance, parameters.max_forward_distance,
        d.nearest_shortfall, d.nearest_obj_x, d.nearest_obj_y, d.nearest_lat);
      return;
    case TargetRejectReason::NO_OVERLAP:
      RCLCPP_WARN_THROTTLE(
        logger, clock, throttle_ms,
        "[SIMPLE_AVOIDANCE] %s | objects=%zu rejected: moving=%zu out_of_lane=%zu lon_range=%zu "
        "no_overlap=%zu | nearest_rejected uuid=%s reason=%s overlap=%.2fm threshold=%.2fm "
        "(need overlap < threshold, short by %.2fm lateral) pos=(%.2f,%.2f) lon=%.2fm lat=%.2fm",
        prefix, d.total_objects, d.rejected_moving, d.rejected_out_of_lane, d.rejected_longitudinal,
        d.rejected_no_overlap, d.nearest_uuid.c_str(), toString(d.nearest_reject_reason),
        d.nearest_overlap, d.nearest_threshold, d.nearest_shortfall, d.nearest_obj_x,
        d.nearest_obj_y, d.nearest_lon, d.nearest_lat);
      return;
    case TargetRejectReason::NO_ROOM:
      RCLCPP_WARN_THROTTLE(
        logger, clock, throttle_ms,
        "[SIMPLE_AVOIDANCE] %s | objects=%zu infeasible_no_room=%zu infeasible_distance=%zu | "
        "nearest_rejected uuid=%s reason=%s lon=%.2fm lat=%.2fm "
        "required_clearance=%.2fm max_shift_length=%.2fm remaining_gap=%.2fm "
        "(target excluded; obstacle_stop remains responsible for stopping)",
        prefix, d.total_objects, d.rejected_no_room, d.rejected_insufficient_distance,
        d.nearest_uuid.c_str(), toString(d.nearest_reject_reason), d.nearest_lon, d.nearest_lat,
        d.nearest_threshold, parameters.max_shift_length, d.nearest_shortfall);
      return;
    case TargetRejectReason::INSUFFICIENT_DISTANCE:
      RCLCPP_WARN_THROTTLE(
        logger, clock, throttle_ms,
        "[SIMPLE_AVOIDANCE] %s | objects=%zu infeasible_no_room=%zu infeasible_distance=%zu | "
        "nearest_rejected uuid=%s reason=%s lon=%.2fm object_half_length=%.2fm "
        "required_before_front=%.2fm transition=%.2fm dist_to_avoid_start=%.2fm "
        "dist_to_shift_end=%.2fm dist_to_obstacle=%.2fm "
        "(target excluded; obstacle_stop remains responsible for stopping)",
        prefix, d.total_objects, d.rejected_no_room, d.rejected_insufficient_distance,
        d.nearest_uuid.c_str(), toString(d.nearest_reject_reason), d.nearest_lon,
        d.nearest_object_half_length, d.nearest_threshold, d.nearest_transition_distance,
        d.nearest_dist_to_avoid_start, d.nearest_dist_to_shift_end, d.nearest_dist_to_obstacle);
      return;
    default:
      return;
  }
}

void logPassThroughDetails(
  const rclcpp::Logger & logger, rclcpp::Clock & clock, const InfeasibleReason reason,
  const PassThroughDebugInfo & debug_info, const SimpleAvoidanceParameters & parameters,
  const double ego_half_width)
{
  switch (reason) {
    case InfeasibleReason::NO_TARGET: {
      if (!debug_info.no_target.has_value()) {
        RCLCPP_WARN_THROTTLE(
          logger, clock, 1000, "[SIMPLE_AVOIDANCE] pass-through reason=%s (no object data)",
          toString(reason));
        return;
      }
      logNoTargetDiagnosisDetails(
        logger, clock, "pass-through reason=no_target", *debug_info.no_target, parameters,
        debug_info.reference_path_points, 1000);
      return;
    }
    case InfeasibleReason::NO_ROOM: {
      if (!debug_info.shift.has_value() || !debug_info.target.has_value()) {
        RCLCPP_WARN_THROTTLE(
          logger, clock, 1000, "[SIMPLE_AVOIDANCE] pass-through reason=%s", toString(reason));
        return;
      }
      const auto & s = *debug_info.shift;
      const auto & t = *debug_info.target;
      RCLCPP_WARN_THROTTLE(
        logger, clock, 1000,
        "[SIMPLE_AVOIDANCE] pass-through reason=%s | target uuid=%s lon=%.2fm lat=%.2fm "
        "obj_hw=%.2fm | required_clearance=%.2fm (|lat|=%.2f+obj_hw=%.2f+ego_hw=%.2f+margin=%.2f) "
        "| "
        "max_shift_length=%.2fm requested_shift=%.2fm | remaining_gap=%.2fm (short by %.2fm "
        "lateral space)",
        toString(reason), t.uuid.c_str(), t.longitudinal_distance, t.lateral_offset,
        t.object_half_width, s.required_clearance, std::abs(t.lateral_offset), t.object_half_width,
        ego_half_width, parameters.lateral_margin, parameters.max_shift_length,
        s.requested_shift_length, s.remaining_gap, s.remaining_gap);
      return;
    }
    case InfeasibleReason::INSUFFICIENT_DISTANCE: {
      if (!debug_info.feasibility.has_value() || !debug_info.target.has_value()) {
        RCLCPP_WARN_THROTTLE(
          logger, clock, 1000, "[SIMPLE_AVOIDANCE] pass-through reason=%s", toString(reason));
        return;
      }
      const auto & f = *debug_info.feasibility;
      const auto & t = *debug_info.target;
      const double shortfall = f.dist_to_shift_end - f.dist_to_obstacle;
      RCLCPP_WARN_THROTTLE(
        logger, clock, 1000,
        "[SIMPLE_AVOIDANCE] pass-through reason=%s | target uuid=%s lon=%.2fm obj_hl=%.2fm | "
        "dist_to_avoid_start=%.2fm required_before_front=%.2fm | transition=%.2fm "
        "dist_to_shift_end=%.2fm | dist_to_obstacle=%.2fm (lon-obj_hl-margin) | "
        "shortfall=%.2fm | ego_speed=%.2fm/s jerk_distance=%.2fm",
        toString(reason), t.uuid.c_str(), t.longitudinal_distance, t.object_half_length,
        f.dist_to_avoid_start, f.required_start_distance_before_front, f.transition_distance,
        f.dist_to_shift_end, f.dist_to_obstacle, shortfall, f.ego_speed, f.jerk_distance);
      return;
    }
    case InfeasibleReason::PATH_GENERATION_FAILED: {
      const double shift_length =
        debug_info.shift.has_value() ? debug_info.shift->shift_length : 0.0;
      RCLCPP_WARN_THROTTLE(
        logger, clock, 1000,
        "[SIMPLE_AVOIDANCE] pass-through reason=%s | ref_path_pts=%zu shift_lines=%zu "
        "shift_length=%.2fm",
        toString(reason), debug_info.reference_path_points, debug_info.shift_lines_count,
        shift_length);
      return;
    }
    default:
      RCLCPP_WARN_THROTTLE(
        logger, clock, 1000, "[SIMPLE_AVOIDANCE] pass-through reason=%s", toString(reason));
      return;
  }
}

bool isConditionalStopReason(const InfeasibleReason reason)
{
  switch (reason) {
    case InfeasibleReason::TRAILER_COLLISION:
    case InfeasibleReason::ADJACENT_LANE_OCCUPIED:
    case InfeasibleReason::ARTICULATION_LIMIT:
      return true;
    default:
      return false;
  }
}
}  // namespace

SimpleAvoidanceModule::SimpleAvoidanceModule(
  const std::string & name, rclcpp::Node & node,
  const std::shared_ptr<SimpleAvoidanceParameters> & parameters,
  const std::shared_ptr<TrailerConfigurationStore> & trailer_configuration_store,
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> & rtc_interface_ptr_map,
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>> &
    objects_of_interest_marker_interface_ptr_map,
  const std::shared_ptr<PlanningFactorInterface> & planning_factor_interface)
: SceneModuleInterface{
    name, node, rtc_interface_ptr_map, objects_of_interest_marker_interface_ptr_map,
    planning_factor_interface},
  parameters_{parameters},
  trailer_configuration_store_{trailer_configuration_store},
  boundary_validation_cache_{std::make_shared<SimpleAvoidanceBoundaryValidationCache>()}
{
}

void SimpleAvoidanceModule::initVariables()
{
  reference_path_ = PathWithLaneId();
  current_lanelets_.clear();
  adjacent_lanelets_.clear();
  adjacent_lane_is_left_.reset();
  opposite_lane_borrowing_ = false;
  path_shifter_ = PathShifter{};
  prev_output_ = ShiftedPath{};
  active_target_.reset();
  committed_target_uncertain_ = false;
  committed_shift_ = 0.0;
  prepared_path_.reset();
  committed_source_lanelets_.clear();
  committed_adjacent_lanelets_.clear();
  committed_side_.reset();
  committed_opposite_ = false;
  initial_return_end_.reset();
  staged_first_uuid_.reset();
  extended_return_path_.reset();
  lifecycle_state_ = AvoidanceLifecycleState::IDLE;
  completion_stable_count_ = 0;
  ego_aligned_return_active_ = false;
  lateral_lag_started_.reset();
  path_generation_failure_started_.reset();
  unknown_opposite_confirm_counts_.clear();
  route_id_.reset();
  if (boundary_validation_cache_) {
    boundary_validation_cache_->context_valid = false;
    boundary_validation_cache_->path_result_valid = false;
  }
  debug_data_ = SimpleAvoidanceDebugData{};
  resetPathCandidate();
  resetPathReference();
}

void SimpleAvoidanceModule::clearAvoidanceStateForPassThrough()
{
  // A no-target result must not fall through to continueCommittedPath() or allow passThrough()
  // to reuse the previous shifted output. Keep reference_path_ intact because it belongs to the
  // current planning cycle and is still needed by the immediate upstream pass-through.
  path_shifter_ = PathShifter{};
  prev_output_ = ShiftedPath{};
  active_target_.reset();
  committed_target_uncertain_ = false;
  committed_shift_ = 0.0;
  prepared_path_.reset();
  committed_source_lanelets_.clear();
  committed_adjacent_lanelets_.clear();
  committed_side_.reset();
  committed_opposite_ = false;
  initial_return_end_.reset();
  staged_first_uuid_.reset();
  extended_return_path_.reset();
  lifecycle_state_ = AvoidanceLifecycleState::IDLE;
  completion_stable_count_ = 0;
  ego_aligned_return_active_ = false;
  lateral_lag_started_.reset();
  path_generation_failure_started_.reset();
  unknown_opposite_confirm_counts_.clear();
  debug_data_.path_shifter.reset();
  debug_data_.target.reset();
  debug_data_.last_reason = InfeasibleReason::NO_TARGET;
}

void SimpleAvoidanceModule::processOnEntry()
{
  lifecycle_state_ = AvoidanceLifecycleState::CANDIDATE;
  route_id_ = planner_data_->route_handler->getRouteUuid();
  active_trailer_configuration_ = trailer_configuration_store_->snapshot();
  RCLCPP_INFO(
    getLogger(), "[SIMPLE_AVOIDANCE] frozen trailer configuration: count=%zu",
    active_trailer_configuration_.geometries.size());
}

void SimpleAvoidanceModule::processOnExit()
{
  initVariables();
}

bool SimpleAvoidanceModule::isExecutionRequested() const
{
  if (getCurrentStatus() == ModuleStatus::RUNNING) {
    return true;
  }
  if (detectTarget().has_value()) {
    return true;
  }

  const auto diagnosis = diagnoseNoTarget();
  logNoTargetDiagnosisDetails(
    getLogger(), *clock_, "not requested (module idle)", diagnosis, *parameters_,
    reference_path_.points.size(), 2000);

  return false;
}

bool SimpleAvoidanceModule::canTransitSuccessState()
{
  if (!isCommittedOrReturning()) {
    return !active_target_.has_value();
  }
  if (reference_path_.points.size() < 2) {
    completion_stable_count_ = 0;
    return false;
  }

  const AvoidanceCompletionStatus status{
    active_target_.has_value(),
    active_target_.has_value() && isTargetPassed(*active_target_, *parameters_),
    !path_shifter_.getShiftLines().empty(),
    isEgoOnShiftLine(),
    path_shifter_.getBaseOffset(),
    getClosestShiftLength(prev_output_, getEgoPose().position),
    getEgoLateralOffsetToReference(),
    parameters_->lateral_execution_threshold};

  const auto index = planner_data_->findEgoIndex(reference_path_.points);
  const auto & reference_pose = reference_path_.points.at(index).point.pose;
  const double yaw_error = std::abs(
    std::remainder(
      tf2::getYaw(getEgoPose().orientation) - tf2::getYaw(reference_pose.orientation),
      2.0 * std::acos(-1.0)));
  // Low-speed campus driving: relax completion yaw tolerance to 15 deg and drop strict
  // source-lane polygon containment so slight heading/boundary offsets do not stall exit.
  constexpr double max_yaw_error = 0.2617993878;
  const bool complete = canCompleteAvoidance(status) && yaw_error <= max_yaw_error;
  completion_stable_count_ = complete ? completion_stable_count_ + 1 : 0;
  return completion_stable_count_ >= parameters_->completion_stable_count;
}

void SimpleAvoidanceModule::updateData()
{
  prepared_path_.reset();
  adjacent_lanelets_.clear();
  adjacent_lane_is_left_.reset();
  opposite_lane_borrowing_ = false;
  if (boundary_validation_cache_) {
    // planCandidate() and plan() may validate the same path in one BPP cycle. Keep the
    // immutable geometry context, but never carry a result into a new cycle.
    boundary_validation_cache_->path_result_valid = false;
  }

  if (route_id_ && *route_id_ != planner_data_->route_handler->getRouteUuid()) {
    if (isCommittedOrReturning()) {
      reference_path_ = PathWithLaneId{};
      return;
    }
    clearAvoidanceStateForPassThrough();
    route_id_ = planner_data_->route_handler->getRouteUuid();
  }

  if (getPreviousModuleOutput().path.points.size() < 2) {
    reference_path_ = PathWithLaneId{};
    return;
  }

  const auto & route_handler = planner_data_->route_handler;
  const auto & p = planner_data_->parameters;
  const auto reference_pose = planner_data_->self_odometry->pose.pose;

  // Do not carry a stale lanelet corridor into the next cycle. If the route handler cannot
  // resolve the current pose, boundary validation must fail closed instead of validating against
  // a lanelet sequence from an earlier pose.
  current_lanelets_.clear();
  lanelet::ConstLanelet current_lane;
  if (isCommittedOrReturning() && !committed_source_lanelets_.empty()) {
    current_lanelets_ = committed_source_lanelets_;
  } else if (route_handler->getClosestLaneletWithinRoute(reference_pose, &current_lane)) {
    current_lanelets_ = route_handler->getLaneletSequence(
      current_lane, reference_pose, p.backward_path_length, p.forward_path_length);
  }

  constexpr double resample_interval = 1.0;
  const auto backward_extended_path = extendBackwardLength(getPreviousModuleOutput().path);
  reference_path_ = utils::resamplePathWithSpline(backward_extended_path, resample_interval);

  // A short upstream trajectory cannot contain both shift lines and the post-obstacle return
  // line. Refresh only the geometric reference from the route when its forward coverage is
  // shorter than the maneuver requires; perception/object selection is unchanged.
  const double required_avoidance_length =
    parameters_->avoidance_start_distance_before_object_front +
    2.0 * parameters_->min_shifting_distance + parameters_->return_distance_after_object +
    parameters_->longitudinal_margin_before_object_front;
  const double current_forward_coverage = reference_path_.points.size() >= 2
                                            ? autoware::motion_utils::calcSignedArcLength(
                                                reference_path_.points, reference_pose.position,
                                                reference_path_.points.back().point.pose.position)
                                            : 0.0;
  if (
    current_forward_coverage < required_avoidance_length && !current_lanelets_.empty() &&
    route_handler) {
    const auto route_reference = utils::getCenterLinePath(
      *route_handler, current_lanelets_, reference_pose, p.backward_path_length,
      p.forward_path_length, p);
    const double route_forward_coverage = route_reference.points.size() >= 2
                                            ? autoware::motion_utils::calcSignedArcLength(
                                                route_reference.points, reference_pose.position,
                                                route_reference.points.back().point.pose.position)
                                            : 0.0;
    if (route_forward_coverage > current_forward_coverage) {
      reference_path_ = utils::resamplePathWithSpline(route_reference, resample_interval);
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 1000,
        "[SIMPLE_AVOIDANCE] short reference path extended from %.2fm to %.2fm required=%.2fm",
        current_forward_coverage, route_forward_coverage, required_avoidance_length);
    }
  }
  path_shifter_.setPath(reference_path_);

  const size_t nearest_idx = planner_data_->findEgoIndex(path_shifter_.getReferencePath().points);
  path_shifter_.removeBehindShiftLineAndSetBaseOffset(nearest_idx);

  const auto target = getActiveTargetOrHeldTarget();
  if (
    lifecycle_state_ == AvoidanceLifecycleState::CANDIDATE && !prev_output_.path.points.empty() &&
    isCommitmentDetected()) {
    lifecycle_state_ = AvoidanceLifecycleState::COMMITTED;
  }
  if (isCommittedOrReturning()) {
    adjacent_lanelets_ = committed_adjacent_lanelets_;
    adjacent_lane_is_left_ = committed_side_;
    opposite_lane_borrowing_ = committed_opposite_;
  } else if (
    target && active_trailer_configuration_.geometries.empty() &&
    std::abs(getEgoLateralOffsetToReference()) <= parameters_->lateral_execution_threshold) {
    prepareUnarticulatedPath(*target);
  }
}

std::optional<AvoidanceTarget> SimpleAvoidanceModule::detectTarget(
  const std::optional<std::string> & preferred_uuid, const bool use_hold_hysteresis) const
{
  if (!planner_data_->dynamic_object || reference_path_.points.empty()) {
    return std::nullopt;
  }

  const auto ego_pos = planner_data_->self_odometry->pose.pose.position;
  const double ego_half_width = planner_data_->parameters.vehicle_width / 2.0;

  std::optional<AvoidanceTarget> nearest_target;
  std::optional<AvoidanceTarget> spatially_matched_target;
  double min_longitudinal = std::numeric_limits<double>::max();
  double min_association_distance = std::numeric_limits<double>::max();
  constexpr double position_threshold = 1.5;

  for (const auto & object : planner_data_->dynamic_object->objects) {
    const auto uuid = autoware_utils_uuid::to_hex_string(object.object_id);
    const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
    const double speed = std::hypot(
      object.kinematics.initial_twist_with_covariance.twist.linear.x,
      object.kinematics.initial_twist_with_covariance.twist.linear.y);
    const double object_half_width = getObjectHalfWidth(object.shape);
    const double object_half_length = getObjectHalfLength(object.shape);
    const bool uuid_match = preferred_uuid.has_value() && uuid == *preferred_uuid;
    double association_distance = std::numeric_limits<double>::max();
    bool spatial_match = false;
    if (preferred_uuid.has_value() && active_target_.has_value()) {
      const auto & previous_position = active_target_->pose.position;
      association_distance =
        std::hypot(previous_position.x - pose.position.x, previous_position.y - pose.position.y);
      const bool dimensions_match =
        std::abs(active_target_->object_half_width - object_half_width) <= 1.0 &&
        std::abs(active_target_->object_half_length - object_half_length) <= 1.0;
      spatial_match = association_distance < position_threshold && dimensions_match;
    }
    const bool associated_with_active_target = uuid_match || spatial_match;
    if (speed >= parameters_->th_moving_speed && !associated_with_active_target) {
      continue;
    }
    if (speed >= parameters_->th_moving_speed && associated_with_active_target) {
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 1000,
        "[SIMPLE_AVOIDANCE] retain associated target despite velocity spike uuid=%s speed=%.2fm/s",
        uuid.c_str(), speed);
    }

    if (!current_lanelets_.empty() && !isObjectOverlappingLanelets(object, current_lanelets_)) {
      continue;
    }

    double min_lon = std::numeric_limits<double>::infinity();
    double max_lon = -min_lon;
    double min_lat = min_lon;
    double max_lat = max_lon;
    const auto footprint = autoware_utils::to_polygon2d(object);
    const auto clipped_vertices = collectClippedVerticesInLanelets(footprint, current_lanelets_);
    auto ref_point = pose.position;
    if (!clipped_vertices.empty()) {
      double sx = 0.0;
      double sy = 0.0;
      for (const auto & v : clipped_vertices) {
        sx += v.x();
        sy += v.y();
      }
      ref_point.x = sx / static_cast<double>(clipped_vertices.size());
      ref_point.y = sy / static_cast<double>(clipped_vertices.size());
    }
    const auto nearest_seg_idx =
      autoware::motion_utils::findNearestSegmentIndex(reference_path_.points, ref_point);
    const auto project_vertex = [&](const autoware_utils::Point2d & vertex) {
      auto point = pose.position;
      point.x = vertex.x();
      point.y = vertex.y();
      const auto lon =
        autoware::motion_utils::calcSignedArcLength(reference_path_.points, ego_pos, point);
      const auto lat =
        autoware::motion_utils::calcLateralOffset(reference_path_.points, point, nearest_seg_idx);
      min_lon = std::min(min_lon, lon);
      max_lon = std::max(max_lon, lon);
      min_lat = std::min(min_lat, lat);
      max_lat = std::max(max_lat, lat);
    };
    if (!clipped_vertices.empty()) {
      for (const auto & vertex : clipped_vertices) {
        project_vertex(vertex);
      }
    } else {
      for (const auto & vertex : footprint.outer()) {
        project_vertex(vertex);
      }
    }
    if (
      !std::isfinite(min_lon) || !std::isfinite(max_lon) || !std::isfinite(min_lat) ||
      !std::isfinite(max_lat)) {
      continue;
    }
    const double longitudinal_distance = 0.5 * (min_lon + max_lon);
    if (
      !uuid_match && !spatial_match &&
      (max_lon < parameters_->min_forward_distance ||
       min_lon > parameters_->max_forward_distance)) {
      continue;
    }
    const double lateral_offset = 0.5 * (min_lat + max_lat);
    const double projected_half_width = 0.5 * (max_lat - min_lat);
    const double hysteresis =
      use_hold_hysteresis ? parameters_->target_hold_lateral_hysteresis : 0.0;
    if (!isTargetWithinOverlap(
          lateral_offset, projected_half_width, ego_half_width, parameters_->lateral_margin,
          hysteresis)) {
      continue;
    }

    AvoidanceTarget target;
    target.pose = pose;
    target.longitudinal_distance = longitudinal_distance;
    target.lateral_offset = lateral_offset;
    target.object_half_width = projected_half_width;
    target.object_half_length = 0.5 * (max_lon - min_lon);
    target.longitudinal_center_offset =
      longitudinal_distance -
      autoware::motion_utils::calcSignedArcLength(reference_path_.points, ego_pos, pose.position);
    target.uuid = uuid;
    target.last_seen = clock_->now();
    target.speed = speed;

    if (preferred_uuid.has_value()) {
      // Keep the same association order as static_obstacle_avoidance::updateStoredObjects():
      // UUID first, then a position-distance fallback for tracker UUID changes.
      if (uuid_match) {
        return target;
      }
      if (spatial_match && association_distance < min_association_distance) {
        spatially_matched_target = target;
        min_association_distance = association_distance;
      }
      continue;
    }

    if (longitudinal_distance < min_longitudinal) {
      nearest_target = target;
      min_longitudinal = longitudinal_distance;
    }
  }

  if (preferred_uuid.has_value() && spatially_matched_target.has_value()) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] target UUID changed old=%s new=%s; associated by position distance=%.2fm",
      preferred_uuid->c_str(), spatially_matched_target->uuid.c_str(), min_association_distance);
    return spatially_matched_target;
  }

  if (preferred_uuid.has_value()) {
    // Once a target is active, never silently replace it with an unrelated nearest object. The
    // caller will hold the last stable target and decide whether to continue or stop safely.
    return std::nullopt;
  }

  return nearest_target;
}

std::optional<AvoidanceTarget> SimpleAvoidanceModule::updateTargetMetrics(
  const AvoidanceTarget & target) const
{
  if (reference_path_.points.empty()) {
    return std::nullopt;
  }

  auto updated = target;
  const auto ego_pos = planner_data_->self_odometry->pose.pose.position;
  const auto nearest_seg_idx =
    autoware::motion_utils::findNearestSegmentIndex(reference_path_.points, target.pose.position);
  updated.longitudinal_distance = autoware::motion_utils::calcSignedArcLength(
                                    reference_path_.points, ego_pos, target.pose.position) +
                                  target.longitudinal_center_offset;
  updated.lateral_offset = autoware::motion_utils::calcLateralOffset(
    reference_path_.points, target.pose.position, nearest_seg_idx);
  return updated;
}

std::optional<AvoidanceTarget> SimpleAvoidanceModule::getActiveTargetOrHeldTarget()
{
  const auto now = clock_->now();
  committed_target_uncertain_ = false;
  const auto acquire_next_target = [this]() -> std::optional<AvoidanceTarget> {
    if (auto target = detectTarget()) {
      active_target_ = target;
      debug_data_.target = active_target_;
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 1000,
        "[SIMPLE_AVOIDANCE] active target locked uuid=%s lon=%.2fm lat=%.2fm",
        active_target_->uuid.c_str(), active_target_->longitudinal_distance,
        active_target_->lateral_offset);
      return active_target_;
    }
    return std::nullopt;
  };

  if (!active_target_.has_value()) {
    return isCommittedOrReturning() ? std::nullopt : acquire_next_target();
  }

  const auto observed = detectTarget(active_target_->uuid, true);
  if (const auto & target = observed) {
    active_target_ = target;
    debug_data_.target = active_target_;
  } else if (auto updated = updateTargetMetrics(*active_target_)) {
    active_target_ = updated;
  }

  if (!isCommittedOrReturning()) {
    if (const auto nearest = detectTarget(); nearest && nearest->uuid != active_target_->uuid) {
      const double nearest_front = nearest->longitudinal_distance - nearest->object_half_length;
      const double active_front =
        active_target_->longitudinal_distance - active_target_->object_half_length;
      if (nearest_front + 0.5 < active_front) {
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 1000,
          "[SIMPLE_AVOIDANCE] switched active target to nearer obstacle old=%s(front=%.2fm) "
          "new=%s(front=%.2fm)",
          active_target_->uuid.c_str(), active_front, nearest->uuid.c_str(), nearest_front);
        active_target_ = nearest;
        debug_data_.target = active_target_;
        return active_target_;
      }
    }
  }

  if (
    active_target_->longitudinal_distance + active_target_->object_half_length +
      std::max(0.0, planner_data_->parameters.base_link2rear) <
    0.0) {
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 2000, "[SIMPLE_AVOIDANCE] active target passed uuid=%s lon=%.2fm",
      active_target_->uuid.c_str(), active_target_->longitudinal_distance);
    active_target_.reset();
    debug_data_.target.reset();
    return isCommittedOrReturning() ? std::nullopt : acquire_next_target();
  }

  if (
    observed ||
    !isTargetHoldExpired(*active_target_, now, parameters_->target_lost_time_threshold)) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] target temporarily lost but held uuid=%s lon=%.2fm lat=%.2fm "
      "last_seen_age=%.2fs threshold=%.2fs",
      active_target_->uuid.c_str(), active_target_->longitudinal_distance,
      active_target_->lateral_offset, (now - active_target_->last_seen).seconds(),
      parameters_->target_lost_time_threshold);
    return active_target_;
  }

  RCLCPP_WARN_THROTTLE(
    getLogger(), *clock_, 1000,
    "[SIMPLE_AVOIDANCE] target hold expired uuid=%s last_seen_age=%.2fs threshold=%.2fs",
    active_target_->uuid.c_str(), (now - active_target_->last_seen).seconds(),
    parameters_->target_lost_time_threshold);
  if (isCommittedOrReturning()) {
    const double actual_offset = getEgoLateralOffsetToReference();
    if (std::abs(actual_offset) <= parameters_->lateral_execution_threshold) {
      RCLCPP_INFO(
        getLogger(),
        "[SIMPLE_AVOIDANCE] target expired in source lane (actual_offset=%.2fm), resetting to IDLE",
        actual_offset);
      clearAvoidanceStateForPassThrough();
      return acquire_next_target();
    }
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] target expired while laterally offset (actual_offset=%.2fm, lon=%.2fm); "
      "keeping last known geometry until passed",
      actual_offset, active_target_->longitudinal_distance);
    return active_target_;
  }
  active_target_.reset();
  debug_data_.target.reset();
  return acquire_next_target();
}

bool SimpleAvoidanceModule::isEgoOnShiftLine() const
{
  const auto reference_path = path_shifter_.getReferencePath();
  if (reference_path.points.empty()) {
    return false;
  }
  const size_t ego_idx = planner_data_->findEgoIndex(reference_path.points);
  const auto shift_lines = path_shifter_.getShiftLines();
  return std::any_of(shift_lines.begin(), shift_lines.end(), [ego_idx](const auto & shift_line) {
    return shift_line.start_idx < ego_idx && ego_idx < shift_line.end_idx;
  });
}

NoTargetDiagnosis SimpleAvoidanceModule::diagnoseNoTarget() const
{
  NoTargetDiagnosis diagnosis;

  if (!planner_data_->dynamic_object) {
    diagnosis.precondition = NoTargetPrecondition::NO_DYNAMIC_OBJECT;
    return diagnosis;
  }

  if (reference_path_.points.empty()) {
    diagnosis.precondition = NoTargetPrecondition::EMPTY_REFERENCE_PATH;
    diagnosis.total_objects = planner_data_->dynamic_object->objects.size();
    return diagnosis;
  }

  if (current_lanelets_.empty()) {
    diagnosis.precondition = NoTargetPrecondition::EMPTY_CURRENT_LANELETS;
    diagnosis.total_objects = planner_data_->dynamic_object->objects.size();
    return diagnosis;
  }

  const auto ego_pos = planner_data_->self_odometry->pose.pose.position;
  const double ego_half_width = planner_data_->parameters.vehicle_width / 2.0;
  const double overlap_threshold = ego_half_width + parameters_->lateral_margin;

  diagnosis.total_objects = planner_data_->dynamic_object->objects.size();
  double min_rejected_lon = std::numeric_limits<double>::max();

  for (const auto & object : planner_data_->dynamic_object->objects) {
    const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
    const double speed = std::hypot(
      object.kinematics.initial_twist_with_covariance.twist.linear.x,
      object.kinematics.initial_twist_with_covariance.twist.linear.y);

    const auto uuid = autoware_utils_uuid::to_hex_string(object.object_id);
    const auto nearest_seg_idx =
      autoware::motion_utils::findNearestSegmentIndex(reference_path_.points, pose.position);
    const double longitudinal_distance =
      autoware::motion_utils::calcSignedArcLength(reference_path_.points, ego_pos, pose.position);
    const double lateral_offset = autoware::motion_utils::calcLateralOffset(
      reference_path_.points, pose.position, nearest_seg_idx);
    const double object_half_width = getObjectHalfWidth(object.shape);
    const double object_half_length = getObjectHalfLength(object.shape);
    const double overlap = std::abs(lateral_offset) - object_half_width;

    TargetRejectReason reject_reason{TargetRejectReason::MOVING};
    bool rejected = false;
    double threshold = 0.0;
    double shortfall = 0.0;
    double transition_distance = 0.0;
    double dist_to_avoid_start = 0.0;
    double dist_to_shift_end = 0.0;
    double dist_to_obstacle = 0.0;

    if (speed >= parameters_->th_moving_speed) {
      diagnosis.rejected_moving++;
      reject_reason = TargetRejectReason::MOVING;
      rejected = true;
      threshold = parameters_->th_moving_speed;
      shortfall = speed - threshold;
    } else if (
      !current_lanelets_.empty() && !isObjectOverlappingLanelets(object, current_lanelets_)) {
      diagnosis.rejected_out_of_lane++;
      reject_reason = TargetRejectReason::OUT_OF_LANE;
      rejected = true;
    } else if (
      longitudinal_distance < parameters_->min_forward_distance ||
      longitudinal_distance > parameters_->max_forward_distance) {
      diagnosis.rejected_longitudinal++;
      reject_reason = TargetRejectReason::LONGITUDINAL;
      rejected = true;
      if (longitudinal_distance < parameters_->min_forward_distance) {
        threshold = parameters_->min_forward_distance;
        shortfall = threshold - longitudinal_distance;
      } else {
        threshold = parameters_->max_forward_distance;
        shortfall = longitudinal_distance - threshold;
      }
    } else if (overlap >= overlap_threshold) {
      diagnosis.rejected_no_overlap++;
      reject_reason = TargetRejectReason::NO_OVERLAP;
      rejected = true;
      threshold = overlap_threshold;
      shortfall = overlap - threshold;
    } else {
      AvoidanceTarget target;
      target.pose = pose;
      target.longitudinal_distance = longitudinal_distance;
      target.lateral_offset = lateral_offset;
      target.object_half_width = object_half_width;
      target.object_half_length = object_half_length;
      target.uuid = uuid;

      const auto shift_result = calcShiftLength(target, *parameters_, ego_half_width);
      if (shift_result.reason == InfeasibleReason::NO_ROOM) {
        diagnosis.rejected_no_room++;
        reject_reason = TargetRejectReason::NO_ROOM;
        rejected = true;
        threshold = parameters_->max_shift_length;
        shortfall = shift_result.remaining_gap;
      } else if (shift_result.reason == InfeasibleReason::NONE) {
        const double ego_speed = std::abs(planner_data_->self_odometry->twist.twist.linear.x);
        const auto feasibility_result =
          checkFeasibility(target, shift_result.shift_length, *parameters_, ego_speed);
        if (feasibility_result.reason == InfeasibleReason::INSUFFICIENT_DISTANCE) {
          diagnosis.rejected_insufficient_distance++;
          reject_reason = TargetRejectReason::INSUFFICIENT_DISTANCE;
          rejected = true;
          threshold = feasibility_result.required_start_distance_before_front;
          shortfall = std::max(
            -feasibility_result.dist_to_avoid_start,
            feasibility_result.dist_to_shift_end - feasibility_result.dist_to_obstacle);
          transition_distance = feasibility_result.transition_distance;
          dist_to_avoid_start = feasibility_result.dist_to_avoid_start;
          dist_to_shift_end = feasibility_result.dist_to_shift_end;
          dist_to_obstacle = feasibility_result.dist_to_obstacle;
        }
      }
    }

    if (rejected && longitudinal_distance < min_rejected_lon) {
      min_rejected_lon = longitudinal_distance;
      diagnosis.has_nearest_rejection = true;
      diagnosis.nearest_reject_reason = reject_reason;
      diagnosis.nearest_uuid = uuid;
      diagnosis.nearest_speed = speed;
      diagnosis.nearest_lon = longitudinal_distance;
      diagnosis.nearest_lat = lateral_offset;
      diagnosis.nearest_overlap = overlap;
      diagnosis.nearest_obj_x = pose.position.x;
      diagnosis.nearest_obj_y = pose.position.y;
      diagnosis.nearest_object_half_length = object_half_length;
      diagnosis.nearest_threshold = threshold;
      diagnosis.nearest_shortfall = shortfall;
      diagnosis.nearest_transition_distance = transition_distance;
      diagnosis.nearest_dist_to_avoid_start = dist_to_avoid_start;
      diagnosis.nearest_dist_to_shift_end = dist_to_shift_end;
      diagnosis.nearest_dist_to_obstacle = dist_to_obstacle;
    }
  }

  return diagnosis;
}

ShiftLineArray SimpleAvoidanceModule::buildShiftLines(
  const AvoidanceTarget & target, const double shift_length, const double extra_return_distance,
  const double minimum_transition_distance) const
{
  if (reference_path_.points.size() < 2) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] path_generation_failed stage=reference_path_insufficient points=%zu",
      reference_path_.points.size());
    return {};
  }
  const auto ego_speed = std::abs(planner_data_->self_odometry->twist.twist.linear.x);

  auto feasibility = checkFeasibility(target, shift_length, *parameters_, ego_speed);
  if (minimum_transition_distance > feasibility.transition_distance) {
    auto longer_transition = *parameters_;
    longer_transition.min_shifting_distance = minimum_transition_distance;
    feasibility = checkFeasibility(target, shift_length, longer_transition, ego_speed);
  }
  if (feasibility.reason != InfeasibleReason::NONE) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] buildShiftLines rejected infeasible transition reason=%s",
      toString(feasibility.reason));
    return {};
  }

  double dist_to_avoid_start =
    feasibility.dist_to_avoid_start - std::max(0.0, planner_data_->parameters.base_link2front);
  const double dist_to_avoid_end = dist_to_avoid_start + feasibility.transition_distance;
  if (dist_to_avoid_start < 0.0) {
    if (dist_to_avoid_end < parameters_->min_shifting_distance) {
      return {};
    }
    dist_to_avoid_start = 0.0;
  }
  const double effective_transition = dist_to_avoid_end - dist_to_avoid_start;
  const double dist_to_return_start = target.longitudinal_distance + target.object_half_length +
                                      std::max(0.0, planner_data_->parameters.base_link2rear) +
                                      parameters_->return_distance_after_object +
                                      extra_return_distance;
  const double dist_to_return_end = dist_to_return_start + feasibility.transition_distance;

  std::vector<double> arc(reference_path_.points.size(), 0.0);
  for (size_t i = 1; i < arc.size(); ++i) {
    arc[i] = arc[i - 1] + autoware_utils::calc_distance2d(
                            reference_path_.points[i - 1], reference_path_.points[i]);
  }
  const auto ego_arc = autoware::motion_utils::calcSignedArcLength(
    reference_path_.points, reference_path_.points.front().point.pose.position,
    getEgoPose().position);
  if (ego_arc + dist_to_return_end > arc.back()) {
    return {};
  }
  const auto index_at_or_after = [&](const double distance) {
    return static_cast<size_t>(
      std::lower_bound(arc.begin(), arc.end(), ego_arc + distance) - arc.begin());
  };
  const auto avoid_end_after = index_at_or_after(dist_to_avoid_end);
  if (avoid_end_after == 0 || avoid_end_after >= arc.size()) {
    return {};
  }
  const size_t avoid_end = arc[avoid_end_after] > ego_arc + dist_to_avoid_end + 1e-6
                             ? avoid_end_after - 1
                             : avoid_end_after;
  const auto start_it = std::upper_bound(
    arc.begin(), arc.end(), arc[avoid_end] - effective_transition + 1e-6);
  if (start_it == arc.begin()) {
    return {};
  }

  ShiftLine avoid_shift;
  avoid_shift.start_shift_length = getClosestShiftLength(prev_output_, getEgoPose().position);
  avoid_shift.end_shift_length = shift_length;
  avoid_shift.start_idx = static_cast<size_t>(start_it - arc.begin() - 1);
  avoid_shift.end_idx = avoid_end;
  avoid_shift.start = reference_path_.points.at(avoid_shift.start_idx).point.pose;
  avoid_shift.end = reference_path_.points.at(avoid_shift.end_idx).point.pose;

  ShiftLine return_shift;
  return_shift.start_shift_length = shift_length;
  return_shift.end_shift_length = 0.0;
  return_shift.start_idx = index_at_or_after(dist_to_return_start);
  if (return_shift.start_idx >= arc.size()) {
    return {};
  }
  return_shift.end_idx =
    index_at_or_after(arc[return_shift.start_idx] - ego_arc + feasibility.transition_distance);

  if (
    avoid_shift.start_idx >= avoid_shift.end_idx ||
    return_shift.start_idx >= return_shift.end_idx ||
    avoid_shift.end_idx > return_shift.start_idx ||
    return_shift.end_idx >= reference_path_.points.size()) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] path_generation_failed stage=shift_line_index_conflict "
      "avoid=[%zu,%zu] return=[%zu,%zu] points=%zu",
      avoid_shift.start_idx, avoid_shift.end_idx, return_shift.start_idx, return_shift.end_idx,
      reference_path_.points.size());
    return {};
  }
  return_shift.start = reference_path_.points.at(return_shift.start_idx).point.pose;
  return_shift.end = reference_path_.points.at(return_shift.end_idx).point.pose;

  return {avoid_shift, return_shift};
}

InfeasibleReason SimpleAvoidanceModule::validateVehicleRoadBoundaryLegacy(
  const PathWithLaneId & path) const
{
  if (path.points.empty()) {
    return InfeasibleReason::PATH_GENERATION_FAILED;
  }

  // The generated shifted path normally has no message-level bounds. When no RouteHandler is
  // available (for example in an isolated module test), use the upstream path that supplied the
  // geometry, not the generated path, as the explicit fallback boundary source.
  const auto & boundary_source_path =
    getPreviousModuleOutput().path.points.empty() ? path : getPreviousModuleOutput().path;
  const auto boundaries = makeOriginalRoadBoundaries(
    current_lanelets_, adjacent_lanelets_, adjacent_lane_is_left_, boundary_source_path);
  if (!boundaries.has_value()) {
    RCLCPP_ERROR_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] boundary unavailable: lanelets=%zu path_left=%zu path_right=%zu",
      current_lanelets_.size(), boundary_source_path.left_bound.size(),
      boundary_source_path.right_bound.size());
    return InfeasibleReason::BOUNDARY_UNAVAILABLE;
  }

  const auto & left_bound = boundaries->left;
  const auto & right_bound = boundaries->right;

  const auto vehicle_footprint = planner_data_->parameters.vehicle_info.createFootprint();
  const size_t ego_index = planner_data_->findEgoIndex(path.points);
  std::vector<autoware_utils::Polygon2d> footprints;
  const auto append_footprint = [&](const geometry_msgs::msg::Pose & pose) {
    autoware_utils::Polygon2d footprint;
    footprint.outer() =
      autoware_utils::transform_vector(vehicle_footprint, autoware_utils::pose2transform(pose));
    boost::geometry::correct(footprint);
    footprints.push_back(std::move(footprint));
  };
  append_footprint(path.points.at(ego_index).point.pose);
  constexpr double interpolation_distance = 0.1;
  constexpr double interpolation_angle = M_PI / 180.0;
  for (size_t i = ego_index + 1; i < path.points.size(); ++i) {
    const auto & previous_pose = path.points.at(i - 1).point.pose;
    const auto & current_pose = path.points.at(i).point.pose;
    const double distance = autoware_utils::calc_distance2d(previous_pose, current_pose);
    const auto & previous_orientation = previous_pose.orientation;
    const auto & current_orientation = current_pose.orientation;
    const double orientation_dot = std::abs(
      previous_orientation.x * current_orientation.x +
      previous_orientation.y * current_orientation.y +
      previous_orientation.z * current_orientation.z +
      previous_orientation.w * current_orientation.w);
    const double angle = 2.0 * std::acos(std::clamp(orientation_dot, 0.0, 1.0));
    const size_t interpolation_count = static_cast<size_t>(std::max(
      1.0, std::ceil(std::max(distance / interpolation_distance, angle / interpolation_angle))));
    for (size_t step = 1; step <= interpolation_count; ++step) {
      const double ratio = static_cast<double>(step) / static_cast<double>(interpolation_count);
      append_footprint(
        autoware_utils::calc_interpolated_pose(previous_pose, current_pose, ratio, false));
    }
  }

  std::vector<autoware_utils::Polygon2d> swept_areas;
  if (footprints.size() == 1) {
    swept_areas = footprints;
  } else {
    swept_areas.reserve(footprints.size() - 1);
    for (size_t i = 1; i < footprints.size(); ++i) {
      autoware_utils::MultiPoint2d combined;
      for (const auto & point : footprints.at(i - 1).outer()) {
        combined.push_back(point);
      }
      for (const auto & point : footprints.at(i).outer()) {
        combined.push_back(point);
      }
      autoware_utils::Polygon2d swept_area;
      boost::geometry::convex_hull(combined, swept_area);
      boost::geometry::correct(swept_area);
      swept_areas.push_back(std::move(swept_area));
    }
  }

  double longitudinal_extension = 1.0;
  for (const auto & point : vehicle_footprint) {
    longitudinal_extension = std::max(longitudinal_extension, std::hypot(point.x(), point.y()));
  }
  const auto corridor = makeLaneCorridor(left_bound, right_bound, longitudinal_extension);
  if (!corridor.has_value()) {
    RCLCPP_ERROR_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] boundary corridor unavailable: source=%s left=%zu right=%zu",
      boundaries->from_lanelets ? "lanelet" : "path", left_bound.size(), right_bound.size());
    return InfeasibleReason::BOUNDARY_UNAVAILABLE;
  }

  double minimum_boundary_clearance = std::numeric_limits<double>::max();
  for (const auto & swept_area : swept_areas) {
    const double left_clearance = boost::geometry::distance(swept_area, left_bound);
    const double right_clearance = boost::geometry::distance(swept_area, right_bound);
    minimum_boundary_clearance =
      std::min(minimum_boundary_clearance, std::min(left_clearance, right_clearance));
    if (
      boost::geometry::intersects(swept_area, left_bound) ||
      boost::geometry::intersects(swept_area, right_bound) ||
      left_clearance < parameters_->road_boundary_margin ||
      right_clearance < parameters_->road_boundary_margin ||
      !isOnDrivableSide(swept_area, left_bound, reference_path_.points) ||
      !isOnDrivableSide(swept_area, right_bound, reference_path_.points) ||
      !boost::geometry::covered_by(swept_area, *corridor)) {
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 1000,
        "[SIMPLE_AVOIDANCE] footprint outside original lane boundary: source=%s "
        "min_clearance=%.2fm required=%.2fm",
        boundaries->from_lanelets ? "lanelet" : "path", minimum_boundary_clearance,
        parameters_->road_boundary_margin);
      return InfeasibleReason::FOOTPRINT_OUT_OF_BOUNDARY;
    }
  }
  RCLCPP_DEBUG(
    getLogger(),
    "[SIMPLE_AVOIDANCE] original lane boundary validated: source=%s left=%zu right=%zu "
    "min_clearance=%.2fm required=%.2fm",
    boundaries->from_lanelets ? "lanelet" : "path", left_bound.size(), right_bound.size(),
    minimum_boundary_clearance, parameters_->road_boundary_margin);
  return InfeasibleReason::NONE;
}

InfeasibleReason SimpleAvoidanceModule::validateVehicleRoadBoundary(
  const PathWithLaneId & path) const
{
  if (path.points.empty()) {
    return InfeasibleReason::PATH_GENERATION_FAILED;
  }

  // Keep the old implementation as a correctness oracle. The optimized path only falls back to
  // it for malformed geometry or a boundary-near/intersecting swept area.
  if (!planner_data_ || !parameters_ || !boundary_validation_cache_) {
    return validateVehicleRoadBoundaryLegacy(path);
  }

  const auto boundary_source_path =
    getPreviousModuleOutput().path.points.empty() ? path : getPreviousModuleOutput().path;
  const auto boundaries = makeOriginalRoadBoundaries(
    current_lanelets_, adjacent_lanelets_, adjacent_lane_is_left_, boundary_source_path);
  if (!boundaries.has_value()) {
    return InfeasibleReason::BOUNDARY_UNAVAILABLE;
  }

  const auto vehicle_footprint = planner_data_->parameters.vehicle_info.createFootprint();
  const size_t ego_index = planner_data_->findEgoIndex(path.points);
  const double road_boundary_margin = std::max(0.0, parameters_->road_boundary_margin);
  const double interpolation_distance =
    std::max(0.05, parameters_->boundary_check_resample_interval);

  double longitudinal_extension = 1.0;
  double footprint_radius = 0.0;
  for (const auto & point : vehicle_footprint) {
    const double radius = std::hypot(point.x(), point.y());
    longitudinal_extension = std::max(longitudinal_extension, radius);
    footprint_radius = std::max(footprint_radius, radius);
  }

  auto & cache = *boundary_validation_cache_;
  std::uint64_t context_hash = hashLineString(boundaries->left);
  hashCombine(context_hash, hashLineString(boundaries->right));
  hashCombine(context_hash, static_cast<std::uint64_t>(boundaries->from_lanelets ? 1U : 0U));
  hashCombine(context_hash, road_boundary_margin);
  hashCombine(context_hash, hashFootprint(vehicle_footprint));
  hashCombine(context_hash, longitudinal_extension);
  hashCombine(
    context_hash, static_cast<std::uint64_t>(parameters_->publish_steering_diagnostics ? 1U : 0U));

  double context_build_ms = 0.0;
  if (!cache.context_valid || cache.context_hash != context_hash) {
    const auto context_build_start = std::chrono::steady_clock::now();
    const auto corridor =
      makeLaneCorridor(boundaries->left, boundaries->right, longitudinal_extension);
    if (!corridor.has_value()) {
      return InfeasibleReason::BOUNDARY_UNAVAILABLE;
    }

    cache.left_bound = boundaries->left;
    cache.right_bound = boundaries->right;
    cache.corridor = *corridor;
    cache.side_boundary_rtree.clear();
    cache.corridor_boundary_rtree.clear();
    insertLineSegments(cache.left_bound, cache.side_boundary_rtree);
    insertLineSegments(cache.right_bound, cache.side_boundary_rtree);
    insertLineSegments(cache.corridor.outer(), cache.corridor_boundary_rtree);
    cache.context_hash = context_hash;
    cache.context_valid = true;
    cache.path_result_valid = false;
    context_build_ms = std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - context_build_start)
                         .count();
  }

  const auto path_hash = hashPath(path, ego_index);
  if (
    cache.path_result_valid && cache.context_hash == context_hash && cache.path_hash == path_hash) {
    RCLCPP_DEBUG_THROTTLE(
      getLogger(), *clock_, 1000, "[SIMPLE_AVOIDANCE_BOUNDARY] cache hit path_pts=%zu result=%s",
      path.points.size(), toString(cache.path_result));
    if (parameters_->publish_steering_diagnostics) {
      logBoundaryClearanceDiagnostics(
        getLogger(), "boundary_validation_cache_hit", cache.path_result,
        cache.minimum_boundary_clearance, road_boundary_margin, cache.minimum_clearance_details);
    }
    return cache.path_result;
  }

  const auto validation_start = std::chrono::steady_clock::now();
  const auto cache_result = [&](
                              const InfeasibleReason result, const double minimum_clearance,
                              const size_t sampled_areas, const size_t fallback_count,
                              const SimpleAvoidanceBoundaryClearanceDetails & details) {
    cache.path_hash = path_hash;
    cache.path_result = result;
    cache.minimum_boundary_clearance = minimum_clearance;
    cache.minimum_clearance_details = details;
    cache.path_result_valid = true;
    const double run_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - validation_start)
        .count();
    RCLCPP_DEBUG_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE_BOUNDARY] optimized path_pts=%zu sampled_areas=%zu "
      "boundary_segments=%zu fallback=%zu min_clearance=%.3fm context_ms=%.3f run_ms=%.3f "
      "result=%s",
      path.points.size(), sampled_areas, cache.side_boundary_rtree.size(), fallback_count,
      minimum_clearance, context_build_ms, run_ms, toString(result));
    if (parameters_->publish_steering_diagnostics) {
      logBoundaryClearanceDiagnostics(
        getLogger(), "boundary_validation", result, minimum_clearance, road_boundary_margin,
        details);
    }
    return result;
  };

  auto make_footprint = [&](const geometry_msgs::msg::Pose & pose) {
    autoware_utils::Polygon2d footprint;
    footprint.outer() =
      autoware_utils::transform_vector(vehicle_footprint, autoware_utils::pose2transform(pose));
    boost::geometry::correct(footprint);
    return footprint;
  };

  double minimum_boundary_clearance = std::numeric_limits<double>::max();
  SimpleAvoidanceBoundaryClearanceDetails minimum_clearance_details;
  const auto first_footprint = make_footprint(path.points.at(ego_index).point.pose);
  if (
    !boost::geometry::covered_by(first_footprint, cache.corridor) ||
    hasSideBoundaryViolation(
      first_footprint, cache.side_boundary_rtree, road_boundary_margin, minimum_boundary_clearance,
      ego_index, cache.left_bound, cache.right_bound,
      parameters_->publish_steering_diagnostics ? &minimum_clearance_details : nullptr)) {
    return cache_result(
      InfeasibleReason::FOOTPRINT_OUT_OF_BOUNDARY, minimum_boundary_clearance, 0, 0,
      minimum_clearance_details);
  }

  const double rotation_error = footprint_radius * (1.0 - std::cos((M_PI / 180.0) * 0.5));
  const double refinement_band = std::max(0.05, rotation_error);
  constexpr double interpolation_angle = M_PI / 180.0;
  size_t sampled_areas = 0;
  size_t exact_fallback_count = 0;
  auto previous_footprint = first_footprint;

  for (size_t i = ego_index + 1; i < path.points.size(); ++i) {
    const auto & previous_pose = path.points.at(i - 1).point.pose;
    const auto & current_pose = path.points.at(i).point.pose;
    const double distance = autoware_utils::calc_distance2d(previous_pose, current_pose);
    const auto & previous_orientation = previous_pose.orientation;
    const auto & current_orientation = current_pose.orientation;
    const double orientation_dot = std::abs(
      previous_orientation.x * current_orientation.x +
      previous_orientation.y * current_orientation.y +
      previous_orientation.z * current_orientation.z +
      previous_orientation.w * current_orientation.w);
    const double angle = 2.0 * std::acos(std::clamp(orientation_dot, 0.0, 1.0));
    const size_t interpolation_count = static_cast<size_t>(std::max(
      1.0, std::ceil(std::max(distance / interpolation_distance, angle / interpolation_angle))));

    for (size_t step = 1; step <= interpolation_count; ++step) {
      const double ratio = static_cast<double>(step) / static_cast<double>(interpolation_count);
      auto current_footprint = make_footprint(
        autoware_utils::calc_interpolated_pose(previous_pose, current_pose, ratio, false));

      autoware_utils::MultiPoint2d combined;
      for (const auto & point : previous_footprint.outer()) {
        combined.push_back(point);
      }
      for (const auto & point : current_footprint.outer()) {
        combined.push_back(point);
      }
      autoware_utils::Polygon2d swept_area;
      boost::geometry::convex_hull(combined, swept_area);
      boost::geometry::correct(swept_area);
      ++sampled_areas;

      const bool side_violation = hasSideBoundaryViolation(
        swept_area, cache.side_boundary_rtree, road_boundary_margin, minimum_boundary_clearance, i,
        cache.left_bound, cache.right_bound,
        parameters_->publish_steering_diagnostics ? &minimum_clearance_details : nullptr);
      const bool corridor_intersection =
        hasBoundaryIntersection(swept_area, cache.corridor_boundary_rtree);
      if (
        side_violation || corridor_intersection ||
        minimum_boundary_clearance <= road_boundary_margin + refinement_band) {
        // An intersection at a path pose is also inside the finely sampled sweep.
        // Reject that candidate before constructing the full legacy sweep.
        for (size_t index = i; index < path.points.size(); ++index) {
          const auto body = make_footprint(path.points[index].point.pose);
          if (hasBoundaryIntersection(body, cache.side_boundary_rtree)) {
            return cache_result(
              InfeasibleReason::FOOTPRINT_OUT_OF_BOUNDARY, 0.0, sampled_areas,
              exact_fallback_count, minimum_clearance_details);
          }
        }
        ++exact_fallback_count;
        const auto exact_result = validateVehicleRoadBoundaryLegacy(path);
        return cache_result(
          exact_result, minimum_boundary_clearance, sampled_areas, exact_fallback_count,
          minimum_clearance_details);
      }

      previous_footprint = std::move(current_footprint);
    }
  }

  return cache_result(
    InfeasibleReason::NONE, minimum_boundary_clearance, sampled_areas, exact_fallback_count,
    minimum_clearance_details);
}

InfeasibleReason SimpleAvoidanceModule::validateArticulatedPath(const PathWithLaneId & path) const
{
  if (active_trailer_configuration_.geometries.empty()) {
    return InfeasibleReason::NONE;
  }

  std::vector<geometry_msgs::msg::Pose> sampled_poses;
  if (path.points.empty()) {
    return InfeasibleReason::PATH_GENERATION_FAILED;
  }
  sampled_poses.push_back(path.points.front().point.pose);
  double accumulated_distance = 0.0;
  for (size_t i = 1; i < path.points.size(); ++i) {
    accumulated_distance += autoware_utils::calc_distance2d(
      path.points.at(i - 1).point.pose.position, path.points.at(i).point.pose.position);
    if (accumulated_distance >= parameters_->trailer_footprint_sampling_interval) {
      sampled_poses.push_back(path.points.at(i).point.pose);
      accumulated_distance = 0.0;
    }
  }
  if (
    autoware_utils::calc_distance2d(
      sampled_poses.back().position, path.points.back().point.pose.position) > 1e-3) {
    sampled_poses.push_back(path.points.back().point.pose);
  }

  const auto articulated_path = predictArticulatedPath(
    sampled_poses, active_trailer_configuration_.geometries,
    parameters_->tractor_rear_axle_to_hitch);
  if (!articulated_path.articulation_valid) {
    return InfeasibleReason::ARTICULATION_LIMIT;
  }

  const auto ego_position = planner_data_->self_odometry->pose.pose.position;
  size_t ego_sample_index = 0;
  double min_ego_distance = std::numeric_limits<double>::max();
  for (size_t i = 0; i < sampled_poses.size(); ++i) {
    const double distance =
      autoware_utils::calc_distance2d(ego_position, sampled_poses.at(i).position);
    if (distance < min_ego_distance) {
      min_ego_distance = distance;
      ego_sample_index = i;
    }
  }

  const auto & boundary_source_path =
    getPreviousModuleOutput().path.points.empty() ? path : getPreviousModuleOutput().path;
  const auto boundaries = makeOriginalRoadBoundaries(
    current_lanelets_, adjacent_lanelets_, adjacent_lane_is_left_, boundary_source_path);
  if (!boundaries.has_value()) {
    return InfeasibleReason::BOUNDARY_UNAVAILABLE;
  }
  const auto & left_bound = boundaries->left;
  const auto & right_bound = boundaries->right;
  double longitudinal_extension = 1.0;
  for (const auto & point : planner_data_->parameters.vehicle_info.createFootprint()) {
    longitudinal_extension = std::max(longitudinal_extension, std::hypot(point.x(), point.y()));
  }
  for (const auto & geometry : active_trailer_configuration_.geometries) {
    longitudinal_extension = std::max(
      longitudinal_extension, std::hypot(geometry.axle_to_body_front, geometry.width * 0.5));
    longitudinal_extension = std::max(
      longitudinal_extension, std::hypot(geometry.axle_to_body_rear, geometry.width * 0.5));
  }
  const auto corridor = makeLaneCorridor(left_bound, right_bound, longitudinal_extension);
  if (!corridor.has_value()) {
    return InfeasibleReason::BOUNDARY_UNAVAILABLE;
  }

  std::vector<autoware_utils::Polygon2d> static_obstacles;
  if (planner_data_->dynamic_object) {
    for (const auto & object : planner_data_->dynamic_object->objects) {
      const auto & twist = object.kinematics.initial_twist_with_covariance.twist;
      const auto uuid = autoware_utils_uuid::to_hex_string(object.object_id);
      const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
      const bool is_active_target = [&]() {
        if (!active_target_.has_value()) {
          return false;
        }
        if (uuid == active_target_->uuid) {
          return true;
        }
        const double distance = std::hypot(
          pose.position.x - active_target_->pose.position.x,
          pose.position.y - active_target_->pose.position.y);
        return distance < 1.5 &&
               std::abs(getObjectHalfWidth(object.shape) - active_target_->object_half_width) <=
                 1.0 &&
               std::abs(getObjectHalfLength(object.shape) - active_target_->object_half_length) <=
                 1.0;
      }();
      if (
        std::hypot(twist.linear.x, twist.linear.y) < parameters_->th_moving_speed ||
        is_active_target) {
        static_obstacles.push_back(autoware_utils::to_polygon2d(object));
      }
    }
  }

  const auto tractor_footprint = planner_data_->parameters.vehicle_info.createFootprint();
  const auto make_swept_footprint =
    [](const autoware_utils::Polygon2d & previous, const autoware_utils::Polygon2d & current) {
      autoware_utils::MultiPoint2d combined;
      for (const auto & point : previous.outer()) {
        combined.push_back(point);
      }
      for (const auto & point : current.outer()) {
        combined.push_back(point);
      }
      autoware_utils::Polygon2d swept;
      boost::geometry::convex_hull(combined, swept);
      boost::geometry::correct(swept);
      return swept;
    };
  const auto validate_footprint = [&](const autoware_utils::Polygon2d & footprint) {
    if (
      boost::geometry::intersects(footprint, left_bound) ||
      boost::geometry::intersects(footprint, right_bound) ||
      boost::geometry::distance(footprint, left_bound) < parameters_->road_boundary_margin ||
      boost::geometry::distance(footprint, right_bound) < parameters_->road_boundary_margin ||
      !boost::geometry::covered_by(footprint, *corridor)) {
      return InfeasibleReason::FOOTPRINT_OUT_OF_BOUNDARY;
    }
    for (const auto & obstacle : static_obstacles) {
      if (
        boost::geometry::intersects(footprint, obstacle) ||
        boost::geometry::distance(footprint, obstacle) < parameters_->lateral_margin) {
        return InfeasibleReason::TRAILER_COLLISION;
      }
    }
    return InfeasibleReason::NONE;
  };

  std::vector<autoware_utils::Polygon2d> previous_footprints;
  for (size_t path_index = ego_sample_index; path_index < articulated_path.poses.size();
       ++path_index) {
    const auto & articulated_pose = articulated_path.poses.at(path_index);
    std::vector<autoware_utils::Polygon2d> footprints;
    autoware_utils::Polygon2d tractor_polygon;
    tractor_polygon.outer() = autoware_utils::transform_vector(
      tractor_footprint, autoware_utils::pose2transform(articulated_pose.tractor));
    boost::geometry::correct(tractor_polygon);
    footprints.push_back(std::move(tractor_polygon));
    for (size_t i = 0; i < articulated_pose.trailers.size(); ++i) {
      footprints.push_back(createTrailerFootprint(
        articulated_pose.trailers.at(i), active_trailer_configuration_.geometries.at(i)));
    }

    for (size_t footprint_index = 0; footprint_index < footprints.size(); ++footprint_index) {
      const auto current_reason = validate_footprint(footprints.at(footprint_index));
      if (current_reason != InfeasibleReason::NONE) {
        return current_reason;
      }
      if (previous_footprints.size() == footprints.size()) {
        const auto swept = make_swept_footprint(
          previous_footprints.at(footprint_index), footprints.at(footprint_index));
        const auto swept_reason = validate_footprint(swept);
        if (swept_reason != InfeasibleReason::NONE) {
          return swept_reason;
        }
      }
    }
    previous_footprints = std::move(footprints);
  }

  return InfeasibleReason::NONE;
}

std::optional<ShiftedPath> SimpleAvoidanceModule::generateTrailerAwarePath(
  const AvoidanceTarget & target, const double initial_shift_length,
  ShiftLineArray & selected_lines, InfeasibleReason & failure_reason) const
{
  const auto start_time = std::chrono::steady_clock::now();
  const double direction = initial_shift_length >= 0.0 ? 1.0 : -1.0;
  const double initial_magnitude = std::abs(initial_shift_length);
  failure_reason = InfeasibleReason::TRAILER_COLLISION;

  for (double shift_magnitude = initial_magnitude;
       shift_magnitude <= parameters_->max_shift_length + 1e-6;
       shift_magnitude += parameters_->trailer_lateral_search_resolution) {
    for (double extra_return = 0.0;
         extra_return <= parameters_->trailer_max_extra_return_distance + 1e-6;
         extra_return += parameters_->trailer_return_search_resolution) {
      const auto elapsed_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start_time)
          .count();
      if (elapsed_ms > parameters_->trailer_max_planning_time_ms) {
        failure_reason = InfeasibleReason::COMPUTATION_TIMEOUT;
        return std::nullopt;
      }

      const double ego_speed = std::abs(planner_data_->self_odometry->twist.twist.linear.x);
      const auto longitudinal_feasibility =
        checkFeasibility(target, direction * shift_magnitude, *parameters_, ego_speed);
      if (longitudinal_feasibility.reason != InfeasibleReason::NONE) {
        // A larger lateral candidate can require a longer jerk transition. Do not
        // evaluate or select a trailer path whose shift ends at/after the obstacle.
        failure_reason = longitudinal_feasibility.reason;
        continue;
      }

      const auto lines = buildShiftLines(target, direction * shift_magnitude, extra_return);
      if (lines.empty()) {
        failure_reason = InfeasibleReason::PATH_GENERATION_FAILED;
        continue;
      }
      const auto merged_lines = mergeShiftLines(path_shifter_.getShiftLines(), lines);
      auto candidate_shifter = path_shifter_;
      candidate_shifter.setShiftLines(merged_lines);
      ShiftedPath candidate;
      if (!candidate_shifter.generate(&candidate) || candidate.path.points.empty()) {
        failure_reason = InfeasibleReason::PATH_GENERATION_FAILED;
        continue;
      }
      setOrientation(&candidate.path);
      failure_reason = validateArticulatedPath(candidate.path);
      if (failure_reason == InfeasibleReason::NONE) {
        selected_lines = merged_lines;
        return candidate;
      }
    }
  }
  return std::nullopt;
}

BehaviorModuleOutput SimpleAvoidanceModule::stopForInfeasiblePath(
  const InfeasibleReason reason, const PassThroughDebugInfo & debug_info) const
{
  if (reason == InfeasibleReason::PATH_GENERATION_FAILED) {
    debug_data_.last_reason = reason;
    logPassThroughDetails(
      getLogger(), *clock_, reason, debug_info, *parameters_,
      planner_data_->parameters.vehicle_width / 2.0);
    return make_safe_stop_output();
  }
  if (active_target_.has_value() && isConditionalStopReason(reason)) {
    return stopBeforeTarget(*active_target_, reason, debug_info);
  }
  return passThrough(reason, debug_info);
}

bool SimpleAvoidanceModule::isLateralExecutionIncomplete() const
{
  if (!planner_data_ || reference_path_.points.empty()) {
    return true;
  }

  const bool has_valid_previous_shifted_path =
    prev_output_.path.points.size() >= 2 &&
    prev_output_.shift_length.size() == prev_output_.path.points.size();
  if (!has_valid_previous_shifted_path) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] lateral tracking diagnostics: distance_to_shift_start=not_available "
      "commitment_lead_distance=%.2fm expected_current_shift=not_available "
      "actual_lateral_offset=%.2fm lateral_tracking_error=not_available lifecycle_state=%s "
      "reason=previous_path_invalid",
      std::max(0.0, parameters_->commitment_distance_before_shift_start),
      getEgoLateralOffsetToReference(), toString(lifecycle_state_));
    return true;
  }

  const double expected_current_shift = getClosestShiftLength(prev_output_, getEgoPose().position);
  const double actual_lateral_offset = getEgoLateralOffsetToReference();
  const double lateral_tracking_error =
    calcLateralTrackingError(expected_current_shift, actual_lateral_offset);
  const auto shift_lines = path_shifter_.getShiftLines();
  const double distance_to_shift_start =
    shift_lines.empty()
      ? std::numeric_limits<double>::quiet_NaN()
      : autoware::motion_utils::calcSignedArcLength(
          reference_path_.points, getEgoPose().position, shift_lines.front().start.position);
  RCLCPP_INFO_THROTTLE(
    getLogger(), *clock_, 1000,
    "[SIMPLE_AVOIDANCE] lateral tracking diagnostics: distance_to_shift_start=%.2fm "
    "commitment_lead_distance=%.2fm expected_current_shift=%.2fm actual_lateral_offset=%.2fm "
    "lateral_tracking_error=%.2fm lifecycle_state=%s",
    distance_to_shift_start, parameters_->commitment_distance_before_shift_start,
    expected_current_shift, actual_lateral_offset, lateral_tracking_error,
    toString(lifecycle_state_));
  const bool lagging = isLateralExecutionLagging(
    expected_current_shift, actual_lateral_offset, parameters_->lateral_tracking_error_threshold);
  if (!lagging) {
    lateral_lag_started_.reset();
    return false;
  }
  if (!lateral_lag_started_.has_value()) {
    lateral_lag_started_ = clock_->now();
  }
  return (clock_->now() - *lateral_lag_started_).seconds() >=
         parameters_->lateral_tracking_grace_time;
}

BehaviorModuleOutput SimpleAvoidanceModule::stopBeforeTarget(
  const AvoidanceTarget & target, const InfeasibleReason reason,
  const PassThroughDebugInfo & debug_info) const
{
  const double ego_half_width = planner_data_->parameters.vehicle_width * 0.5;
  const auto pass_through = [&]() {
    debug_data_.last_reason = reason;
    return passThrough(reason, debug_info);
  };

  if (
    !isConditionalStopReason(reason) || isCommittedOrReturning() || isEgoOnShiftLine() ||
    std::abs(getEgoLateralOffsetToReference()) > parameters_->lateral_execution_threshold ||
    isTargetHoldExpired(target, clock_->now(), parameters_->target_lost_time_threshold)) {
    return pass_through();
  }

  auto output = getPreviousModuleOutput();
  if (output.path.points.empty()) {
    output.path = reference_path_;
  }
  if (output.path.points.empty()) {
    return make_safe_stop_output();
  }

  const auto & vehicle_parameters = planner_data_->parameters;
  const double base_link_to_front = std::max(
    {0.0, vehicle_parameters.base_link2front,
     vehicle_parameters.wheel_base + vehicle_parameters.front_overhang,
     vehicle_parameters.vehicle_info.max_longitudinal_offset_m});
  const double stop_distance = target.longitudinal_distance - target.object_half_length -
                               base_link_to_front -
                               parameters_->longitudinal_margin_before_object_front;
  if (stop_distance <= 0.0) {
    return pass_through();
  }

  const double ego_speed = std::abs(planner_data_->self_odometry->twist.twist.linear.x);
  const bool is_low_speed = ego_speed <= parameters_->stop_low_speed_threshold;
  std::optional<double> feasible_stop_distance;
  if (
    planner_data_->self_acceleration && vehicle_parameters.min_acc < 0.0 &&
    parameters_->stop_max_jerk > 0.0) {
    feasible_stop_distance = utils::calc_feasible_decel_distance(
      planner_data_, vehicle_parameters.min_acc, parameters_->stop_max_jerk, 0.0);
  }
  const bool has_valid_stop_distance = feasible_stop_distance.has_value() &&
                                       std::isfinite(*feasible_stop_distance) &&
                                       *feasible_stop_distance >= 0.0;
  if (!is_low_speed && (!has_valid_stop_distance || *feasible_stop_distance > stop_distance)) {
    return pass_through();
  }

  const auto stop_index = autoware::motion_utils::insertStopPoint(
    planner_data_->self_odometry->pose.pose, stop_distance, output.path.points);
  if (!stop_index.has_value()) {
    return pass_through();
  }
  // Keep a kinematically bounded approach to the inserted stop point. A hard zeroing loop here
  // creates a discrete acceleration spike that the velocity smoother/validator can reject.
  output.path = make_safe_stop_path(output.path, output.path, *planner_data_->self_odometry);

  if (!reference_path_.points.empty()) {
    output.reference_path = reference_path_;
  }
  const auto shift = calcShiftLength(target, *parameters_, ego_half_width);
  const double actual_lateral_offset = getEgoLateralOffsetToReference();
  const bool has_valid_previous_shifted_path =
    prev_output_.path.points.size() >= 2 &&
    prev_output_.shift_length.size() == prev_output_.path.points.size();
  const double expected_current_shift =
    has_valid_previous_shifted_path ? getClosestShiftLength(prev_output_, getEgoPose().position)
                                    : std::numeric_limits<double>::quiet_NaN();
  const double lateral_tracking_error =
    has_valid_previous_shifted_path
      ? calcLateralTrackingError(expected_current_shift, actual_lateral_offset)
      : std::numeric_limits<double>::quiet_NaN();
  debug_data_.last_reason = reason;
  logPassThroughDetails(getLogger(), *clock_, reason, debug_info, *parameters_, ego_half_width);
  RCLCPP_WARN_THROTTLE(
    getLogger(), *clock_, 1000,
    "[SIMPLE_AVOIDANCE] safety stop before target uuid=%s reason=%s target_lon=%.2fm "
    "target_half_length=%.2fm planned_final_shift=%.2fm expected_current_shift=%.2fm "
    "actual_lateral_offset=%.2fm lateral_tracking_error=%.2fm shift_calc_reason=%s "
    "lifecycle_state=%s",
    target.uuid.c_str(), toString(reason), target.longitudinal_distance, target.object_half_length,
    shift.shift_length, expected_current_shift, actual_lateral_offset, lateral_tracking_error,
    toString(shift.reason), toString(lifecycle_state_));
  return output;
}

double SimpleAvoidanceModule::getEgoLateralOffsetToReference() const
{
  if (reference_path_.points.size() < 2) {
    return 0.0;
  }
  const auto & ego_position = getEgoPose().position;
  const auto nearest_segment =
    autoware::motion_utils::findNearestSegmentIndex(reference_path_.points, ego_position);
  return autoware::motion_utils::calcLateralOffset(
    reference_path_.points, ego_position, nearest_segment);
}

bool SimpleAvoidanceModule::isCommittedOrReturning() const
{
  return lifecycle_state_ == AvoidanceLifecycleState::COMMITTED ||
         lifecycle_state_ == AvoidanceLifecycleState::HOLD_OFFSET ||
         lifecycle_state_ == AvoidanceLifecycleState::RETURNING;
}

bool SimpleAvoidanceModule::ensureBackwardReferenceForEgoAligned(
  PathWithLaneId & ref_path, size_t & ego_idx) const
{
  if (ref_path.points.size() < 2) {
    return false;
  }
  ego_idx = planner_data_->findEgoIndex(ref_path.points);
  if (ego_idx >= 2) {
    return true;
  }
  // Prepend synthetic backward points along the inverse heading of the first reference point so
  // PathShifter's measured_offset segment [0, ego_idx] always spans at least 2 intervals.
  const auto first_pt = ref_path.points.front();
  const double yaw = tf2::getYaw(first_pt.point.pose.orientation);
  const size_t needed = 2 - ego_idx;
  constexpr double step = 0.5;
  std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId> prefix;
  prefix.reserve(needed);
  for (size_t k = needed; k > 0; --k) {
    auto pt = first_pt;
    pt.point.pose.position.x -= static_cast<double>(k) * step * std::cos(yaw);
    pt.point.pose.position.y -= static_cast<double>(k) * step * std::sin(yaw);
    prefix.push_back(pt);
  }
  ref_path.points.insert(ref_path.points.begin(), prefix.begin(), prefix.end());
  ego_idx = planner_data_->findEgoIndex(ref_path.points);
  return ego_idx >= 2;
}

std::optional<ShiftedPath> SimpleAvoidanceModule::generateEgoAlignedReturnPath()
{
  if (reference_path_.points.size() < 2) {
    return std::nullopt;
  }

  const double actual_offset = getEgoLateralOffsetToReference();
  auto ref_path = reference_path_;
  size_t start_idx = 0;
  if (std::abs(actual_offset) > parameters_->lateral_execution_threshold) {
    if (!ensureBackwardReferenceForEgoAligned(ref_path, start_idx)) {
      return std::nullopt;
    }
  }
  PathShifter recovery_shifter;
  recovery_shifter.setPath(ref_path);

  if (std::abs(actual_offset) > parameters_->lateral_execution_threshold) {
    const double ego_speed = std::abs(planner_data_->self_odometry->twist.twist.linear.x);
    const double jerk_distance = autoware::motion_utils::calc_longitudinal_dist_from_jerk(
      std::abs(actual_offset), parameters_->shifting_lateral_jerk,
      std::max(ego_speed, parameters_->min_shifting_speed));
    const double return_distance = std::max(jerk_distance, parameters_->min_shifting_distance);
    const size_t end_idx = utils::getIdxByArclength(ref_path, start_idx, return_distance);
    if (start_idx <= 1 || end_idx <= start_idx + 1) {
      return std::nullopt;
    }

    ShiftLine measured_offset;
    measured_offset.start_shift_length = 0.0;
    measured_offset.end_shift_length = actual_offset;
    measured_offset.start_idx = 0;
    measured_offset.end_idx = start_idx;
    measured_offset.start = ref_path.points.front().point.pose;
    measured_offset.end = ref_path.points.at(start_idx).point.pose;

    ShiftLine return_shift;
    return_shift.start_shift_length = actual_offset;
    return_shift.end_shift_length = 0.0;
    return_shift.start_idx = start_idx;
    return_shift.end_idx = end_idx;
    return_shift.start = ref_path.points.at(start_idx).point.pose;
    return_shift.end = ref_path.points.at(end_idx).point.pose;
    recovery_shifter.setShiftLines({measured_offset, return_shift});
    ego_aligned_return_active_ = true;
  } else {
    ego_aligned_return_active_ = false;
  }

  ShiftedPath recovery_path;
  if (!recovery_shifter.generate(&recovery_path) || recovery_path.path.points.empty()) {
    return std::nullopt;
  }
  setOrientation(&recovery_path.path);
  path_shifter_ = recovery_shifter;
  return recovery_path;
}

std::optional<ShiftedPath> SimpleAvoidanceModule::generateEgoAlignedHoldAndReturnPath(
  const AvoidanceTarget & target, const double actual_offset)
{
  if (reference_path_.points.size() < 2) {
    return std::nullopt;
  }
  auto ref_path = reference_path_;
  size_t ego_idx = 0;
  if (!ensureBackwardReferenceForEgoAligned(ref_path, ego_idx)) {
    return std::nullopt;
  }

  const double dist_to_return_start = std::max(
    0.0, target.longitudinal_distance + target.object_half_length +
           std::max(0.0, planner_data_->parameters.base_link2rear) +
           parameters_->return_distance_after_object);
  const double ego_speed = std::abs(planner_data_->self_odometry->twist.twist.linear.x);
  const double jerk_distance = autoware::motion_utils::calc_longitudinal_dist_from_jerk(
    std::abs(actual_offset), parameters_->shifting_lateral_jerk,
    std::max(ego_speed, parameters_->min_shifting_speed));
  const double return_distance = std::max(jerk_distance, parameters_->min_shifting_distance);

  const size_t return_start_idx = std::max(
    ego_idx, utils::getIdxByArclength(ref_path, ego_idx, dist_to_return_start));
  const size_t return_end_idx = utils::getIdxByArclength(ref_path, return_start_idx, return_distance);
  if (return_start_idx >= ref_path.points.size() || return_end_idx <= return_start_idx + 1) {
    return std::nullopt;
  }

  ShiftLine measured_offset;
  measured_offset.start_shift_length = 0.0;
  measured_offset.end_shift_length = actual_offset;
  measured_offset.start_idx = 0;
  measured_offset.end_idx = ego_idx;
  measured_offset.start = ref_path.points.front().point.pose;
  measured_offset.end = ref_path.points.at(ego_idx).point.pose;

  ShiftLine return_shift;
  return_shift.start_shift_length = actual_offset;
  return_shift.end_shift_length = 0.0;
  return_shift.start_idx = return_start_idx;
  return_shift.end_idx = return_end_idx;
  return_shift.start = ref_path.points.at(return_start_idx).point.pose;
  return_shift.end = ref_path.points.at(return_end_idx).point.pose;

  PathShifter recovery_shifter;
  recovery_shifter.setPath(ref_path);
  recovery_shifter.setShiftLines({measured_offset, return_shift});

  ShiftedPath recovery_path;
  if (!recovery_shifter.generate(&recovery_path) || recovery_path.path.points.empty()) {
    return std::nullopt;
  }
  setOrientation(&recovery_path.path);
  path_shifter_ = recovery_shifter;
  ego_aligned_return_active_ = false;
  return recovery_path;
}

std::optional<ShiftedPath> SimpleAvoidanceModule::generateEgoAlignedAvoidancePath(
  const AvoidanceTarget & target, const double shift_length, ShiftLineArray & selected_lines)
{
  if (reference_path_.points.size() < 2) {
    return std::nullopt;
  }

  const double actual_offset = getEgoLateralOffsetToReference();
  auto proposed_lines = buildShiftLines(target, shift_length);
  if (proposed_lines.empty()) {
    return std::nullopt;
  }
  proposed_lines.front().start_shift_length = actual_offset;
  selected_lines = mergeShiftLines(path_shifter_.getShiftLines(), proposed_lines);

  auto ref_path = reference_path_;
  size_t ego_idx = 0;
  if (std::abs(actual_offset) > parameters_->lateral_execution_threshold) {
    if (!ensureBackwardReferenceForEgoAligned(ref_path, ego_idx)) {
      return std::nullopt;
    }
  }
  PathShifter ego_aligned_shifter;
  ego_aligned_shifter.setPath(ref_path);
  if (std::abs(actual_offset) > parameters_->lateral_execution_threshold) {
    selected_lines.erase(
      std::remove_if(
        selected_lines.begin(), selected_lines.end(),
        [ego_idx](const auto & line) {
          return line.start_idx < ego_idx && ego_idx < line.end_idx;
        }),
      selected_lines.end());

    ShiftLine measured_offset;
    measured_offset.start_shift_length = 0.0;
    measured_offset.end_shift_length = actual_offset;
    measured_offset.start_idx = 0;
    measured_offset.end_idx = ego_idx;
    measured_offset.start = ref_path.points.front().point.pose;
    measured_offset.end = ref_path.points.at(ego_idx).point.pose;
    selected_lines.insert(selected_lines.begin(), measured_offset);
  }
  ego_aligned_shifter.setShiftLines(selected_lines);

  ShiftedPath shifted_path;
  if (!ego_aligned_shifter.generate(&shifted_path) || shifted_path.path.points.empty()) {
    return std::nullopt;
  }
  setOrientation(&shifted_path.path);
  path_shifter_ = ego_aligned_shifter;
  return shifted_path;
}

BehaviorModuleOutput SimpleAvoidanceModule::stopCommitted(const InfeasibleReason reason)
{
  completion_stable_count_ = 0;
  debug_data_.last_reason = reason;
  RCLCPP_WARN_THROTTLE(
    getLogger(), *clock_, 1000, "[SIMPLE_AVOIDANCE] committed stop reason=%s phase=%s",
    toString(reason), toString(lifecycle_state_));
  return make_safe_stop_output();
}

BehaviorModuleOutput SimpleAvoidanceModule::continueCommittedPath(
  const PassThroughDebugInfo & debug_info)
{
  const double actual_offset = getEgoLateralOffsetToReference();
  const bool planned_return_is_exhausted =
    path_shifter_.getShiftLines().empty() &&
    std::abs(path_shifter_.getBaseOffset()) <= parameters_->lateral_execution_threshold;

  ShiftedPath shifted_path;
  const auto previous_path_shifter = path_shifter_;
  if (hasOppositeLaneConflict()) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] continueCommittedPath stage=opposite_conflict actual_offset=%.2fm "
      "phase=%s",
      actual_offset, toString(lifecycle_state_));
    return stopCommitted(InfeasibleReason::ADJACENT_LANE_OCCUPIED);
  }

  auto try_realign_from_ego = [&](const char * trigger) -> std::optional<ShiftedPath> {
    extended_return_path_.reset();
    if (
      active_target_.has_value() && !isTargetPassed(*active_target_, *parameters_) &&
      active_trailer_configuration_.geometries.empty()) {
      const double ego_half_width = planner_data_->parameters.vehicle_width / 2.0;
      const auto shift_result = calcShiftLength(*active_target_, *parameters_, ego_half_width);
      const bool same_side = (actual_offset * shift_result.shift_length) > 0.0;
      constexpr double hold_clearance_tolerance = 0.15;
      if (
        shift_result.reason == InfeasibleReason::NONE && same_side &&
        std::abs(actual_offset) + hold_clearance_tolerance >= std::abs(shift_result.shift_length)) {
        if (auto held = generateEgoAlignedHoldAndReturnPath(*active_target_, actual_offset)) {
          RCLCPP_WARN_THROTTLE(
            getLogger(), *clock_, 1000,
            "[SIMPLE_AVOIDANCE] continueCommittedPath stage=realigned_hold_return trigger=%s "
            "actual_offset=%.2fm target_lon=%.2fm",
            trigger, actual_offset, active_target_->longitudinal_distance);
          return held;
        }
      }
      if (shift_result.reason == InfeasibleReason::NONE) {
        ShiftLineArray rebuilt_lines;
        if (
          auto rebuilt = generateEgoAlignedAvoidancePath(
            *active_target_, shift_result.shift_length, rebuilt_lines)) {
          RCLCPP_WARN_THROTTLE(
            getLogger(), *clock_, 1000,
            "[SIMPLE_AVOIDANCE] continueCommittedPath stage=realigned_avoidance trigger=%s "
            "actual_offset=%.2fm shift=%.2fm",
            trigger, actual_offset, shift_result.shift_length);
          return rebuilt;
        }
      }
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 1000,
        "[SIMPLE_AVOIDANCE] continueCommittedPath stage=generate_failed trigger=%s "
        "reason=active_target_unpassed actual_offset=%.2fm target_lon=%.2fm shift_lines=%zu",
        trigger, actual_offset, active_target_->longitudinal_distance,
        path_shifter_.getShiftLines().size());
      return std::nullopt;
    }
    if (auto recovery = generateEgoAlignedReturnPath()) {
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 1000,
        "[SIMPLE_AVOIDANCE] continueCommittedPath stage=realigned_return trigger=%s "
        "actual_offset=%.2fm",
        trigger, actual_offset);
      return recovery;
    }
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000,
      "[SIMPLE_AVOIDANCE] continueCommittedPath stage=generate_failed trigger=%s "
      "actual_offset=%.2fm shift_lines=%zu base_offset=%.2fm",
      trigger, actual_offset, path_shifter_.getShiftLines().size(), path_shifter_.getBaseOffset());
    return std::nullopt;
  };

  if (extended_return_path_ && !planned_return_is_exhausted) {
    shifted_path = *extended_return_path_;
    const auto & points = shifted_path.path.points;
    const auto segment = planner_data_->findEgoSegmentIndex(points);
    const double tracking_error =
      std::abs(autoware::motion_utils::calcLateralOffset(points, getEgoPose().position, segment));
    if (
      !std::isfinite(tracking_error) ||
      tracking_error > parameters_->lateral_tracking_error_threshold) {
      const auto recovery_path = try_realign_from_ego("extended_return_tracking_error");
      if (!recovery_path.has_value()) {
        return handlePathGenerationFailure(debug_info);
      }
      shifted_path = *recovery_path;
    }
  } else if (
    ego_aligned_return_active_ ||
    (planned_return_is_exhausted &&
     std::abs(actual_offset) > parameters_->lateral_execution_threshold)) {
    const auto recovery_path = try_realign_from_ego("ego_aligned_return");
    if (!recovery_path.has_value()) {
      return handlePathGenerationFailure(debug_info);
    }
    shifted_path = *recovery_path;
  } else if (!path_shifter_.generate(&shifted_path) || shifted_path.path.points.empty()) {
    const auto recovery_path = try_realign_from_ego("path_shifter_generate_failed");
    if (!recovery_path.has_value()) {
      return handlePathGenerationFailure(debug_info);
    }
    shifted_path = *recovery_path;
  } else {
    setOrientation(&shifted_path.path);
    const double expected_shift = getClosestShiftLength(shifted_path, getEgoPose().position);
    if (
      std::abs(expected_shift - actual_offset) > parameters_->lateral_tracking_error_threshold) {
      const auto saved_shifter = path_shifter_;
      const bool saved_ego_aligned = ego_aligned_return_active_;
      if (const auto recovery_path = try_realign_from_ego("lateral_tracking_error")) {
        if (
          validateCandidateObjectSafety(
            recovery_path->path, 0.0, nullptr, nullptr,
            calcAvoidanceCheckEndS(recovery_path->path, path_shifter_.getShiftLines())) ==
          InfeasibleReason::NONE) {
          shifted_path = *recovery_path;
        } else {
          path_shifter_ = saved_shifter;
          ego_aligned_return_active_ = saved_ego_aligned;
        }
      } else {
        path_shifter_ = saved_shifter;
        ego_aligned_return_active_ = saved_ego_aligned;
      }
    }
  }

  const auto current_lines = path_shifter_.getShiftLines();
  const bool is_returning =
    lifecycle_state_ == AvoidanceLifecycleState::RETURNING || ego_aligned_return_active_ ||
    current_lines.empty() ||
    (current_lines.size() == 1 && std::abs(current_lines.back().end_shift_length) <= 1e-3 &&
     autoware::motion_utils::calcSignedArcLength(
       reference_path_.points, getEgoPose().position, current_lines.back().start.position) <= 0.0);

  size_t conflict_index = 0, object_index = 0;
  auto reason =
    is_returning ? InfeasibleReason::NONE : validatePublishedRoadBoundary(shifted_path.path);
  auto check_end_s = calcAvoidanceCheckEndS(shifted_path.path, current_lines);
  if (!check_end_s && initial_return_end_ && shifted_path.path.points.size() >= 2) {
    const double ret_end_s = autoware::motion_utils::calcSignedArcLength(
      shifted_path.path.points, shifted_path.path.points.front().point.pose.position,
      *initial_return_end_);
    if (std::isfinite(ret_end_s)) {
      check_end_s = ret_end_s + calcPostReturnCheckMargin(0.0);
    }
  }
  if (reason == InfeasibleReason::NONE) {
    reason = validateCandidateObjectSafety(
      shifted_path.path, 0.0, &conflict_index, &object_index, check_end_s);
  }
  if (reason == InfeasibleReason::VEHICLE_COLLISION && (tryExtendReturn(shifted_path) || tryStopAfterReturn(shifted_path, conflict_index, object_index))) {
    reason = InfeasibleReason::NONE;
  }
  if (reason == InfeasibleReason::NONE) {
    reason = validateArticulatedPath(shifted_path.path);
  }
  if (reason != InfeasibleReason::NONE) {
    path_shifter_ = previous_path_shifter;
    return stopCommitted(reason);
  }

  const auto lines = path_shifter_.getShiftLines();
  if (lines.empty() || extended_return_path_) {
    lifecycle_state_ = AvoidanceLifecycleState::RETURNING;
  } else if (lines.size() == 1) {
    const auto distance = autoware::motion_utils::calcSignedArcLength(
      reference_path_.points, getEgoPose().position, lines.back().start.position);
    lifecycle_state_ =
      distance > 0.0 ? AvoidanceLifecycleState::HOLD_OFFSET : AvoidanceLifecycleState::RETURNING;
  }

  prev_output_ = shifted_path;
  path_generation_failure_started_.reset();
  debug_data_.last_reason = InfeasibleReason::NONE;
  debug_data_.path_shifter = std::make_shared<PathShifter>(path_shifter_);
  path_reference_ = std::make_shared<PathWithLaneId>(getPreviousModuleOutput().reference_path);
  return adjustDrivableArea(shifted_path);
}

bool SimpleAvoidanceModule::tryStopAfterReturn(
  ShiftedPath & path, size_t conflict_index, size_t object_index)
{
  if ((!active_target_ && !staged_first_uuid_) || !initial_return_end_ || extended_return_path_ ||
      !active_trailer_configuration_.geometries.empty() || !planner_data_->self_acceleration ||
      path.shift_length.size() != path.path.points.size() || conflict_index < 2) return false;
  const auto & obj = planner_data_->dynamic_object->objects.at(object_index);
  const auto uuid = autoware_utils_uuid::to_hex_string(obj.object_id);
  const auto & vel = obj.kinematics.initial_twist_with_covariance.twist.linear;
  const auto first_uuid = active_target_ ? active_target_->uuid : *staged_first_uuid_;
  if (uuid == first_uuid || std::hypot(vel.x, vel.y) >= parameters_->th_moving_speed)
    return false;
  const auto & p = planner_data_->parameters;
  if (p.min_acc >= 0 || parameters_->stop_max_jerk <= 0) return false;
  const auto braking = utils::calc_feasible_decel_distance(
    planner_data_, p.min_acc, parameters_->stop_max_jerk, 0.0);
  if (!braking || !std::isfinite(*braking) || *braking < 0) return false;
  const auto & pts = path.path.points;
  size_t end = conflict_index - 1;
  double margin = 0.0;
  while (end > 0 && margin < parameters_->longitudinal_margin_before_object_front) {
    margin += autoware_utils::calc_distance2d(pts[end].point.pose, pts[end-1].point.pose);
    --end;
  }
  const auto stop = pts[end].point.pose.position;
  const auto remaining = autoware::motion_utils::calcSignedArcLength(pts, getEgoPose().position, stop);
  const auto after_return = autoware::motion_utils::calcSignedArcLength(pts, *initial_return_end_, stop);
  if (remaining <= *braking || after_return <= p.base_link2rear + parameters_->longitudinal_margin_before_object_front ||
      std::abs(path.shift_length[end]) > 0.01) return false;
  auto prefix = path;
  prefix.path.points.resize(end+1);
  prefix.shift_length.resize(end+1);
  if (validatePublishedRoadBoundary(prefix.path) != InfeasibleReason::NONE ||
      validateCandidateObjectSafety(prefix.path) != InfeasibleReason::NONE) return false;
  double distance = 0.0;
  for (size_t j=end+1; j-- > 0;) {
    auto & speed = prefix.path.points[j].point.longitudinal_velocity_mps;
    speed = std::min(speed, static_cast<float>(std::sqrt(-2.0*p.min_acc*distance)));
    if (j) distance += autoware_utils::calc_distance2d(pts[j].point.pose,pts[j-1].point.pose);
  }
  RCLCPP_INFO_THROTTLE(getLogger(), *clock_, 500,
    "[SIMPLE_AVOIDANCE] staged return first=%s next=%s collision_index=%zu stop_after_return=%.2f",
    first_uuid.c_str(), uuid.c_str(), conflict_index, after_return);
  staged_first_uuid_ = first_uuid;
  path = std::move(prefix);
  return true;
}

bool SimpleAvoidanceModule::tryExtendReturn(ShiftedPath & path)
{
  const auto lines = path_shifter_.getShiftLines();
  if (
    !active_trailer_configuration_.geometries.empty() || !initial_return_end_ ||
    !planner_data_->dynamic_object || lines.empty() || reference_path_.points.size() < 3 ||
    std::abs(committed_shift_) < parameters_->lateral_execution_threshold) {
    return false;
  }
  const auto & returning = lines.back();
  if (std::abs(returning.end_shift_length) > 1e-3) {
    return false;
  }
  const auto deadline =
    std::chrono::steady_clock::now() +
    std::chrono::duration<double, std::milli>(parameters_->planning_time_budget_ms);
  const auto & points = reference_path_.points;
  std::vector<double> arc(points.size(), 0.0);
  for (size_t i = 1; i < arc.size(); ++i) {
    arc[i] = arc[i - 1] + autoware_utils::calc_distance2d(points[i - 1], points[i]);
  }
  const auto station = [&](const auto & point) {
    return autoware::motion_utils::calcSignedArcLength(
      points, points.front().point.pose.position, point);
  };
  const double ego_s = station(getEgoPose().position);
  const double initial_end = station(*initial_return_end_);
  const double cap_s =
    std::min(arc.back(), initial_end + parameters_->max_return_extension_distance);
  const double start_s = arc.at(returning.start_idx);
  const double end_s = arc.at(returning.end_idx);
  const double length = end_s - start_s;
  if (length < parameters_->min_shifting_distance || ego_s >= end_s) {
    return false;
  }
  // Check the clearance immediately after the return as well. Align this window with
  // validateCandidateObjectSafety() so any downstream static object too close for a
  // second avoidance after return is handled by extending this return.
  const double post_return_margin = calcPostReturnCheckMargin(length);
  const double return_clearance_s = end_s + post_return_margin;
  const size_t clearance_end =
    static_cast<size_t>(
      std::upper_bound(arc.begin(), arc.end(), return_clearance_s) - arc.begin()) -
    1;
  // Only a currently static object in the original lane can justify staying outside it.
  // Moving objects and conflicts in the borrowed corridor remain stop conditions.
  double clear_s = -std::numeric_limits<double>::infinity();
  double conflict_start = std::numeric_limits<double>::infinity();
  const double rear = std::max(0.0, planner_data_->parameters.base_link2rear);
  const double front = std::max(0.0, planner_data_->parameters.base_link2front);
  for (const auto & object : planner_data_->dynamic_object->objects) {
    const auto & velocity = object.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(velocity.x, velocity.y) >= parameters_->th_moving_speed) {
      continue;
    }
    const auto polygon = autoware_utils::to_polygon2d(object);
    double near = std::numeric_limits<double>::infinity();
    double far = -near;
    bool blocks_source = false;
    for (const auto & vertex : polygon.outer()) {
      geometry_msgs::msg::Point point;
      point.x = vertex.x();
      point.y = vertex.y();
      const double s = station(point);
      near = std::min(near, s);
      far = std::max(far, s);
    }
    if (near - front > return_clearance_s || far + rear < std::max(start_s, ego_s)) {
      continue;
    }
    const auto footprint = planner_data_->parameters.vehicle_info.createFootprint();
    for (size_t i = returning.start_idx; i <= clearance_end; ++i) {
      autoware_utils::Polygon2d body;
      body.outer() = autoware_utils::transform_vector(
        footprint, autoware_utils::pose2transform(points[i].point.pose));
      boost::geometry::correct(body);
      if (!boost::geometry::disjoint(body, polygon)) {
        blocks_source = true;
        break;
      }
    }
    if (blocks_source) {
      conflict_start = std::min(conflict_start, near - front);
      clear_s = std::max(clear_s, far + rear + parameters_->return_distance_after_object);
    }
  }
  if (!std::isfinite(clear_s)) {
    return false;
  }

  const bool returning_now = ego_s >= start_s || extended_return_path_.has_value();
  const auto index_at = [&](const double station) {
    return static_cast<size_t>(std::lower_bound(arc.begin(), arc.end(), station) - arc.begin());
  };
  const size_t ego_idx = index_at(ego_s);
  if (ego_idx == 0 || ego_idx + 1 >= arc.size()) {
    return false;
  }
  const auto & vehicle = planner_data_->parameters.vehicle_info;
  const double max_curvature = vehicle.wheel_base_m > 0.0 && vehicle.max_steer_angle_rad > 0.0
                                 ? std::tan(vehicle.max_steer_angle_rad) / vehicle.wheel_base_m
                                 : 0.0;
  const auto validate = [&](
                          const ShiftedPath & candidate, const size_t first,
                          const std::optional<double> max_check_arc_length) {
    const auto & shifted = candidate.path.points;
    for (size_t i = first; max_curvature > 0.0 && i + 1 < shifted.size(); ++i) {
      const auto & from = shifted[i].point.pose;
      const auto & to = shifted[i + 1].point.pose;
      const double distance = autoware_utils::calc_distance2d(from, to);
      const double yaw_difference = autoware_utils::normalize_radian(
        tf2::getYaw(to.orientation) - tf2::getYaw(from.orientation));
      if (std::abs(yaw_difference) > distance * max_curvature + 1e-6) {
        return false;
      }
    }
    const double clearance =
      returning_now ? std::max(0.0, parameters_->lateral_margin - 1e-6) : 0.0;
    const auto old_lanes = adjacent_lanelets_;
    const auto old_side = adjacent_lane_is_left_;
    const bool old_opposite = opposite_lane_borrowing_;
    if (old_side && active_trailer_configuration_.geometries.empty()) {
      updateAdjacentLaneContext(
        committed_shift_, &candidate.path, isCommittedOrReturning() && committed_side_ == old_side);
    }
    if (
      !hasOppositeLaneConflict() &&
      (!active_target_ || !isAdjacentLaneOccupied(*active_target_, committed_shift_)) &&
      validatePublishedRoadBoundary(candidate.path) == InfeasibleReason::NONE &&
      validateCandidateObjectSafety(
        candidate.path, clearance, nullptr, nullptr, max_check_arc_length) ==
        InfeasibleReason::NONE &&
      std::chrono::steady_clock::now() < deadline) {
      if (isCommittedOrReturning()) {
        committed_adjacent_lanelets_ = adjacent_lanelets_;
        committed_side_ = adjacent_lane_is_left_;
        committed_opposite_ = opposite_lane_borrowing_;
      }
      return true;
    }
    adjacent_lanelets_ = old_lanes;
    adjacent_lane_is_left_ = old_side;
    opposite_lane_borrowing_ = old_opposite;
    return false;
  };

  if (returning_now) {
    if (
      max_curvature <= 0.0 || path.path.points.size() < 3 ||
      path.path.points.size() != path.shift_length.size()) {
      return false;
    }
    const auto ego = getEgoPose();
    const auto base = autoware::motion_utils::calcLongitudinalOffsetPose(points, size_t{0}, ego_s);
    if (!base) {
      return false;
    }
    const double offset = autoware_utils::calc_lateral_deviation(*base, ego.position);
    const double yaw = tf2::getYaw(ego.orientation);
    const double heading_error =
      autoware_utils::normalize_radian(yaw - tf2::getYaw(base->orientation));
    if (std::abs(heading_error) > 0.35) {
      return false;
    }
    const double slope = std::tan(heading_error);
    const auto & committed = path.path.points;
    const size_t nearest = planner_data_->findEgoIndex(committed);
    const auto & before = committed[nearest == 0 ? nearest : nearest - 1].point.pose;
    const auto & after = committed[std::min(nearest + 1, committed.size() - 1)].point.pose;
    const double distance = autoware_utils::calc_distance2d(before, after);
    const double curvature =
      distance > 1e-3 ? autoware_utils::normalize_radian(
                          tf2::getYaw(after.orientation) - tf2::getYaw(before.orientation)) /
                          distance
                      : 0.0;
    const double second = curvature * std::pow(1.0 + slope * slope, 1.5);
    const double min_span = parameters_->min_shifting_distance;
    const bool need_hold = clear_s > ego_s;
    const double hold_end = std::max(ego_s + min_span, clear_s);
    // Finish regaining the borrowed offset before the front reaches the blocker.
    // Spreading this transition all the way to the clearance point can cut
    // through the near side of the obstacle even if the final return is late.
    const double settle_end = std::clamp(conflict_start, ego_s + min_span, hold_end);
    const double step = parameters_->return_extension_step;
    const double return_span = extended_return_path_ ? min_span : length;
    const size_t first_end =
      index_at(std::max(end_s + step, (need_hold ? hold_end : ego_s) + return_span));
    for (size_t end = first_end; end < arc.size() && arc[end] <= cap_s;
         end = std::max(end + 1, index_at(arc[end] + step - 1e-6))) {
      for (const double hold_offset : {offset, committed_shift_}) {
        if (std::chrono::steady_clock::now() >= deadline) {
          return false;
        }
        const double first_end_s = need_hold ? settle_end : arc[end];
        const lateral_transition::LateralSegment first(
          offset, slope, second, need_hold ? hold_offset : 0.0, first_end_s - ego_s);
        const lateral_transition::LateralSegment last(
          hold_offset, 0.0, 0.0, 0.0, std::max(1e-3, arc[end] - hold_end));
        ShiftedPath candidate;
        candidate.path = reference_path_;
        candidate.path.points.clear();
        // Keep the travelled prefix. Replace the samples nearest the splice with
        // an exact ego anchor and a short approach that matches its tangent.
        constexpr double approach = 0.75;
        for (size_t i = 0; i < committed.size(); ++i) {
          if (station(committed[i].point.pose.position) >= ego_s - 1.5 * approach) {
            break;
          }
          candidate.path.points.push_back(committed[i]);
          candidate.shift_length.push_back(path.shift_length.at(i));
        }
        auto anchor = points[ego_idx - 1];
        anchor.point.longitudinal_velocity_mps = std::min(
          anchor.point.longitudinal_velocity_mps, points[ego_idx].point.longitudinal_velocity_mps);
        anchor.point.pose = autoware_utils::calc_offset_pose(
          ego, -approach, 0.5 * curvature * approach * approach, 0.0);
        anchor.point.pose.orientation =
          autoware_utils::create_quaternion_from_yaw(yaw - curvature * approach);
        const size_t splice = candidate.path.points.size();
        candidate.path.points.push_back(anchor);
        candidate.shift_length.push_back(offset - slope * approach);
        anchor.point.pose = ego;
        candidate.path.points.push_back(anchor);
        candidate.shift_length.push_back(offset);
        const auto append = [&](auto point, const double sample_s) {
          const bool finishing = need_hold && sample_s > hold_end;
          const auto & part = finishing ? last : first;
          const double ds = sample_s - (finishing ? hold_end : ego_s);
          const double lateral = part.value(ds);
          const double reference_heading = tf2::getYaw(point.point.pose.orientation);
          point.point.pose = autoware_utils::calc_offset_pose(point.point.pose, 0.0, lateral, 0.0);
          point.point.pose.orientation = autoware_utils::create_quaternion_from_yaw(
            reference_heading + std::atan(part.slope(ds)));
          candidate.path.points.push_back(std::move(point));
          candidate.shift_length.push_back(lateral);
        };
        // The measured splice may be much shorter than the regular output interval.
        // Sample it explicitly so both turns survive downstream spline resampling.
        constexpr double splice_interval = 0.25;
        if (need_hold) {
          for (double sample_s = ego_s + splice_interval;
               sample_s < settle_end + 0.5 * splice_interval; sample_s += splice_interval) {
            const auto sample =
              autoware::motion_utils::calcLongitudinalOffsetPose(points, size_t{0}, sample_s);
            if (sample) {
              auto point = points[index_at(sample_s)];
              point.point.pose = *sample;
              append(std::move(point), sample_s);
            }
          }
        }
        const double sample_start = need_hold ? settle_end + 0.5 * splice_interval : ego_s + 0.25;
        for (size_t i = index_at(sample_start); i < points.size(); ++i) {
          append(points[i], arc[i]);
        }
        if (need_hold) {
          // Match lane-change avoidance's fallback lateral acceleration when no
          // map is available. Apply the limit only through the compact splice.
          constexpr double lateral_acceleration = 0.2;
          auto & samples = candidate.path.points;
          const size_t settle_sample = static_cast<size_t>(std::distance(
            samples.begin(),
            std::find_if(samples.begin() + splice + 2, samples.end(), [&](const auto & point) {
              return station(point.point.pose.position) > settle_end + splice_interval;
            })));
          double peak_curvature = 0.0;
          for (size_t i = splice; i + 1 < settle_sample; ++i) {
            const auto & from = samples[i].point.pose;
            const auto & to = samples[i + 1].point.pose;
            const double distance = autoware_utils::calc_distance2d(from, to);
            if (distance > 1e-6) {
              peak_curvature = std::max(
                peak_curvature, std::abs(
                                  autoware_utils::normalize_radian(
                                    tf2::getYaw(to.orientation) - tf2::getYaw(from.orientation))) /
                                  distance);
            }
          }
          if (peak_curvature > 1e-6) {
            const auto speed_limit =
              static_cast<float>(std::sqrt(lateral_acceleration / peak_curvature));
            for (size_t i = splice; i < settle_sample; ++i) {
              auto & speed = samples[i].point.longitudinal_velocity_mps;
              speed = std::clamp(speed, -speed_limit, speed_limit);
            }
          }
        }
        const auto candidate_check_end_s = [&]() -> std::optional<double> {
          if (candidate.path.points.size() < 2) {
            return std::nullopt;
          }
          const double end_pos_s = autoware::motion_utils::calcSignedArcLength(
            candidate.path.points, candidate.path.points.front().point.pose.position,
            points[end].point.pose.position);
          if (!std::isfinite(end_pos_s)) {
            return std::nullopt;
          }
          return end_pos_s + calcPostReturnCheckMargin(return_span);
        }();
        if (validate(candidate, splice, candidate_check_end_s)) {
          auto trial_lines = lines;
          auto & tail = trial_lines.back();
          tail.start = *base;
          tail.end = points[end].point.pose;
          tail.start_shift_length = offset;
          path_shifter_.setShiftLines(trial_lines);
          extended_return_path_ = candidate;
          path = std::move(candidate);
          RCLCPP_INFO(
            getLogger(),
            "[SIMPLE_AVOIDANCE] return delayed %.2f m phase=RETURNING advance=%.2f m "
            "ego_speed=%.3f",
            arc[end] - initial_end, arc[end] - end_s,
            planner_data_->self_odometry->twist.twist.linear.x);
          return true;
        }
        if (!need_hold) {
          break;
        }
      }
    }
    return false;
  }

  for (double next_start = std::max(clear_s, start_s + parameters_->return_extension_step);
       next_start + length <= cap_s && std::chrono::steady_clock::now() < deadline;
       next_start += parameters_->return_extension_step) {
    const size_t next_start_idx = index_at(next_start);
    const size_t next_end_idx = index_at(arc[next_start_idx] + length);
    if (next_end_idx >= arc.size() || arc[next_end_idx] > cap_s) {
      break;
    }

    auto trial_lines = lines;
    auto trial_shifter = path_shifter_;
    auto & tail = trial_lines.back();
    tail.start = points[next_start_idx].point.pose;
    tail.end = points[next_end_idx].point.pose;
    trial_shifter.setShiftLines(trial_lines);
    ShiftedPath candidate;
    if (!trial_shifter.generate(&candidate)) {
      continue;
    }
    setOrientation(&candidate.path);
    if (!validate(candidate, ego_idx, calcAvoidanceCheckEndS(candidate.path, trial_lines))) {
      continue;
    }
    path_shifter_ = std::move(trial_shifter);
    path = std::move(candidate);
    RCLCPP_INFO(
      getLogger(), "[SIMPLE_AVOIDANCE] return delayed %.2f m phase=HOLD_OFFSET advance=%.2f m",
      arc[next_end_idx] - initial_end, arc[next_end_idx] - end_s);
    return true;
  }
  return false;
}

bool SimpleAvoidanceModule::isGeneratedPathContinuous(const ShiftedPath & path) const
{
  if (prev_output_.path.points.empty() || path.path.points.empty()) {
    return prev_output_.path.points.empty();
  }
  const auto & ego_position = getEgoPose().position;
  const double previous_shift = getClosestShiftLength(prev_output_, ego_position);
  const double generated_shift = getClosestShiftLength(path, ego_position);
  constexpr double max_lateral_jump = 0.1;
  return std::abs(previous_shift - generated_shift) <= max_lateral_jump;
}

bool SimpleAvoidanceModule::isCommitmentDetected() const
{
  const auto shift_lines = path_shifter_.getShiftLines();
  if (shift_lines.empty() || reference_path_.points.empty()) {
    return false;
  }
  const size_t ego_idx = planner_data_->findEgoIndex(reference_path_.points);
  const double ego_shift = getClosestShiftLength(prev_output_, getEgoPose().position);
  const double distance_to_shift_start = autoware::motion_utils::calcSignedArcLength(
    reference_path_.points, getEgoPose().position, shift_lines.front().start.position);
  const double commitment_lead_distance =
    std::max(0.0, parameters_->commitment_distance_before_shift_start);
  const double actual_lateral_offset = getEgoLateralOffsetToReference();
  const double lateral_tracking_error = calcLateralTrackingError(ego_shift, actual_lateral_offset);
  const bool within_commitment_window =
    isWithinCommitmentWindow(distance_to_shift_start, commitment_lead_distance);
  const bool committed =
    within_commitment_window || ego_idx >= shift_lines.front().start_idx || isEgoOnShiftLine() ||
    std::abs(actual_lateral_offset) > parameters_->lateral_execution_threshold ||
    std::abs(path_shifter_.getBaseOffset()) > parameters_->lateral_execution_threshold;
  RCLCPP_INFO_THROTTLE(
    getLogger(), *clock_, 1000,
    "[SIMPLE_AVOIDANCE] commitment diagnostics: distance_to_shift_start=%.2fm "
    "commitment_lead_distance=%.2fm expected_current_shift=%.2fm actual_lateral_offset=%.2fm "
    "lateral_tracking_error=%.2fm lifecycle_state=%s committed=%d",
    distance_to_shift_start, commitment_lead_distance, ego_shift, actual_lateral_offset,
    lateral_tracking_error, toString(lifecycle_state_), committed);
  return committed;
}

bool SimpleAvoidanceModule::hasReusablePreviousPath() const
{
  if (prev_output_.path.points.size() < 2) {
    return false;
  }
  const auto & ego_position = getEgoPose().position;
  const size_t ego_idx = planner_data_->findEgoIndex(prev_output_.path.points);
  if (ego_idx >= prev_output_.path.points.size() - 1) {
    return false;
  }
  constexpr double minimum_forward_coverage = 1.0;
  return autoware::motion_utils::calcSignedArcLength(
           prev_output_.path.points, ego_position,
           prev_output_.path.points.back().point.pose.position) >= minimum_forward_coverage;
}

// Select the continuous range between the first and last source boundaries touched by
// the body. Intermediate lanes may be traversed wholly within the neighbor.
lanelet::ConstLanelets requiredBorrowSources(
  const lanelet::ConstLanelets & sources, const bool left, const PathWithLaneId & path,
  const size_t first, const autoware_utils::LinearRing2d & body, const double margin,
  const lanelet::ConstLanelets & committed_neighbors, const geometry_msgs::msg::Pose * ego_pose)
{
  if (first >= path.points.size() || body.empty()) {
    return {};
  }
  double radius = 0.0;
  for (const auto & p : body) {
    radius = std::max(radius, std::hypot(p.x(), p.y()));
  }
  // The original crossing can already be behind ego. Anchor the range at any
  // still occupied, committed neighbor before looking for future crossings.
  std::vector<lanelet::Id> occupied_boundaries;
  if (ego_pose && !committed_neighbors.empty()) {
    autoware_utils::Polygon2d ego_body;
    ego_body.outer() = autoware_utils::transform_vector(body, autoware_utils::pose2transform(*ego_pose));
    boost::geometry::correct(ego_body);
    for (const auto & neighbor : committed_neighbors) {
      autoware_utils::Polygon2d lane;
      for (const auto & point : neighbor.polygon2d().basicPolygon()) {
        lane.outer().emplace_back(point.x(), point.y());
      }
      boost::geometry::correct(lane);
      if (boost::geometry::is_valid(lane) && boost::geometry::intersects(ego_body, lane)) {
        occupied_boundaries.push_back((left ? neighbor.rightBound() : neighbor.leftBound()).id());
      }
    }
  }

  size_t begin = sources.size();
  size_t end = 0;
  for (size_t n = 0; n < sources.size(); ++n) {
    const auto boundary = left ? sources[n].leftBound() : sources[n].rightBound();
    if (std::find(occupied_boundaries.begin(), occupied_boundaries.end(), boundary.id()) !=
        occupied_boundaries.end()) {
      begin = std::min(begin, n);
      end = n;
      continue;
    }
    autoware_utils::LineString2d line;
    appendLaneletBoundary(line, boundary);
    BoundaryRTree tree;
    insertLineSegments(line, tree);
    for (size_t i = first; i < path.points.size(); ++i) {
      const auto & from = path.points[i == first ? i : i - 1].point.pose;
      const auto & to = path.points[i].point.pose;
      const autoware_utils::Segment2d segment{
        {from.position.x, from.position.y}, {to.position.x, to.position.y}};
      const auto box = boost::geometry::return_envelope<autoware_utils::Box2d>(segment);
      const auto query = boost::geometry::index::intersects(expandBox(box, radius + margin));
      if (tree.qbegin(query) == tree.qend()) {
        continue;
      }
      // Enclose intermediate rotations as well as translations between path samples.
      const auto delta = std::abs(
        autoware_utils::normalize_radian(
          tf2::getYaw(to.orientation) - tf2::getYaw(from.orientation)));
      const auto steps = std::max(1, static_cast<int>(std::ceil(delta / (M_PI / 180.0))));
      const double padding = margin + radius * (1.0 - std::cos(delta / (2.0 * steps)));
      auto previous = autoware_utils::transform_vector(body, autoware_utils::pose2transform(from));
      bool touched = false;
      for (int step = 1; step <= steps && !touched; ++step) {
        const auto pose = autoware_utils::calc_interpolated_pose(
          from, to, static_cast<double>(step) / steps, false);
        auto next = autoware_utils::transform_vector(body, autoware_utils::pose2transform(pose));
        autoware_utils::MultiPoint2d corners;
        corners.insert(corners.end(), previous.begin(), previous.end());
        corners.insert(corners.end(), next.begin(), next.end());
        autoware_utils::Polygon2d swept;
        boost::geometry::convex_hull(corners, swept);
        for (auto it = tree.qbegin(query); it != tree.qend(); ++it) {
          if (boost::geometry::distance(swept, *it) <= padding) {
            touched = true;
            break;
          }
        }
        previous = std::move(next);
      }
      if (touched) {
        begin = std::min(begin, n);
        end = n;
        break;
      }
    }
  }
  if (begin == sources.size()) {
    return {};
  }
  return {sources.begin() + begin, sources.begin() + end + 1};
}

void SimpleAvoidanceModule::updateAdjacentLaneContext(
  const double shift_length, const PathWithLaneId * candidate, const bool include_occupied_committed)
{
  adjacent_lanelets_.clear();
  adjacent_lane_is_left_.reset();
  opposite_lane_borrowing_ = false;
  if (
    std::abs(shift_length) < 1.0e-3 || current_lanelets_.empty() || !planner_data_->route_handler) {
    return;
  }

  const bool borrow_left = shift_length > 0.0;
  const auto & handler = *planner_data_->route_handler;
  const auto graph = handler.getRoutingGraphPtr();
  if (!graph) {
    return;
  }

  lanelet::ConstLanelets adjacent;
  std::optional<bool> opposite;
  const auto ego_pose = getEgoPose();
  const auto sources = candidate && !candidate->points.empty()
                         ? requiredBorrowSources(
                             current_lanelets_, borrow_left, *candidate,
                             planner_data_->findEgoIndex(candidate->points),
                             planner_data_->parameters.vehicle_info.createFootprint(),
                             parameters_->road_boundary_margin, committed_adjacent_lanelets_,
                             include_occupied_committed ? &ego_pose : nullptr)
                         : current_lanelets_;
  for (const auto & source : sources) {
    const auto boundary = borrow_left ? source.leftBound() : source.rightBound();
    const auto matches_boundary = [&](const auto & neighbor) {
      return (borrow_left ? neighbor.rightBound() : neighbor.leftBound()).id() == boundary.id();
    };
    const auto same = borrow_left ? graph->left(source) : graph->right(source);
    std::optional<lanelet::ConstLanelet> neighbor;
    bool is_opposite = false;
    if (same && matches_boundary(*same)) {
      neighbor = *same;
    } else if (
      parameters_->enable_opposite_lane_borrowing &&
      active_trailer_configuration_.geometries.empty() &&
      boundary.attributeOr("subtype", std::string{}) == "dashed") {
      const auto candidates = borrow_left ? handler.getLeftOppositeLanelets(source)
                                          : handler.getRightOppositeLanelets(source);
      if (candidates.size() == 1 && matches_boundary(candidates.front().invert())) {
        neighbor = candidates.front().invert();
        is_opposite = true;
      }
    }
    if (!neighbor || (opposite && *opposite != is_opposite)) {
      std::string sequence;
      for (const auto & lane : sources) {
        sequence += std::to_string(lane.id()) + " ";
      }
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 500,
        "[SIMPLE_BORROW] target=%s side=%s sources=[%s] first_failed_lane=%ld boundary=%ld "
        "subtype=%s reason=%s",
        active_target_ ? active_target_->uuid.c_str() : "unset", borrow_left ? "left" : "right",
        sequence.c_str(), source.id(), boundary.id(),
        boundary.attributeOr("subtype", std::string{}).c_str(),
        neighbor ? "direction_change"
                 : (boundary.attributeOr("subtype", std::string{}) == "dashed"
                      ? "no_neighbor"
                      : "boundary_not_crossable"));
      return;
    }
    opposite = is_opposite;
    if (!adjacent.empty()) {
      if (adjacent.back().id() == neighbor->id()) {
        continue;
      }
      if (
        adjacent.back().leftBound().back().id() != neighbor->leftBound().front().id() ||
        adjacent.back().rightBound().back().id() != neighbor->rightBound().front().id()) {
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 500,
          "[SIMPLE_BORROW] reason=disconnected first_failed_lane=%ld boundary=%ld", source.id(),
          boundary.id());
        return;
      }
    }
    adjacent.push_back(*neighbor);
  }
  adjacent_lanelets_ = std::move(adjacent);
  opposite_lane_borrowing_ = opposite.value_or(false);
  if (!adjacent_lanelets_.empty()) {
    adjacent_lane_is_left_ = borrow_left;
  }
}

bool SimpleAvoidanceModule::isAdjacentLaneOccupied(
  const AvoidanceTarget & target, const double shift_length) const
{
  if (!planner_data_->dynamic_object || adjacent_lanelets_.empty()) {
    return false;
  }

  const double ego_speed = std::abs(planner_data_->self_odometry->twist.twist.linear.x);
  const double transition_distance = std::max(
    autoware::motion_utils::calc_longitudinal_dist_from_jerk(
      std::abs(shift_length), parameters_->shifting_lateral_jerk,
      std::max(ego_speed, parameters_->min_shifting_speed)),
    parameters_->min_shifting_distance);
  const double corridor_end = target.longitudinal_distance + target.object_half_length +
                              parameters_->return_distance_after_object + transition_distance;
  // Only check from ego rear bumper forward; ignore static objects (handled by swept-path
  // collision checking in validateCandidateObjectSafety).
  const double corridor_start = -std::max(0.0, planner_data_->parameters.base_link2rear);

  for (const auto & object : planner_data_->dynamic_object->objects) {
    const auto uuid = autoware_utils_uuid::to_hex_string(object.object_id);
    if (uuid == target.uuid) {
      continue;
    }
    const auto & velocity = object.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(velocity.x, velocity.y) < parameters_->th_moving_speed) {
      continue;
    }
    if (!isObjectOverlappingLanelets(object, adjacent_lanelets_)) {
      continue;
    }
    const auto & position = object.kinematics.initial_pose_with_covariance.pose.position;
    const double longitudinal = autoware::motion_utils::calcSignedArcLength(
      reference_path_.points, planner_data_->self_odometry->pose.pose.position, position);
    if (longitudinal >= corridor_start && longitudinal <= corridor_end) {
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 500, "[SIMPLE_BORROW] reason=occupied target=%s object=%s",
        target.uuid.c_str(), uuid.c_str());
      return true;
    }
  }
  return false;
}

bool SimpleAvoidanceModule::hasOppositeLaneConflict() const
{
  if (!opposite_lane_borrowing_) {
    unknown_opposite_confirm_counts_.clear();
    return false;
  }
  if (!planner_data_->dynamic_object) {
    return true;
  }

  const double rear_limit = -std::max(0.0, planner_data_->parameters.base_link2rear);
  const auto ego_pos = planner_data_->self_odometry->pose.pose.position;
  std::unordered_map<std::string, size_t> next_unknown_counts;
  constexpr size_t unknown_confirm_frames = 2;

  for (auto object : planner_data_->dynamic_object->objects) {
    const auto uuid = autoware_utils_uuid::to_hex_string(object.object_id);
    // Exclude the active avoidance target itself so wide targets touching the centerline cannot
    // self-lock opposite-lane borrowing.
    if (active_target_.has_value() && uuid == active_target_->uuid) {
      continue;
    }
    const auto & velocity = object.kinematics.initial_twist_with_covariance.twist.linear;
    // Skip stationary objects: swept-path collision checks in validateCandidateObjectSafety
    // determine whether any static object actually intrudes into the planned avoidance corridor.
    if (std::hypot(velocity.x, velocity.y) < parameters_->th_moving_speed) {
      continue;
    }

    const auto is_forward_point = [&](const geometry_msgs::msg::Point & point) {
      if (reference_path_.points.size() < 2) {
        return true;
      }
      const double lon =
        autoware::motion_utils::calcSignedArcLength(reference_path_.points, ego_pos, point);
      return lon >= rear_limit;
    };

    const char * hit_detail = nullptr;
    const auto & current_pos = object.kinematics.initial_pose_with_covariance.pose.position;
    if (
      is_forward_point(current_pos) && isObjectOverlappingLanelets(object, adjacent_lanelets_)) {
      hit_detail = "current_footprint";
    } else {
      bool has_prediction = false;
      for (const auto & predicted : object.kinematics.predicted_paths) {
        has_prediction |= predicted.path.size() >= 2;
        for (const auto & pose : predicted.path) {
          object.kinematics.initial_pose_with_covariance.pose = pose;
          if (
            is_forward_point(pose.position) &&
            isObjectOverlappingLanelets(object, adjacent_lanelets_)) {
            hit_detail = "predicted_footprint";
            break;
          }
        }
        if (hit_detail != nullptr) {
          break;
        }
      }
      if (hit_detail == nullptr && !has_prediction && is_forward_point(current_pos)) {
        hit_detail = "missing_prediction";
      }
    }

    if (hit_detail == nullptr) {
      continue;
    }

    const bool is_unknown =
      object.classification.empty() ||
      object.classification.front().label ==
        autoware_perception_msgs::msg::ObjectClassification::UNKNOWN;
    if (is_unknown) {
      const size_t count = unknown_opposite_confirm_counts_[uuid] + 1;
      next_unknown_counts[uuid] = count;
      if (count < unknown_confirm_frames) {
        continue;
      }
    }

    unknown_opposite_confirm_counts_ = std::move(next_unknown_counts);
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 500, "[SIMPLE_BORROW] reason=opposite_conflict detail=%s object=%s",
      hit_detail, uuid.c_str());
    return true;
  }

  unknown_opposite_confirm_counts_ = std::move(next_unknown_counts);
  return false;
}

double SimpleAvoidanceModule::calcPostReturnCheckMargin(const double return_length) const
{
  const double front = std::max(0.0, planner_data_->parameters.base_link2front);
  const double configured = parameters_->post_return_check_min_distance;
  const double minimum = std::isfinite(configured) && configured >= 0.0
                           ? configured
                           : parameters_->return_distance_after_object;
  return std::max(minimum, return_length - front);
}

std::optional<double> SimpleAvoidanceModule::calcAvoidanceCheckEndS(
  const PathWithLaneId & path, const ShiftLineArray & shift_lines) const
{
  if (path.points.size() < 2 || shift_lines.empty()) {
    return std::nullopt;
  }
  const auto & returning = shift_lines.back();
  if (std::abs(returning.end_shift_length) > 1e-3) {
    return std::nullopt;
  }
  const double start_s = autoware::motion_utils::calcSignedArcLength(
    path.points, path.points.front().point.pose.position, returning.start.position);
  const double end_s = autoware::motion_utils::calcSignedArcLength(
    path.points, path.points.front().point.pose.position, returning.end.position);
  if (!std::isfinite(start_s) || !std::isfinite(end_s) || end_s <= start_s) {
    return std::nullopt;
  }
  return end_s + calcPostReturnCheckMargin(end_s - start_s);
}

InfeasibleReason SimpleAvoidanceModule::validateCandidateObjectSafety(
  const PathWithLaneId & path, const double clearance, size_t * conflict_index,
  size_t * object_index, const std::optional<double> max_check_arc_length) const
{
  if (!planner_data_->dynamic_object || path.points.empty()) {
    return InfeasibleReason::NONE;
  }

  std::vector<autoware_utils::Polygon2d> object_polygons;
  object_polygons.reserve(planner_data_->dynamic_object->objects.size());
  for (const auto & object : planner_data_->dynamic_object->objects) {
    object_polygons.push_back(autoware_utils::to_polygon2d(object));
  }

  const auto local_footprint = planner_data_->parameters.vehicle_info.createFootprint();
  const size_t ego_index = planner_data_->findEgoIndex(path.points);
  const auto footprint_at = [&](const auto & pose) {
    autoware_utils::Polygon2d footprint;
    footprint.outer() =
      autoware_utils::transform_vector(local_footprint, autoware_utils::pose2transform(pose));
    boost::geometry::correct(footprint);
    return footprint;
  };
  auto previous = footprint_at(getEgoPose());
  const auto ego_s = autoware::motion_utils::calcSignedArcLength(
    path.points, path.points[ego_index].point.pose.position, getEgoPose().position);
  const size_t first =
    ego_s > 0.0 && ego_index + 1 < path.points.size() ? ego_index + 1 : ego_index;
  double current_s = 0.0;
  for (size_t i = 1; i <= first && i < path.points.size(); ++i) {
    current_s += autoware_utils::calc_distance2d(path.points[i - 1], path.points[i]);
  }
  for (size_t i = first; i < path.points.size(); ++i) {
    if (i > first) {
      current_s += autoware_utils::calc_distance2d(path.points[i - 1], path.points[i]);
    }
    if (max_check_arc_length && current_s > *max_check_arc_length) {
      break;
    }
    auto footprint = footprint_at(path.points[i].point.pose);
    autoware_utils::MultiPoint2d corners;
    corners.insert(corners.end(), previous.outer().begin(), previous.outer().end());
    corners.insert(corners.end(), footprint.outer().begin(), footprint.outer().end());
    autoware_utils::Polygon2d swept;
    boost::geometry::convex_hull(corners, swept);
    for (size_t j = 0; j < object_polygons.size(); ++j) {
      const auto & polygon = object_polygons[j];
      if (
        !boost::geometry::disjoint(swept, polygon) ||
        (clearance > 0.0 && boost::geometry::distance(swept, polygon) < clearance)) {
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 500,
          "[SIMPLE_BORROW] reason=vehicle_collision object=%s path_index=%zu",
          autoware_utils_uuid::to_hex_string(planner_data_->dynamic_object->objects[j].object_id)
            .c_str(),
          i);
        if (conflict_index) *conflict_index = i;
        if (object_index) *object_index = j;
        return InfeasibleReason::VEHICLE_COLLISION;
      }
    }
    previous = std::move(footprint);
  }
  return InfeasibleReason::NONE;
}

BehaviorModuleOutput SimpleAvoidanceModule::make_safe_stop_output() const
{
  auto output = getPreviousModuleOutput();
  const auto fallback_path = output.path.points.empty() ? reference_path_ : output.path;
  output.path =
    make_safe_stop_path(prev_output_.path, fallback_path, *planner_data_->self_odometry);
  if (!reference_path_.points.empty()) {
    output.reference_path = reference_path_;
  } else if (output.reference_path.points.empty()) {
    output.reference_path = output.path;
  }
  return output;
}

BehaviorModuleOutput SimpleAvoidanceModule::handlePathGenerationFailure(
  const PassThroughDebugInfo & debug_info)
{
  logPassThroughDetails(
    getLogger(), *clock_, InfeasibleReason::PATH_GENERATION_FAILED, debug_info, *parameters_,
    planner_data_->parameters.vehicle_width / 2.0);
  if (isCommittedOrReturning()) {
    return stopCommitted(InfeasibleReason::PATH_GENERATION_FAILED);
  }
  const auto now = clock_->now();
  if (!path_generation_failure_started_.has_value()) {
    path_generation_failure_started_ = now;
  }

  AvoidanceLifecycleObservation observation;
  observation.state = lifecycle_state_;
  observation.generation_succeeded = false;
  observation.has_continuous_previous_path = hasReusablePreviousPath();
  observation.failure_duration = (now - *path_generation_failure_started_).seconds();
  const auto decision = decideAvoidanceLifecycle(
    observation, parameters_->path_generation_failure_timeout,
    parameters_->completion_stable_count);
  lifecycle_state_ = decision.next_state;

  if (decision.action == AvoidanceLifecycleAction::CANCEL_CANDIDATE) {
    path_shifter_.setShiftLines({});
    prev_output_ = ShiftedPath{};
    path_generation_failure_started_.reset();
    return passThrough(InfeasibleReason::PATH_GENERATION_FAILED, debug_info);
  }
  if (decision.action == AvoidanceLifecycleAction::KEEP_LAST_VALID_PATH) {
    // A previously valid path is not safe to reuse after the current candidate failed: its
    // obstacle clearance and longitudinal stop point may already be stale. Fail closed with a
    // deterministic stop instead of silently publishing stale avoidance geometry.
    debug_data_.last_reason = InfeasibleReason::PATH_GENERATION_FAILED;
    return make_safe_stop_output();
  }
  debug_data_.last_reason = InfeasibleReason::PATH_GENERATION_FAILED;
  return make_safe_stop_output();
}

BehaviorModuleOutput SimpleAvoidanceModule::passThrough(
  const InfeasibleReason reason, const PassThroughDebugInfo & debug_info) const
{
  debug_data_.last_reason = reason;
  const double ego_half_width = planner_data_->parameters.vehicle_width / 2.0;
  logPassThroughDetails(getLogger(), *clock_, reason, debug_info, *parameters_, ego_half_width);

  auto output = getPreviousModuleOutput();
  if (output.path.points.empty() && !reference_path_.points.empty()) {
    output.path = reference_path_;
    output.reference_path = reference_path_;
  }
  if (output.path.points.empty()) {
    output = make_safe_stop_output();
  }
  return output;
}

PathWithLaneId SimpleAvoidanceModule::cropOutputPath(PathWithLaneId path) const
{
  if (!path.points.empty()) {
    const auto & p = planner_data_->parameters;
    path.points = autoware::motion_utils::cropPoints(
      path.points, getEgoPose().position, planner_data_->findEgoSegmentIndex(path.points),
      p.forward_path_length, p.backward_path_length + p.input_path_interval);
  }
  return path;
}

InfeasibleReason SimpleAvoidanceModule::validatePublishedRoadBoundary(
  const PathWithLaneId & path) const
{
  const auto raw = validateVehicleRoadBoundary(path);
  const double interval = planner_data_->parameters.output_path_interval;
  if (raw != InfeasibleReason::NONE || !std::isfinite(interval) || interval <= 0.0) {
    return raw;
  }
  // The manager recomputes headings with a spline after dispatching the modules. Check
  // those headings too: a rear corner may cross the source boundary even when the shift
  // line and its unsampled footprint stay inside.
  auto cropped = cropOutputPath(path);
  if (cropped.points.size() < 2) {
    return InfeasibleReason::PATH_GENERATION_FAILED;
  }
  const auto published = utils::resamplePathWithSpline(cropped, interval, true);
  return validateVehicleRoadBoundary(published);
}

BehaviorModuleOutput SimpleAvoidanceModule::adjustDrivableArea(const ShiftedPath & path) const
{
  auto out = getPreviousModuleOutput();
  const auto & dp = planner_data_->drivable_area_expansion_parameters;
  auto output_path = cropOutputPath(path.path);
  if (output_path.points.empty()) {
    return make_safe_stop_output();
  }

  auto drivable_lanes = utils::generateDrivableLanes(current_lanelets_);
  if (adjacent_lane_is_left_) {
    const bool left = *adjacent_lane_is_left_;
    for (auto & lanes : drivable_lanes) {
      const auto boundary_id =
        (left ? lanes.left_lane.leftBound() : lanes.right_lane.rightBound()).id();
      for (const auto & adjacent : adjacent_lanelets_) {
        if ((left ? adjacent.rightBound() : adjacent.leftBound()).id() == boundary_id) {
          (left ? lanes.left_lane : lanes.right_lane) = adjacent;
          break;
        }
      }
    }
  }
  const auto shorten_lanes = utils::cutOverlappedLanes(output_path, drivable_lanes);
  if (output_path.points.empty()) {
    return make_safe_stop_output();
  }
  const auto expanded_lanes =
    utils::expandLanelets(shorten_lanes, 0.0, 0.0, dp.drivable_area_types_to_skip);

  for (auto & point : output_path.points) {
    point.point.longitudinal_velocity_mps =
      std::clamp(point.point.longitudinal_velocity_mps, -2.0F, 2.0F);
  }
  out.path = std::move(output_path);
  if (!reference_path_.points.empty()) {
    out.reference_path = reference_path_;
  }
  DrivableAreaInfo new_drivable_area;
  new_drivable_area.drivable_lanes = expanded_lanes;
  new_drivable_area.is_already_expanded = true;
  out.drivable_area_info =
    utils::combineDrivableAreaInfo(getPreviousModuleOutput().drivable_area_info, new_drivable_area);
  out.drivable_area_info.is_already_expanded = true;
  return out;
}

void SimpleAvoidanceModule::prepareUnarticulatedPath(const AvoidanceTarget & target)
{
  const double ego_half_width = planner_data_->parameters.vehicle_width / 2.0;
  std::vector<PreparedPath> lateral_shortage;
  std::optional<PreparedPath> blocked_return;

  const auto generate = [&](const ShiftLengthResult & shift, const double minimum_transition) {
    const auto proposed = buildShiftLines(target, shift.shift_length, 0.0, minimum_transition);
    if (proposed.empty()) {
      return std::optional<PreparedPath>{};
    }
    PreparedPath trial;
    trial.shift = shift;
    trial.lines = mergeShiftLines(path_shifter_.getShiftLines(), proposed);
    auto shifter = path_shifter_;
    shifter.setShiftLines(trial.lines);
    if (!shifter.generate(&trial.path) || trial.path.path.points.empty()) {
      return std::optional<PreparedPath>{};
    }
    setOrientation(&trial.path.path);
    return std::optional<PreparedPath>{std::move(trial)};
  };
  const auto source_fits = [&](PreparedPath & trial) {
    if (
      validateCandidateObjectSafety(
        trial.path.path, 0.0, nullptr, nullptr,
        calcAvoidanceCheckEndS(trial.path.path, trial.lines)) == InfeasibleReason::NONE) {
      prepared_path_ = std::move(trial);
      return true;
    }
    if (!blocked_return) {
      blocked_return = std::move(trial);
    }
    return false;
  };

  // Try both minimum offsets against the source lane before considering any borrowed lane.
  for (const bool left : {target.lateral_offset < 0.0, target.lateral_offset >= 0.0}) {
    const auto shift = calcShiftLength(target, *parameters_, ego_half_width, left);
    if (shift.reason != InfeasibleReason::NONE) {
      continue;
    }
    // Prefer the gentler in-lane geometry before committing. A short path that just fits at
    // one output sample phase can exceed the road boundary when the crop rolls forward.
    constexpr double in_lane_transition_distance = 8.0;
    auto gentle = generate(shift, in_lane_transition_distance);
    const bool gentle_fits_road =
      gentle && validatePublishedRoadBoundary(gentle->path.path) == InfeasibleReason::NONE;
    if (gentle_fits_road && source_fits(*gentle)) {
      return;
    }

    auto trial = generate(shift, 0.0);
    if (!trial) {
      continue;
    }
    const auto road = validatePublishedRoadBoundary(trial->path.path);
    if (road == InfeasibleReason::NONE) {
      if (source_fits(*trial)) {
        return;
      }
    } else if (
      !gentle_fits_road && (road == InfeasibleReason::ROAD_BOUNDARY ||
                            road == InfeasibleReason::FOOTPRINT_OUT_OF_BOUNDARY)) {
      lateral_shortage.push_back(std::move(*trial));
    }
  }

  std::optional<PreparedPath> borrowed_blocked_return;
  for (auto & trial : lateral_shortage) {
    updateAdjacentLaneContext(trial.shift.shift_length, &trial.path.path);
    if (
      adjacent_lanelets_.empty() || hasOppositeLaneConflict() ||
      isAdjacentLaneOccupied(target, trial.shift.shift_length)) {
      continue;
    }
    const auto boundary_reason = validatePublishedRoadBoundary(trial.path.path);
    if (boundary_reason != InfeasibleReason::NONE) {
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 500,
        "[SIMPLE_BORROW] target=%s side=%s reason=%s first_neighbor=%ld last_neighbor=%ld",
        target.uuid.c_str(), trial.shift.shift_length > 0.0 ? "left" : "right",
        toString(boundary_reason), adjacent_lanelets_.front().id(), adjacent_lanelets_.back().id());
      continue;
    }
    if (
      validateCandidateObjectSafety(
        trial.path.path, 0.0, nullptr, nullptr,
        calcAvoidanceCheckEndS(trial.path.path, trial.lines)) == InfeasibleReason::NONE) {
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 500,
        "[SIMPLE_BORROW] accepted target=%s side=%s first_neighbor=%ld last_neighbor=%ld",
        target.uuid.c_str(), trial.shift.shift_length > 0.0 ? "left" : "right",
        adjacent_lanelets_.front().id(), adjacent_lanelets_.back().id());
      prepared_path_ = std::move(trial);
      return;
    }
    if (!borrowed_blocked_return) {
      borrowed_blocked_return = std::move(trial);
    }
  }
  // A subsequent static object may block only the return. Let the existing return extension
  // logic validate that alternative, without showing a colliding candidate in the preview.
  if (!blocked_return && borrowed_blocked_return) {
    updateAdjacentLaneContext(borrowed_blocked_return->shift.shift_length, &borrowed_blocked_return->path.path);
    prepared_path_ = std::move(borrowed_blocked_return);
  } else {
    updateAdjacentLaneContext(0.0);
    prepared_path_ = std::move(blocked_return);
  }
}

BehaviorModuleOutput SimpleAvoidanceModule::plan()
{
  // Keep a monotonic callback-gap signal in the log.  ProcessingTimeTree only
  // reports completed callbacks, so it cannot explain a long interval in which
  // no tree is published.  This is observation-only and does not alter timing
  // or lifecycle decisions.
  const auto timing_now = std::chrono::steady_clock::now();
  static auto previous_plan_entry = timing_now;
  static uint64_t plan_cycle = 0;
  const auto entry_gap_ms =
    std::chrono::duration<double, std::milli>(timing_now - previous_plan_entry).count();
  previous_plan_entry = timing_now;
  ++plan_cycle;
  RCLCPP_INFO(
    getLogger(), "[SIMPLE_AVOIDANCE_TIMING] cycle=%llu entry_gap_ms=%.3f state=%s",
    static_cast<unsigned long long>(plan_cycle), entry_gap_ms, toString(lifecycle_state_));

  PassThroughDebugInfo debug_info;
  debug_info.reference_path_points = reference_path_.points.size();

  if (reference_path_.points.size() < 2) {
    if (isCommittedOrReturning()) {
      return make_safe_stop_output();
    }
    clearAvoidanceStateForPassThrough();
    debug_info.no_target = diagnoseNoTarget();
    return passThrough(InfeasibleReason::NO_TARGET, debug_info);
  }

  const auto target = active_target_;
  if (isCommittedOrReturning()) {
    return continueCommittedPath(debug_info);
  }
  if (!target.has_value()) {
    debug_info.no_target = diagnoseNoTarget();
    clearAvoidanceStateForPassThrough();
    return passThrough(InfeasibleReason::NO_TARGET, debug_info);
  }

  active_target_ = target;
  debug_data_.target = target;
  debug_info.target = target;

  const double ego_half_width = planner_data_->parameters.vehicle_width / 2.0;
  const auto shift_result =
    prepared_path_ ? prepared_path_->shift : calcShiftLength(*target, *parameters_, ego_half_width);
  if (!active_trailer_configuration_.geometries.empty()) {
    updateAdjacentLaneContext(shift_result.shift_length);
  }
  debug_info.shift = shift_result;
  if (shift_result.reason != InfeasibleReason::NONE) {
    return stopBeforeTarget(*target, shift_result.reason, debug_info);
  }

  const auto ego_speed = std::abs(planner_data_->self_odometry->twist.twist.linear.x);
  const auto feasibility_result =
    checkFeasibility(*target, shift_result.shift_length, *parameters_, ego_speed);
  debug_info.feasibility = feasibility_result;
  if (feasibility_result.reason != InfeasibleReason::NONE) {
    return stopBeforeTarget(*target, feasibility_result.reason, debug_info);
  }
  if (hasOppositeLaneConflict() || isAdjacentLaneOccupied(*target, shift_result.shift_length)) {
    return stopBeforeTarget(*target, InfeasibleReason::ADJACENT_LANE_OCCUPIED, debug_info);
  }

  ShiftedPath shifted_path;
  ShiftLineArray shift_lines;
  const auto previous_path_shifter = path_shifter_;
  if (prepared_path_) {
    shifted_path = prepared_path_->path;
    shift_lines = prepared_path_->lines;
    path_shifter_.setShiftLines(shift_lines);
  } else if (active_trailer_configuration_.geometries.empty()) {
    const double planned_base_offset = path_shifter_.getBaseOffset();
    const double actual_ego_offset = getEgoLateralOffsetToReference();
    const double base_offset_error = std::abs(planned_base_offset - actual_ego_offset);
    if (base_offset_error > parameters_->lateral_execution_threshold) {
      const auto ego_aligned_path =
        generateEgoAlignedAvoidancePath(*target, shift_result.shift_length, shift_lines);
      if (!ego_aligned_path.has_value()) {
        return handlePathGenerationFailure(debug_info);
      }
      shifted_path = *ego_aligned_path;
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 1000,
        "[SIMPLE_AVOIDANCE] realigned stale planned base offset to measured ego pose: "
        "base_offset=%.2fm actual_ego_offset=%.2fm",
        planned_base_offset, actual_ego_offset);
    } else {
      const auto proposed_lines = buildShiftLines(*target, shift_result.shift_length);
      if (proposed_lines.empty()) {
        return handlePathGenerationFailure(debug_info);
      }
      shift_lines = mergeShiftLines(path_shifter_.getShiftLines(), proposed_lines);
      path_shifter_.setShiftLines(shift_lines);
      if (!path_shifter_.generate(&shifted_path) || shifted_path.path.points.empty()) {
        RCLCPP_WARN_THROTTLE(
          getLogger(), *clock_, 1000,
          "[SIMPLE_AVOIDANCE] path_generation_failed stage=path_shifter_failure "
          "shift_lines=%zu reference_points=%zu",
          shift_lines.size(), reference_path_.points.size());
        path_shifter_ = previous_path_shifter;
        return handlePathGenerationFailure(debug_info);
      }
      setOrientation(&shifted_path.path);
    }
  } else {
    InfeasibleReason trailer_failure_reason{InfeasibleReason::TRAILER_COLLISION};
    const auto trailer_path = generateTrailerAwarePath(
      *target, shift_result.shift_length, shift_lines, trailer_failure_reason);
    if (!trailer_path.has_value()) {
      return stopForInfeasiblePath(trailer_failure_reason, debug_info);
    }
    shifted_path = *trailer_path;
    path_shifter_.setShiftLines(shift_lines);
  }
  if (parameters_->publish_steering_diagnostics) {
    const size_t ego_index = planner_data_->findEgoIndex(shifted_path.path.points);
    logPathSteeringDiagnostics(
      getLogger(), "pre_boundary_candidate", shifted_path.path, ego_index,
      planner_data_->parameters.wheel_base);
    RCLCPP_INFO(
      getLogger(),
      "[DEBUG-SA-STEER] stage=pre_boundary_candidate target_uuid=%s shift_length=%.3f "
      "required_shift=%.3f jerk_distance=%.3f transition_distance=%.3f "
      "min_shifting_distance=%.3f ego_speed=%.3f shift_lines=%zu",
      target->uuid.c_str(), shift_result.shift_length, shift_result.required_clearance,
      feasibility_result.jerk_distance, feasibility_result.transition_distance,
      feasibility_result.min_shifting_distance, feasibility_result.ego_speed, shift_lines.size());
    for (size_t i = 0; i < shift_lines.size(); ++i) {
      const auto & line = shift_lines.at(i);
      RCLCPP_INFO(
        getLogger(),
        "[DEBUG-SA-STEER] stage=pre_boundary_candidate shift_line[%zu] start_idx=%zu "
        "end_idx=%zu start_shift=%.3f end_shift=%.3f start=(%.3f,%.3f) end=(%.3f,%.3f)",
        i, line.start_idx, line.end_idx, line.start_shift_length, line.end_shift_length,
        line.start.position.x, line.start.position.y, line.end.position.x, line.end.position.y);
    }
  }
  auto object_safety_reason = validateCandidateObjectSafety(
    shifted_path.path, 0.0, nullptr, nullptr,
    calcAvoidanceCheckEndS(shifted_path.path, shift_lines));
  if (object_safety_reason == InfeasibleReason::VEHICLE_COLLISION && !shift_lines.empty()) {
    const auto saved_anchor = initial_return_end_;
    const double saved_shift = committed_shift_;
    initial_return_end_ = shift_lines.back().end.position;
    committed_shift_ = shift_result.shift_length;
    const bool extended = tryExtendReturn(shifted_path);
    if (extended) {
      object_safety_reason = InfeasibleReason::NONE;
      shift_lines = path_shifter_.getShiftLines();
    } else {
      initial_return_end_ = saved_anchor;
      committed_shift_ = saved_shift;
    }
  }
  if (object_safety_reason != InfeasibleReason::NONE) {
    path_shifter_ = previous_path_shifter;
    return stopBeforeTarget(*target, object_safety_reason, debug_info);
  }
  auto boundary_reason = validatePublishedRoadBoundary(shifted_path.path);
  if (
    adjacent_lanelets_.empty() &&
    (boundary_reason == InfeasibleReason::ROAD_BOUNDARY ||
     boundary_reason == InfeasibleReason::FOOTPRINT_OUT_OF_BOUNDARY)) {
    boundary_reason = InfeasibleReason::NO_ADJACENT_LANE;
  }
  if (boundary_reason != InfeasibleReason::NONE) {
    path_shifter_ = previous_path_shifter;
    return stopForInfeasiblePath(boundary_reason, debug_info);
  }
  debug_info.shift_lines_count = shift_lines.size();

  prev_output_ = shifted_path;
  committed_source_lanelets_ = current_lanelets_;
  committed_adjacent_lanelets_ = adjacent_lanelets_;
  committed_side_ = adjacent_lane_is_left_;
  committed_opposite_ = opposite_lane_borrowing_;
  committed_shift_ = shift_result.shift_length;
  if (!initial_return_end_ && !shift_lines.empty()) {
    initial_return_end_ = shift_lines.back().end.position;
  }
  ego_aligned_return_active_ = false;
  const bool was_committed = isCommittedOrReturning();
  lifecycle_state_ = was_committed || isCommitmentDetected() ? AvoidanceLifecycleState::COMMITTED
                                                             : AvoidanceLifecycleState::CANDIDATE;
  path_generation_failure_started_.reset();
  debug_data_.last_reason = InfeasibleReason::NONE;
  debug_data_.path_shifter = std::make_shared<PathShifter>(path_shifter_);
  path_reference_ = std::make_shared<PathWithLaneId>(getPreviousModuleOutput().reference_path);

  const double lon_margin =
    feasibility_result.dist_to_obstacle - feasibility_result.dist_to_shift_end;
  // dist_to_shift_end: longitudinal distance needed before the obstacle front edge
  // dist_to_obstacle: available longitudinal space before obstacle front edge
  // lon_margin: remaining longitudinal clearance after shift completes
  RCLCPP_INFO_THROTTLE(
    getLogger(), *clock_, 2000,
    "[SIMPLE_AVOIDANCE] avoidance path generated shift=%.2f target_lon=%.2f target_lat=%.2f "
    "required_clearance=%.2f required_before_front=%.2f dist_to_avoid_start=%.2f "
    "transition=%.2f jerk_distance=%.2f ego_speed=%.2f dist_to_shift_end=%.2f "
    "dist_to_obstacle=%.2f lon_margin=%.2f",
    shift_result.shift_length, target->longitudinal_distance, target->lateral_offset,
    shift_result.required_clearance, feasibility_result.required_start_distance_before_front,
    feasibility_result.dist_to_avoid_start, feasibility_result.transition_distance,
    feasibility_result.jerk_distance, feasibility_result.ego_speed,
    feasibility_result.dist_to_shift_end, feasibility_result.dist_to_obstacle, lon_margin);

  if (parameters_->publish_debug_marker) {
    setDebugMarkersVisualization();
  } else {
    debug_marker_.markers.clear();
  }

  return adjustDrivableArea(shifted_path);
}

CandidateOutput SimpleAvoidanceModule::planCandidate() const
{
  if (
    prepared_path_ &&
    validateCandidateObjectSafety(
      prepared_path_->path.path, 0.0, nullptr, nullptr,
      calcAvoidanceCheckEndS(prepared_path_->path.path, prepared_path_->lines)) ==
      InfeasibleReason::NONE) {
    return CandidateOutput(prepared_path_->path.path);
  }
  return CandidateOutput(getPreviousModuleOutput().path);
}

PathWithLaneId SimpleAvoidanceModule::extendBackwardLength(
  const PathWithLaneId & original_path) const
{
  const auto longest_dist_to_shift_point = [&]() {
    double max_dist = 0.0;
    for (const auto & pnt : path_shifter_.getShiftLines()) {
      max_dist = std::max(max_dist, autoware_utils::calc_distance2d(getEgoPose(), pnt.start));
    }
    return max_dist;
  }();

  constexpr double extra_margin = 10.0;
  const auto backward_length = std::max(
    planner_data_->parameters.backward_path_length, longest_dist_to_shift_point + extra_margin);

  return extendBackwardPath(reference_path_, original_path, getEgoPose().position, backward_length);
}

void SimpleAvoidanceModule::setDebugMarkersVisualization() const
{
  using marker_utils::createShiftLineMarkerArray;
  debug_marker_.markers.clear();
  if (!debug_data_.path_shifter) {
    return;
  }
  const auto markers = createShiftLineMarkerArray(
    debug_data_.path_shifter->getShiftLines(), debug_data_.path_shifter->getBaseOffset(),
    "simple_avoidance_shift_points", 0.1f, 0.6f, 1.0f, 0.4);
  autoware_utils::append_marker_array(markers, &debug_marker_);
}

}  // namespace autoware::behavior_path_planner
