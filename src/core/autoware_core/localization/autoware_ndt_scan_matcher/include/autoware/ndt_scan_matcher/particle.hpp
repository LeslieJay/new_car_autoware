// Copyright 2015-2019 Autoware Foundation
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

#ifndef AUTOWARE__NDT_SCAN_MATCHER__PARTICLE_HPP_
#define AUTOWARE__NDT_SCAN_MATCHER__PARTICLE_HPP_

#include <geometry_msgs/msg/pose.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <string>

namespace autoware::ndt_scan_matcher
{

struct Particle
{
  Particle(
    const geometry_msgs::msg::Pose & a_initial_pose, const geometry_msgs::msg::Pose & a_result_pose,
    const double a_score, const double a_nearest_voxel_transformation_likelihood,
    const int a_iteration, const bool a_converged)
  : initial_pose(a_initial_pose),
    result_pose(a_result_pose),
    score(a_score),
    nearest_voxel_transformation_likelihood(a_nearest_voxel_transformation_likelihood),
    iteration(a_iteration),
    converged(a_converged)
  {
  }
  geometry_msgs::msg::Pose initial_pose;
  geometry_msgs::msg::Pose result_pose;
  double score;
  double nearest_voxel_transformation_likelihood;
  int iteration;
  bool converged;
};

void push_debug_markers(
  visualization_msgs::msg::MarkerArray & marker_array, const builtin_interfaces::msg::Time & stamp,
  const std::string & map_frame_, const Particle & particle, const size_t i);

}  // namespace autoware::ndt_scan_matcher

#endif  // AUTOWARE__NDT_SCAN_MATCHER__PARTICLE_HPP_
