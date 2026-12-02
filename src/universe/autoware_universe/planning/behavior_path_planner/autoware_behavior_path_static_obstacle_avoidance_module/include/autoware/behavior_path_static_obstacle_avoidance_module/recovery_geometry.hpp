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

#ifndef AUTOWARE__STATIC_RECOVERY__GEOMETRY_HPP_
#define AUTOWARE__STATIC_RECOVERY__GEOMETRY_HPP_
#include "autoware/behavior_path_static_obstacle_avoidance_module/executing_path_recovery.hpp"

#include <autoware_perception_msgs/msg/shape.hpp>
#include <geometry_msgs/msg/pose.hpp>
namespace autoware::behavior_path_planner::static_recovery
{
// Convert the canonical ROS outline into an owned world-frame vertex array.
std::vector<Point> toOutline(
  const autoware_perception_msgs::msg::Shape &, const geometry_msgs::msg::Pose &);
}  // namespace autoware::behavior_path_planner::static_recovery
#endif
