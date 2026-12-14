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

#pragma once

#include <autoware/behavior_path_planner_common/utils/path_shifter/path_shifter.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>

#include <lanelet2_core/primitives/Lanelet.h>

namespace autoware::behavior_path_planner
{
lanelet::ConstLanelets requiredBorrowSources(
  const lanelet::ConstLanelets & sources, bool left,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, size_t first,
  const autoware_utils::LinearRing2d & body, double margin,
  const lanelet::ConstLanelets & committed_neighbors = {},
  const geometry_msgs::msg::Pose * ego_pose = nullptr);
}
