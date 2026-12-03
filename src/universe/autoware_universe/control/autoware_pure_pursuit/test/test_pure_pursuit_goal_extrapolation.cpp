// Copyright 2026 BYD Auto.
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

#include "autoware/pure_pursuit/autoware_pure_pursuit.hpp"

#include <gtest/gtest.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <cmath>
#include <vector>

namespace
{
geometry_msgs::msg::Pose makePose(double x, double y, double yaw)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.position.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  p.orientation = tf2::toMsg(q);
  return p;
}
}  // namespace

TEST(PurePursuitGoalExtrapolationTest, UsesTerminalOrientationInsteadOfDistortedChord)
{
  // Reproduce 2026-12-02 1A/2A: last chord tilted +3.0 deg (p[-2] at y=-0.03m),
  // while terminal goal orientation is 0.0 deg at (0, 0).
  std::vector<geometry_msgs::msg::Pose> wps;
  wps.push_back(makePose(-1.5, -0.15, 0.15));
  wps.push_back(makePose(-1.0, -0.08, 0.10));
  wps.push_back(makePose(-0.56, -0.03, 0.05));
  wps.push_back(makePose(0.0, 0.0, 0.0));  // exact goal pose at yaw=0

  autoware::pure_pursuit::PurePursuit pp;
  pp.setWaypoints(wps);
  pp.setCurrentPose(makePose(-0.15, 0.03, 0.05));  // ego at lon=-0.15m, lat=+3cm, dyaw=+2.86deg
  pp.setLookaheadDistance(0.7);

  const auto res = pp.run();
  ASSERT_TRUE(res.first);

  // Target must lie on the goal ray y = 0.0 (NOT thrown to +lat by the +3 deg chord!)
  const auto tgt = pp.getLocationOfNextTarget();
  EXPECT_NEAR(tgt.y, 0.0, 1e-4);
  EXPECT_GT(tgt.x, 0.0);
  // Curvature must steer right (negative) to correct +3cm lat & +2.86deg heading
  EXPECT_LT(res.second, -0.1);
}

TEST(PurePursuitGoalExtrapolationTest, MidPathTrackingUnchanged)
{
  std::vector<geometry_msgs::msg::Pose> wps;
  for (int i = 0; i <= 50; ++i) {
    wps.push_back(makePose(0.2 * i, 0.0, 0.0));
  }

  autoware::pure_pursuit::PurePursuit pp;
  pp.setWaypoints(wps);
  pp.setCurrentPose(makePose(1.0, 0.1, 0.0));
  pp.setLookaheadDistance(2.0);

  const auto res = pp.run();
  ASSERT_TRUE(res.first);
  const auto tgt = pp.getLocationOfNextTarget();
  EXPECT_NEAR(tgt.y, 0.0, 1e-3);
  EXPECT_NEAR(tgt.x, 1.0 + std::sqrt(2.0 * 2.0 - 0.1 * 0.1), 1e-2);
  EXPECT_LT(res.second, 0.0);
}
