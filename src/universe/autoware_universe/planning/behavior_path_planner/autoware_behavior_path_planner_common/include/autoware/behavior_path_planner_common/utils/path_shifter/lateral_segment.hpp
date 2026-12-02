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

#ifndef AUTOWARE__PATH_SHIFTER__LATERAL_SEGMENT_HPP_
#define AUTOWARE__PATH_SHIFTER__LATERAL_SEGMENT_HPP_
#include <algorithm>
#include <array>
namespace autoware::behavior_path_planner::lateral_transition
{
// Quintic Hermite segment. Derivatives are with respect to longitudinal distance.
struct LateralSegment
{
  std::array<double, 6> a;
  double length;
  LateralSegment(double y, double slope, double second, double end, double distance)
  : a{y, slope * distance, 0.5 * second * distance * distance, 0.0, 0.0, 0.0}, length(distance)
  {
    const double b0 = end - a[0] - a[1] - a[2];
    const double b1 = -a[1] - 2.0 * a[2];
    const double b2 = -2.0 * a[2];
    a[3] = 10.0 * b0 - 4.0 * b1 + 0.5 * b2;
    a[4] = -15.0 * b0 + 7.0 * b1 - b2;
    a[5] = 6.0 * b0 - 3.0 * b1 + 0.5 * b2;
  }
  double value(double s) const
  {
    const double t = std::clamp(s / length, 0.0, 1.0);
    return a[0] + t * (a[1] + t * (a[2] + t * (a[3] + t * (a[4] + t * a[5]))));
  }
  double slope(double s) const
  {
    const double t = std::clamp(s / length, 0.0, 1.0);
    return (a[1] + t * (2.0 * a[2] + t * (3.0 * a[3] + t * (4.0 * a[4] + t * 5.0 * a[5])))) /
           length;
  }
};

}  // namespace autoware::behavior_path_planner::lateral_transition
#endif
