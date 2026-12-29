// Copyright 2022 Autoware Foundation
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

#ifndef AUTOWARE__EKF_LOCALIZER__WARNING_HPP_
#define AUTOWARE__EKF_LOCALIZER__WARNING_HPP_

#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>

namespace autoware::ekf_localizer
{

class Warning
{
public:
  explicit Warning(rclcpp::Node * node) : node_(node) {}

  void warn(const std::string & message) const
  {
    RCLCPP_WARN(node_->get_logger(), "%s", message.c_str());
  }

  void warn_throttle(
    const std::string & message, const int duration_milliseconds,
    const std::string & throttle_key = "default") const
  {
    const auto now = node_->get_clock()->now();
    bool should_log = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = last_logged_times_.find(throttle_key);
      if (it == last_logged_times_.end()) {
        last_logged_times_.emplace(throttle_key, now);
        should_log = true;
      } else {
        const int64_t elapsed_ns = (now - it->second).nanoseconds();
        const int64_t duration_ns = static_cast<int64_t>(duration_milliseconds) * 1000000LL;
        if (elapsed_ns < 0 || elapsed_ns >= duration_ns) {
          it->second = now;
          should_log = true;
        }
      }
    }
    if (should_log) {
      RCLCPP_WARN(node_->get_logger(), "%s", message.c_str());
    }
  }

private:
  rclcpp::Node * node_;
  mutable std::mutex mutex_;
  mutable std::unordered_map<std::string, rclcpp::Time> last_logged_times_;
};

}  // namespace autoware::ekf_localizer

#endif  // AUTOWARE__EKF_LOCALIZER__WARNING_HPP_
