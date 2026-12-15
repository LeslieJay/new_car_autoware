// Copyright 2020 TIER IV, Inc.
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

#define EIGEN_MPL2_ONLY

#include "autoware/multi_object_tracker/tracker/trackers/vehicle_tracker.hpp"

#include "autoware/multi_object_tracker/object_model/object_model.hpp"
#include "autoware/multi_object_tracker/object_model/shapes_transform.hpp"

#include <autoware_utils_math/normalization.hpp>
#include <autoware_utils_math/unit_conversion.hpp>
#include <tf2/utils.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>

namespace autoware::multi_object_tracker
{

namespace
{

// Prediction time over which the axle-covariance blend reaches full decoupling.
constexpr double kAxleBlendTimeConstant = 1.0;  // [s]

types::DynamicObject normalizeYaw(const types::DynamicObject & object, const double reference_yaw)
{
  types::DynamicObject corrected = object;
  const double obs_yaw = tf2::getYaw(corrected.pose.orientation);
  const double yaw_diff = autoware_utils_math::normalize_radian(obs_yaw - reference_yaw);
  if (std::abs(yaw_diff) > M_PI_2) {
    tf2::Quaternion q;
    q.setRPY(0, 0, obs_yaw + M_PI);
    corrected.pose.orientation = tf2::toMsg(q);
    for (auto & pt : corrected.shape.footprint.points) {
      pt.x = -pt.x;
      pt.y = -pt.y;
    }
  }
  return corrected;
}

}  // namespace

VehicleTracker::VehicleTracker(
  const object_model::ObjectModel & object_model, const rclcpp::Time & time,
  const types::DynamicObject & object)
: Tracker(time, object),
  logger_(rclcpp::get_logger("VehicleTracker")),
  object_model_(object_model),
  shape_model_(object_model),
  shape_update_anchor_(BicycleMotionModel::LengthUpdateAnchor::CENTER),
  sign_belief_(object.kinematics.orientation_availability, time)
{
  // set tracker type based on object model
  switch (object_model.type) {
    case object_model::ObjectModelType::GeneralVehicle:
      tracker_type_ = TrackerType::GENERAL_VEHICLE;
      break;
    case object_model::ObjectModelType::NormalVehicle:
      tracker_type_ = TrackerType::NORMAL_VEHICLE;
      break;
    case object_model::ObjectModelType::BigVehicle:
      tracker_type_ = TrackerType::BIG_VEHICLE;
      break;
    case object_model::ObjectModelType::Bicycle:
      tracker_type_ = TrackerType::BICYCLE;
      break;
    default:
      RCLCPP_ERROR(
        logger_, "VehicleTracker: Unsupported object model type: %d",
        static_cast<int>(object_model.type));
      break;
  }

  // Initialize shape manager (forces BBOX, clears footprint, clamps)
  shape_model_.init(object);

  // Seed footprint before the motion model is ready — no tracker pose yet, direct copy
  shape_model_.updateFootprint(object, time);

  // Determine initial vehicle length for motion model initialization
  const double initial_length =
    (object.shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX &&
     object.shape.dimensions.x > 0.0)
      ? std::clamp(
          object.shape.dimensions.x, object_model_.size_limit.length_min,
          object_model_.size_limit.length_max)
      : object_model_.init_size.length;

  // Set motion model parameters
  motion_model_.setMotionParams(
    object_model_.process_noise, object_model_.bicycle_state, object_model_.process_limit);

  // Set initial state
  {
    using autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
    const double x = object.pose.position.x;
    const double y = object.pose.position.y;
    const double yaw = tf2::getYaw(object.pose.orientation);

    auto pose_cov = object.pose_covariance;
    if (!object.kinematics.has_position_covariance) {
      const auto & p0_cov_x = object_model_.initial_covariance.pos_x;
      const auto & p0_cov_y = object_model_.initial_covariance.pos_y;
      const auto & p0_cov_yaw = object_model_.initial_covariance.yaw;

      const double cos_yaw = std::cos(yaw);
      const double sin_yaw = std::sin(yaw);
      const double sin_2yaw = std::sin(2.0 * yaw);
      pose_cov[XYZRPY_COV_IDX::X_X] = p0_cov_x * cos_yaw * cos_yaw + p0_cov_y * sin_yaw * sin_yaw;
      pose_cov[XYZRPY_COV_IDX::X_Y] = 0.5 * (p0_cov_x - p0_cov_y) * sin_2yaw;
      pose_cov[XYZRPY_COV_IDX::Y_Y] = p0_cov_x * sin_yaw * sin_yaw + p0_cov_y * cos_yaw * cos_yaw;
      pose_cov[XYZRPY_COV_IDX::Y_X] = pose_cov[XYZRPY_COV_IDX::X_Y];
      pose_cov[XYZRPY_COV_IDX::YAW_YAW] = p0_cov_yaw;
    }

    double vel_x = 0.0;
    double vel_y = 0.0;
    double vel_x_cov = object_model_.initial_covariance.vel_long;
    double vel_y_cov = object_model_.bicycle_state.init_slip_angle_cov;
    if (object.kinematics.has_twist) {
      vel_x = object.twist.linear.x;
      vel_y = object.twist.linear.y;
    }
    if (object.kinematics.has_twist_covariance) {
      vel_x_cov = object.twist_covariance[XYZRPY_COV_IDX::X_X];
      vel_y_cov = object.twist_covariance[XYZRPY_COV_IDX::Y_Y];
    }

    motion_model_.initialize(
      time, x, y, yaw, pose_cov, vel_x, vel_x_cov, vel_y, vel_y_cov, initial_length);
    motion_model_.setZ(object.pose.position.z);

    is_stationary_state_ = !(object.kinematics.has_twist && std::hypot(vel_x, vel_y) >= 0.5);
    const double half_len = 0.5 * initial_length;
    stationary_ref_fx_ = x + half_len * std::cos(yaw);
    stationary_ref_fy_ = y + half_len * std::sin(yaw);
    stationary_ref_rx_ = x - half_len * std::cos(yaw);
    stationary_ref_ry_ = y - half_len * std::sin(yaw);
    has_stationary_ref_ = true;
  }
}

bool VehicleTracker::predict(const rclcpp::Time & time)
{
  // Capture the interval since the last measurement correction.
  time_since_correction_ = getElapsedTimeFromLastUpdate(time);
  const double pre_yaw = motion_model_.getYawState();
  const bool is_predicted = motion_model_.predictState(time);
  // Keep stationary vehicle heading frozen across unmeasured prediction steps so residual
  // lateral slip velocity V does not slowly rotate the box.
  if (is_predicted && is_stationary_state_) {
    motion_model_.resetYawState(pre_yaw);
  }
  return is_predicted;
}

void VehicleTracker::applyAxleCovarianceBlend()
{
  const double blend_ratio = std::clamp(time_since_correction_ / kAxleBlendTimeConstant, 0.0, 1.0);
  if (blend_ratio <= 0.0) return;  // no time elapsed

  motion_model_.blendAxleCovariance(blend_ratio);
}

bool VehicleTracker::updateKinematics(
  const types::DynamicObject & object, const types::InputChannel & channel_info)
{
  // Re-symmetrize the axle covariance so a common-mode lateral bias translates the box to absorb
  // localization error.
  applyAxleCovarianceBlend();

  // Use measurement length only when the channel and shape are trustworthy.
  const bool is_bbox = (object.shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX);
  const bool can_update_shape = channel_info.trust_extension && is_bbox;
  constexpr double min_length = 1.0;
  const double prev_length = std::max(motion_model_.getLength(), min_length);
  // Prevent single-frame under-measurements from shrinking length during normal kinematics update
  // (legitimate shrinkage goes through TRY_EXTENSION -> UnstableShapeFilter -> setObjectShape).
  const double length =
    can_update_shape ? std::max<double>(object.shape.dimensions.x, prev_length) : prev_length;

  // When extending length on the NORMAL path, expand the motion model from the aligned edge
  // so the geometric center shift does not inject spurious velocity into the EKF.
  if (can_update_shape && length > prev_length + 0.1) {
    const auto anchor = (shape_update_anchor_ != BicycleMotionModel::LengthUpdateAnchor::CENTER)
                          ? shape_update_anchor_
                          : determineLengthAnchor(object, length, prev_length);
    if (anchor != BicycleMotionModel::LengthUpdateAnchor::CENTER) {
      motion_model_.updateStateLength(length, anchor);
    }
  }

  const bool is_yaw_available =
    object.kinematics.orientation_availability != types::OrientationAvailability::UNAVAILABLE &&
    channel_info.trust_orientation;
  const bool is_velocity_available = object.kinematics.has_twist;

  const double pre_yaw = motion_model_.getYawState();
  bool is_updated = false;
  {
    const double & x = object.pose.position.x;
    const double & y = object.pose.position.y;
    const double & yaw = tf2::getYaw(object.pose.orientation);
    const double & vel_x = object.twist.linear.x;
    const double & vel_y = object.twist.linear.y;
    const double meas_speed = std::hypot(vel_x, vel_y);
    // When a stationary vehicle receives an unoriented detection with low/noisy velocity,
    // never let atan2(vel_y, vel_x) steer heading via updateStatePoseVel().
    const bool use_vel_for_update =
      is_velocity_available && (!is_stationary_state_ || is_yaw_available || meas_speed >= 1.5);

    if (is_yaw_available && use_vel_for_update) {
      is_updated = motion_model_.updateStatePoseHeadVel(
        x, y, yaw, object.pose_covariance, vel_x, vel_y, object.twist_covariance, length);
    } else if (is_yaw_available && !use_vel_for_update) {
      is_updated = motion_model_.updateStatePoseHead(x, y, yaw, object.pose_covariance, length);
    } else if (!is_yaw_available && use_vel_for_update) {
      is_updated = motion_model_.updateStatePoseVel(
        x, y, object.pose_covariance, yaw, vel_x, vel_y, object.twist_covariance, length);
    } else {
      is_updated = motion_model_.updateStatePose(x, y, object.pose_covariance, length);
    }
    motion_model_.limitStates();
    // Compensate Cartesian axle EKF chord-shortening or asymmetric-covariance wheelbase
    // overshoot: keep the tracked length within [prev_length, length].
    if (is_updated) {
      const double post_length = motion_model_.getLength();
      if (post_length < prev_length) {
        motion_model_.updateStateLength(prev_length, shape_update_anchor_);
      } else if (post_length > length + 1e-4) {
        const auto clamp_anchor =
          (shape_update_anchor_ != BicycleMotionModel::LengthUpdateAnchor::CENTER)
            ? shape_update_anchor_
            : determineLengthAnchor(object, length, post_length);
        motion_model_.updateStateLength(length, clamp_anchor);
      }
      if (is_stationary_state_ && !is_yaw_available && !use_vel_for_update) {
        motion_model_.resetYawState(pre_yaw);
      }
    }
  }

  // Low-pass filter on z position (2D motion model does not track z).
  {
    constexpr double gain = 0.1;
    motion_model_.updateZ(object.pose.position.z, gain);
  }

  return is_updated;
}

bool VehicleTracker::updateWheelKinematics(
  const UpdateStrategy & strategy, const types::DynamicObject & measurement,
  const types::DynamicObject & prediction)
{
  // Relax the front/rear covariance asymmetry before the wheel-anchor EKF update.
  applyAxleCovarianceBlend();

  // When polygon and tracked widths disagree, the observed edge center is a biased lateral
  // measurement that the wheel-base lever amplifies into yaw. correctWheelAnchor() nudges the
  // anchor and folds the extra lateral variance into pose_cov.
  std::array<double, 36> pose_cov = measurement.pose_covariance;
  const geometry_msgs::msg::Point anchor_point =
    correctWheelAnchor(prediction, measurement.shape.dimensions.y, strategy.anchor_point, pose_cov);

  const bool measure_front = strategy.type == UpdateStrategyType::FRONT_WHEEL_UPDATE;
  shape_update_anchor_ = measure_front ? BicycleMotionModel::LengthUpdateAnchor::FRONT
                                       : BicycleMotionModel::LengthUpdateAnchor::REAR;
  const bool is_updated =
    motion_model_.updateStatePoseWheel(anchor_point.x, anchor_point.y, pose_cov, measure_front);
  // Wheel-anchor EKF only updates x/y; z position and height are applied here.
  constexpr double z_gain = 0.4;
  motion_model_.updateZ(measurement.pose.position.z, z_gain);
  shape_model_.updateHeight(measurement.shape.dimensions.z);
  return is_updated;
}

bool VehicleTracker::measure(
  const types::DynamicObject & in_object, const rclcpp::Time & time,
  const types::InputChannel & channel_info)
{
  const double dt = motion_model_.getDeltaTime(time);
  if (0.01 /*10msec*/ < dt) {
    RCLCPP_WARN(
      logger_,
      "VehicleTracker::measure There is a large gap between predicted time and measurement "
      "time. (%f)",
      dt);
  }

  // The raw yaw sign votes on the heading-sign belief before normalization discards it.
  const double tracker_yaw = motion_model_.getYawState();
  if (
    in_object.kinematics.orientation_availability != types::OrientationAvailability::UNAVAILABLE &&
    channel_info.trust_orientation) {
    const double raw_yaw_diff =
      autoware_utils_math::normalize_radian(tf2::getYaw(in_object.pose.orientation) - tracker_yaw);
    sign_belief_.vote(
      time, raw_yaw_diff,
      in_object.kinematics.orientation_availability == types::OrientationAvailability::AVAILABLE);
  }

  const types::DynamicObject corrected = normalizeYaw(in_object, tracker_yaw);

  const bool is_bbox = (corrected.shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX);
  updateKinematics(corrected, channel_info);
  if (channel_info.trust_extension && is_bbox) {
    shape_model_.updateShape(corrected);
  }

  // Get current tracker pose for footprint transform
  geometry_msgs::msg::Pose tracker_pose;
  std::array<double, 36> dummy_cov{};
  geometry_msgs::msg::Twist dummy_twist;
  const bool has_pose =
    motion_model_.getPredictedState(time, tracker_pose, dummy_cov, dummy_twist, dummy_cov);
  shape_model_.updateFootprint(
    corrected, time, has_pose ? std::make_optional(tracker_pose) : std::nullopt);

  updateStationaryState(time);
  evaluateSignFlip(time);

  shape_update_anchor_ = BicycleMotionModel::LengthUpdateAnchor::CENTER;
  removeCache();
  return true;
}

void VehicleTracker::updateStationaryState(const rclcpp::Time & time)
{
  geometry_msgs::msg::Pose pose;
  std::array<double, 36> dummy_cov{};
  geometry_msgs::msg::Twist twist;
  if (!motion_model_.getPredictedState(time, pose, dummy_cov, twist, dummy_cov)) {
    return;
  }

  constexpr double vel_deadband = 0.5;  // [m/s]
  const double speed = std::hypot(twist.linear.x, twist.linear.y);
  const auto label = getHighestProbLabel();
  const bool is_large_vehicle =
    (object_model_.type == object_model::ObjectModelType::BigVehicle) ||
    (label == classes::Label::BUS || label == classes::Label::TRUCK ||
     label == classes::Label::TRAILER) ||
    (motion_model_.getLength() >= 6.0);

  if (!is_large_vehicle) {
    is_stationary_state_ = (speed < vel_deadband);
    return;
  }

  const double yaw = tf2::getYaw(pose.orientation);
  const double half_len = 0.5 * motion_model_.getLength();
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  const double fx = pose.position.x + half_len * cos_yaw;
  const double fy = pose.position.y + half_len * sin_yaw;
  const double rx = pose.position.x - half_len * cos_yaw;
  const double ry = pose.position.y - half_len * sin_yaw;

  if (!has_stationary_ref_) {
    stationary_ref_fx_ = fx;
    stationary_ref_fy_ = fy;
    stationary_ref_rx_ = rx;
    stationary_ref_ry_ = ry;
    has_stationary_ref_ = true;
    is_stationary_state_ = (speed < vel_deadband);
    return;
  }

  if (is_stationary_state_) {
    if (speed < vel_deadband) {
      moving_confirmation_count_ = 0;
      stationary_ref_fx_ = fx;
      stationary_ref_fy_ = fy;
      stationary_ref_rx_ = rx;
      stationary_ref_ry_ = ry;
    } else {
      const double disp_f = std::hypot(fx - stationary_ref_fx_, fy - stationary_ref_fy_);
      const double disp_r = std::hypot(rx - stationary_ref_rx_, ry - stationary_ref_ry_);
      constexpr double min_translation_disp = 1.0;  // [m] both ends must translate together
      constexpr int min_moving_frames = 4;
      if (std::min(disp_f, disp_r) >= min_translation_disp) {
        ++moving_confirmation_count_;
      } else {
        moving_confirmation_count_ = 0;
      }
      if (moving_confirmation_count_ >= min_moving_frames) {
        is_stationary_state_ = false;
      }
    }
  } else {
    if (speed < vel_deadband) {
      is_stationary_state_ = true;
      moving_confirmation_count_ = 0;
      stationary_ref_fx_ = fx;
      stationary_ref_fy_ = fy;
      stationary_ref_rx_ = rx;
      stationary_ref_ry_ = ry;
    }
  }
}

void VehicleTracker::evaluateSignFlip(const rclcpp::Time & time)
{
  const double vel_long = motion_model_.getStateElement(IDX::U);
  const double vel_var = motion_model_.getCovarianceElement(IDX::U, IDX::U);
  // Inhibit 180° heading flips for stationary vehicles (< 1.5 m/s) to avoid position jumps and box oscillation
  // if (std::abs(vel_long) < 0.5) {
  if (is_stationary_state_ || std::abs(vel_long) < 1.5) {
    return;
  }
  if (sign_belief_.shouldFlip(time, vel_long, vel_var)) {
    flipOrientationSign();
  }
}

// 180° heading flip of the full tracker state: motion model, stored footprint, and sign belief.
void VehicleTracker::flipOrientationSign()
{
  motion_model_.flipOrientation();
  if (shape_model_.isFootprintValid()) {
    shape_model_.flipFootprintXY();
  }
  sign_belief_.onFlipped();
  removeCache();
}

bool VehicleTracker::getMotionState(
  const rclcpp::Time & time, geometry_msgs::msg::Pose & pose, std::array<double, 36> & pose_cov,
  geometry_msgs::msg::Twist & twist, std::array<double, 36> & twist_cov) const
{
  return motion_model_.getPredictedState(time, pose, pose_cov, twist, twist_cov);
}

bool VehicleTracker::getTrackedObject(
  const rclcpp::Time & time, types::DynamicObject & object, const bool to_publish) const
{
  if (!getCachedObject(time, object)) {
    if (!populateKinematicObject(time, time, object)) {
      RCLCPP_WARN(logger_, "VehicleTracker::getTrackedObject: Failed to get predicted state.");
      return false;
    }
    updateCache(object, time);
  }
  // Compose bbox dimensions and stored footprint into the output object.
  assembleShapeTo(object, to_publish);

  if (to_publish) {
    using autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
    constexpr double vel_cov_buffer = 0.7;
    const double vel_limit =
      std::sqrt(std::max(0.0, object.twist_covariance[XYZRPY_COV_IDX::X_X])) - vel_cov_buffer;
    if (vel_limit > 0.0) {
      // Continuous gain in [0, 1]: 0 when |v| <= vel_limit (too uncertain -> zero), ramps
      // linearly, and reaches 1 when |v| >= 2 * vel_limit (large enough -> export as is).
      auto & twist = object.twist;
      const double gain = std::clamp((std::abs(twist.linear.x) - vel_limit) / vel_limit, 0.0, 1.0);
      twist.linear.x *= gain;
    }
    // vel_limit <= 0: uncertainty within the buffer -> velocity is trustworthy, export as is.

    // Stationary velocity deadband: if stationary state is confirmed or speed is below threshold, lock to 0
    constexpr double vel_deadband = 0.5;  // [m/s]
    if (
      is_stationary_state_ ||
      (std::abs(object.twist.linear.x) < vel_deadband &&
       std::abs(object.twist.linear.y) < vel_deadband)) {
      object.twist.linear.x = 0.0;
      object.twist.linear.y = 0.0;
      object.twist.linear.z = 0.0;
      object.twist.angular.z = 0.0;
      object.kinematics.is_stationary = true;
    }
  }

  return true;
}

bool VehicleTracker::conditionedUpdate(
  const types::DynamicObject & measurement, const types::DynamicObject & prediction,
  const rclcpp::Time & measurement_time, const types::InputChannel & channel_info)
{
  const auto aligned = shapes::alignClusterToOrientation(measurement, motion_model_.getYawState());
  const types::DynamicObject & meas = aligned ? *aligned : measurement;

  UpdateStrategy strategy = determineUpdateStrategy(meas, prediction);

  if (strategy.type == UpdateStrategyType::WEAK_UPDATE) {
    const types::DynamicObject pseudo_measurement =
      createPseudoMeasurement(measurement, prediction, true);

    const types::DynamicObject pseudo_corrected =
      normalizeYaw(pseudo_measurement, motion_model_.getYawState());
    updateKinematics(pseudo_corrected, channel_info);

    // Only update height from real measurement (z-span of polygon cluster is reliable)
    shape_model_.updateHeight(measurement.shape.dimensions.z);

    // Store footprint from the real measurement using the post-update tracker pose
    geometry_msgs::msg::Pose tracker_pose;
    std::array<double, 36> dummy_cov{};
    geometry_msgs::msg::Twist dummy_twist;
    const bool has_pose = motion_model_.getPredictedState(
      measurement_time, tracker_pose, dummy_cov, dummy_twist, dummy_cov);
    shape_model_.updateFootprint(
      measurement, measurement_time, has_pose ? std::make_optional(tracker_pose) : std::nullopt);

    updateStationaryState(measurement_time);
    evaluateSignFlip(measurement_time);

    shape_update_anchor_ = BicycleMotionModel::LengthUpdateAnchor::CENTER;
    removeCache();
    return true;
  }

  // Use the aligned measurement so the polygon width/anchor are expressed in the tracker frame
  // (raw cluster dimensions.y is in the cluster's own local frame).
  const bool is_updated = updateWheelKinematics(strategy, meas, prediction);

  geometry_msgs::msg::Pose tracker_pose;
  std::array<double, 36> dummy_cov{};
  geometry_msgs::msg::Twist dummy_twist;
  const bool has_pose = motion_model_.getPredictedState(
    measurement_time, tracker_pose, dummy_cov, dummy_twist, dummy_cov);
  shape_model_.updateFootprint(
    measurement, measurement_time, has_pose ? std::make_optional(tracker_pose) : std::nullopt);

  updateStationaryState(measurement_time);
  evaluateSignFlip(measurement_time);

  removeCache();
  return is_updated;
}

BicycleMotionModel::LengthUpdateAnchor VehicleTracker::determineLengthAnchor(
  const types::DynamicObject & measurement, double meas_length, double prev_length) const
{
  geometry_msgs::msg::Pose pred_pose;
  std::array<double, 36> dummy_cov{};
  geometry_msgs::msg::Twist dummy_twist;
  if (!motion_model_.getPredictedState(
        getStateTime(), pred_pose, dummy_cov, dummy_twist, dummy_cov)) {
    return BicycleMotionModel::LengthUpdateAnchor::CENTER;
  }

  const double pred_yaw = tf2::getYaw(pred_pose.orientation);
  const double cos_pred = std::cos(pred_yaw);
  const double sin_pred = std::sin(pred_yaw);
  const double pred_half = 0.5 * prev_length;
  const double pred_fx = pred_pose.position.x + pred_half * cos_pred;
  const double pred_fy = pred_pose.position.y + pred_half * sin_pred;
  const double pred_rx = pred_pose.position.x - pred_half * cos_pred;
  const double pred_ry = pred_pose.position.y - pred_half * sin_pred;

  double meas_yaw = tf2::getYaw(measurement.pose.orientation);
  if (std::abs(autoware_utils_math::normalize_radian(meas_yaw - pred_yaw)) > M_PI_2) {
    meas_yaw += M_PI;
  }
  const double cos_meas = std::cos(meas_yaw);
  const double sin_meas = std::sin(meas_yaw);
  const double meas_half = 0.5 * meas_length;
  const double meas_fx = measurement.pose.position.x + meas_half * cos_meas;
  const double meas_fy = measurement.pose.position.y + meas_half * sin_meas;
  const double meas_rx = measurement.pose.position.x - meas_half * cos_meas;
  const double meas_ry = measurement.pose.position.y - meas_half * sin_meas;

  const double d_front = std::hypot(meas_fx - pred_fx, meas_fy - pred_fy);
  const double d_rear = std::hypot(meas_rx - pred_rx, meas_ry - pred_ry);
  constexpr double edge_match_margin = 0.25;  // [m]
  if (d_front + edge_match_margin < d_rear) {
    return BicycleMotionModel::LengthUpdateAnchor::FRONT;
  }
  if (d_rear + edge_match_margin < d_front) {
    return BicycleMotionModel::LengthUpdateAnchor::REAR;
  }
  return BicycleMotionModel::LengthUpdateAnchor::CENTER;
}

void VehicleTracker::assembleShapeTo(types::DynamicObject & output, bool /*to_publish*/) const
{
  // Vehicle length is owned by the motion model and supplied at export time.
  shape_model_.exportTo(output, motion_model_.getLength());
}

void VehicleTracker::setObjectShape(const autoware_perception_msgs::msg::Shape & shape)
{
  const auto new_len = shape_model_.setShape(shape, getLatestMeasurementTime());
  if (new_len) {
    motion_model_.updateStateLength(*new_len, shape_update_anchor_);
  }
  shape_update_anchor_ = BicycleMotionModel::LengthUpdateAnchor::CENTER;
  removeCache();
}

types::DynamicObject VehicleTracker::commitStableShape(
  const types::DynamicObject & measurement,
  const autoware_perception_msgs::msg::Shape & smoothed_shape)
{
  const double prev_length = std::max(motion_model_.getLength(), 1.0);
  const double target_length =
    (smoothed_shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX &&
     smoothed_shape.dimensions.x > 0.0)
      ? std::clamp<double>(
          smoothed_shape.dimensions.x, object_model_.size_limit.length_min,
          object_model_.size_limit.length_max)
      : prev_length;
  const auto anchor = (shape_update_anchor_ != BicycleMotionModel::LengthUpdateAnchor::CENTER)
                        ? shape_update_anchor_
                        : determineLengthAnchor(measurement, target_length, prev_length);
  shape_update_anchor_ = anchor;
  setObjectShape(smoothed_shape);

  types::DynamicObject smoothed_object = measurement;
  smoothed_object.shape = smoothed_shape;

  if (
    anchor != BicycleMotionModel::LengthUpdateAnchor::CENTER &&
    measurement.shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX &&
    smoothed_shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX) {
    const double pred_yaw = motion_model_.getYawState();
    double meas_yaw = tf2::getYaw(measurement.pose.orientation);
    if (std::abs(autoware_utils_math::normalize_radian(meas_yaw - pred_yaw)) > M_PI_2) {
      meas_yaw += M_PI;
    }
    const double dl = measurement.shape.dimensions.x - smoothed_shape.dimensions.x;
    const double shift =
      (anchor == BicycleMotionModel::LengthUpdateAnchor::FRONT) ? (0.5 * dl) : (-0.5 * dl);
    smoothed_object.pose.position.x += shift * std::cos(meas_yaw);
    smoothed_object.pose.position.y += shift * std::sin(meas_yaw);
  }

  return smoothed_object;
}

}  // namespace autoware::multi_object_tracker
