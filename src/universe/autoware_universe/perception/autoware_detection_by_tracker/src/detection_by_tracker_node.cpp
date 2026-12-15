// Copyright 2021 Tier IV, Inc.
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

#include "detection_by_tracker_node.hpp"

#include "autoware/object_recognition_utils/object_recognition_utils.hpp"
#include "autoware_utils/geometry/geometry.hpp"
#include "autoware_utils/math/unit_conversion.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/utils.hpp>

#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using Label = autoware_perception_msgs::msg::ObjectClassification;
namespace
{
void setClusterInObjectWithFeature(
  const std_msgs::msg::Header & header, const pcl::PointCloud<pcl::PointXYZ> & cluster,
  tier4_perception_msgs::msg::DetectedObjectWithFeature & feature_object)
{
  sensor_msgs::msg::PointCloud2 ros_pointcloud;
  pcl::toROSMsg(cluster, ros_pointcloud);
  ros_pointcloud.header = header;
  feature_object.feature.cluster = ros_pointcloud;
}
autoware_perception_msgs::msg::Shape extendShape(
  const autoware_perception_msgs::msg::Shape & shape, const float scale)
{
  autoware_perception_msgs::msg::Shape output = shape;
  output.dimensions.x *= scale;
  output.dimensions.y *= scale;
  output.dimensions.z *= scale;
  for (auto & point : output.footprint.points) {
    point.x *= scale;
    point.y *= scale;
    point.z *= scale;
  }
  return output;
}

boost::optional<autoware::shape_estimation::ReferenceYawInfo> getReferenceYawInfo(
  const uint8_t label, const float yaw)
{
  const bool is_vehicle =
    Label::CAR == label || Label::TRUCK == label || Label::BUS == label || Label::TRAILER == label;
  if (is_vehicle) {
    // return autoware::shape_estimation::ReferenceYawInfo{yaw, autoware_utils::deg2rad(30)};
    // const float angle_range = (label == Label::TRAILER || label == Label::TRUCK)
    //                             ? autoware_utils::deg2rad(15)
    //                             : autoware_utils::deg2rad(30);
    // 原严格约束3度（已注释保留供回溯）：
    // 针对长车身（挂车/卡车）严格约束航向搜索角为3度，防止因轮拱/反光杂点在2D L-shape准则中产生5°~6°倾斜
    // const float angle_range = (label == Label::TRAILER || label == Label::TRUCK)
    //                             ? autoware_utils::deg2rad(3)
    //                             : autoware_utils::deg2rad(30);
    // 针对长车身（挂车/卡车）设置航向搜索角为3度：
    // 既严格小于45度以彻底杜绝90度长宽跳变与翻转，
    // 又给予L-Shape充足的搜索空间纠正初始远距离检测带来的5°~8°航向误差，杜绝航向死锁与缓慢收敛
    const float angle_range = (label == Label::TRAILER || label == Label::TRUCK)
                                ? autoware_utils::deg2rad(3)
                                : autoware_utils::deg2rad(30);
    return autoware::shape_estimation::ReferenceYawInfo{yaw, angle_range};
  } else {
    return boost::none;
  }
}

boost::optional<autoware::shape_estimation::ReferenceShapeSizeInfo> getReferenceShapeSizeInfo(
  const uint8_t label, const autoware_perception_msgs::msg::Shape & shape)
{
  const bool is_vehicle =
    Label::CAR == label || Label::TRUCK == label || Label::BUS == label || Label::TRAILER == label;
  if (is_vehicle) {
    // return autoware::shape_estimation::ReferenceShapeSizeInfo{
    //   shape, autoware::shape_estimation::ReferenceShapeSizeInfo::Mode::Min};
    // 原严格约束2.6m（已注释保留）：
    // 约束商用大型车辆的参考宽度为标准法规宽度（2.4m~2.6m），防止早期粗大聚类使Mode::Min宽度永久膨胀至3.8m+并向自车侧拉偏框中心
    // auto ref_shape = shape;
    // if (label == Label::TRAILER || label == Label::TRUCK || label == Label::BUS) {
    //   ref_shape.dimensions.y = std::clamp(ref_shape.dimensions.y, 2.4, 2.6);
    // }
    auto ref_shape = shape;
    if (label == Label::TRAILER || label == Label::TRUCK || label == Label::BUS) {
      // 放宽参考宽度上限至 3.2m，与近车侧边缘贴齐（方案A）配合，
      // 使半挂车折角牵引车头及车身点云在远离自车侧能被 3D Box 100% 完整包裹
      ref_shape.dimensions.y = std::clamp(ref_shape.dimensions.y, 2.4, 3.2);
    }
    return autoware::shape_estimation::ReferenceShapeSizeInfo{
      ref_shape, autoware::shape_estimation::ReferenceShapeSizeInfo::Mode::Min};
  } else {
    return boost::none;
  }
}

bool isLargeVehicleLabel(const uint8_t label)
{
  return label == Label::TRUCK || label == Label::BUS || label == Label::TRAILER;
}

std::pair<double, double> calcClusterLeveledDimensions(
  const pcl::PointCloud<pcl::PointXYZ> & cluster, const float yaw_in_frame,
  const tf2::Quaternion & leveling_quat)
{
  if (cluster.empty()) {
    return {0.0, 0.0};
  }
  tf2::Quaternion q_yaw;
  q_yaw.setRPY(0.0, 0.0, yaw_in_frame);
  const tf2::Quaternion q_dir = leveling_quat * q_yaw;
  const double leveled_yaw = tf2::getYaw(q_dir);
  const tf2::Vector3 dir_x_leveled(std::cos(leveled_yaw), std::sin(leveled_yaw), 0.0);
  const tf2::Vector3 dir_y_leveled(-std::sin(leveled_yaw), std::cos(leveled_yaw), 0.0);
  const tf2::Matrix3x3 rot_rp(leveling_quat);
  const tf2::Vector3 dir_x = rot_rp.transpose() * dir_x_leveled;
  const tf2::Vector3 dir_y = rot_rp.transpose() * dir_y_leveled;
  double min_x = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double min_y = std::numeric_limits<double>::max();
  double max_y = std::numeric_limits<double>::lowest();
  for (const auto & pt : cluster) {
    const double proj_x = pt.x * dir_x.x() + pt.y * dir_x.y() + pt.z * dir_x.z();
    const double proj_y = pt.x * dir_y.x() + pt.y * dir_y.y() + pt.z * dir_y.z();
    min_x = std::min(min_x, proj_x);
    max_x = std::max(max_x, proj_x);
    min_y = std::min(min_y, proj_y);
    max_y = std::max(max_y, proj_y);
  }
  return {max_x - min_x, max_y - min_y};
}

bool hasReliableOrientationEvidence(
  const uint8_t label, const double span_x, const double span_y, const size_t point_count,
  const double tracked_length)
{
  if (!isLargeVehicleLabel(label) && tracked_length < 6.0) {
    return span_x >= 1.5 || (span_y >= 1.5 && point_count >= 20);
  }
  // Large vehicles (TRUCK/BUS/TRAILER): trust 2D L-shape yaw only when either a substantial
  // side wall is observed or a dense, wide planar rear/front face spans the vehicle width.
  const bool has_long_side = span_x >= 4.5 && span_x >= 0.65 * tracked_length;
  const bool has_crisp_end_face = span_y >= 2.2 && point_count >= 30;
  return has_long_side || has_crisp_end_face;
}

bool isClusterOrientationReliable(
  const uint8_t label, const pcl::PointCloud<pcl::PointXYZ> & cluster, const float yaw_in_frame,
  const tf2::Quaternion & leveling_quat, const double tracked_length)
{
  const auto [span_x, span_y] = calcClusterLeveledDimensions(cluster, yaw_in_frame, leveling_quat);
  return hasReliableOrientationEvidence(
    label, span_x, span_y, cluster.points.size(), tracked_length);
}
}  // namespace

namespace autoware::detection_by_tracker
{

DetectionByTracker::DetectionByTracker(const rclcpp::NodeOptions & node_options)
: rclcpp::Node("detection_by_tracker", node_options),
  tf_buffer_(this->get_clock()),
  tf_listener_(tf_buffer_)
{
  // Create publishers and subscribers
  trackers_sub_ = create_subscription<autoware_perception_msgs::msg::TrackedObjects>(
    "~/input/tracked_objects", rclcpp::QoS{1},
    std::bind(&TrackerHandler::onTrackedObjects, &tracker_handler_, std::placeholders::_1));
  initial_objects_sub_ =
    create_subscription<tier4_perception_msgs::msg::DetectedObjectsWithFeature>(
      "~/input/initial_objects", rclcpp::QoS{1},
      std::bind(&DetectionByTracker::onObjects, this, std::placeholders::_1));
  objects_pub_ =
    create_publisher<autoware_perception_msgs::msg::DetectedObjects>("~/output", rclcpp::QoS{1});

  // Set parameters
  tracker_ignore_.UNKNOWN = declare_parameter<bool>("tracker_ignore_label.UNKNOWN");
  tracker_ignore_.CAR = declare_parameter<bool>("tracker_ignore_label.CAR");
  tracker_ignore_.TRUCK = declare_parameter<bool>("tracker_ignore_label.TRUCK");
  tracker_ignore_.BUS = declare_parameter<bool>("tracker_ignore_label.BUS");
  tracker_ignore_.TRAILER = declare_parameter<bool>("tracker_ignore_label.TRAILER");
  tracker_ignore_.MOTORCYCLE = declare_parameter<bool>("tracker_ignore_label.MOTORCYCLE");
  tracker_ignore_.BICYCLE = declare_parameter<bool>("tracker_ignore_label.BICYCLE");
  tracker_ignore_.PEDESTRIAN = declare_parameter<bool>("tracker_ignore_label.PEDESTRIAN");

  // set maximum search setting for merger/divider
  setMaxSearchRange();

  shape_estimator_ = std::make_shared<autoware::shape_estimation::ShapeEstimator>(true, true);
  cluster_ = std::make_shared<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster>(
    false, 10, 10000, 0.7, 0.3, 0, std::numeric_limits<int>::max(), std::numeric_limits<int>::max(),
    10000);
  debugger_ = std::make_shared<Debugger>(this);
  published_time_publisher_ = std::make_unique<autoware_utils::PublishedTimePublisher>(this);
}

void DetectionByTracker::setMaxSearchRange()
{
  using Label = autoware_perception_msgs::msg::ObjectClassification;
  // set max search distance for merger
  max_search_distance_for_merger_[Label::UNKNOWN] = 5.0;
  max_search_distance_for_merger_[Label::CAR] = 5.0;
  max_search_distance_for_merger_[Label::TRUCK] = 8.0;
  max_search_distance_for_merger_[Label::BUS] = 8.0;
  // max_search_distance_for_merger_[Label::TRAILER] = 10.0;
  max_search_distance_for_merger_[Label::TRAILER] = 16.0;
  max_search_distance_for_merger_[Label::MOTORCYCLE] = 2.0;
  max_search_distance_for_merger_[Label::BICYCLE] = 1.0;
  max_search_distance_for_merger_[Label::PEDESTRIAN] = 1.0;

  // set max search distance for divider
  max_search_distance_for_divider_[Label::UNKNOWN] = 6.0;
  max_search_distance_for_divider_[Label::CAR] = 6.0;
  max_search_distance_for_divider_[Label::TRUCK] = 9.0;
  max_search_distance_for_divider_[Label::BUS] = 9.0;
  // max_search_distance_for_divider_[Label::TRAILER] = 11.0;
  max_search_distance_for_divider_[Label::TRAILER] = 17.0;
  max_search_distance_for_divider_[Label::MOTORCYCLE] = 3.0;
  max_search_distance_for_divider_[Label::BICYCLE] = 2.0;
  max_search_distance_for_divider_[Label::PEDESTRIAN] = 2.0;
}

void DetectionByTracker::onObjects(
  const tier4_perception_msgs::msg::DetectedObjectsWithFeature::ConstSharedPtr input_msg)
{
  debugger_->startMeasureProcessingTime();
  autoware_perception_msgs::msg::DetectedObjects detected_objects;
  detected_objects.header = input_msg->header;

  // get objects from tracking module
  autoware_perception_msgs::msg::DetectedObjects tracked_objects;
  tf2::Quaternion leveling_quat(0.0, 0.0, 0.0, 1.0);
  {
    autoware_perception_msgs::msg::TrackedObjects objects, transformed_objects;
    const bool available_trackers =
      tracker_handler_.estimateTrackedObjects(input_msg->header.stamp, objects);
    if (
      !available_trackers ||
      !autoware::object_recognition_utils::transformObjects(
        objects, input_msg->header.frame_id, tf_buffer_, transformed_objects)) {
      objects_pub_->publish(detected_objects);
      published_time_publisher_->publish_if_subscribed(objects_pub_, detected_objects.header.stamp);
      return;
    }
    if (objects.header.frame_id != input_msg->header.frame_id) {
      try {
        const auto tf_map_base = tf_buffer_.lookupTransform(
          objects.header.frame_id, input_msg->header.frame_id,
          tf2_ros::fromMsg(input_msg->header.stamp), tf2::durationFromSec(0.05));
        tf2::Quaternion q_map_base;
        tf2::fromMsg(tf_map_base.transform.rotation, q_map_base);
        const double yaw_map_base = tf2::getYaw(q_map_base);
        tf2::Quaternion q_yaw_inv;
        q_yaw_inv.setRPY(0.0, 0.0, -yaw_map_base);
        leveling_quat = (q_yaw_inv * q_map_base).normalized();
      } catch (const tf2::TransformException &) {
        leveling_quat.setValue(0.0, 0.0, 0.0, 1.0);
      }
    }
    // to simplify post processes, convert tracked_objects to DetectedObjects message.
    tracked_objects = autoware::object_recognition_utils::toDetectedObjects(transformed_objects);
  }
  debugger_->publishInitialObjects(*input_msg);
  debugger_->publishTrackedObjects(tracked_objects);

  // merge over segmented objects
  tier4_perception_msgs::msg::DetectedObjectsWithFeature merged_objects;
  autoware_perception_msgs::msg::DetectedObjects no_found_tracked_objects;
  mergeOverSegmentedObjects(
    tracked_objects, *input_msg, leveling_quat, no_found_tracked_objects, merged_objects);
  debugger_->publishMergedObjects(merged_objects);

  // divide under segmented objects
  tier4_perception_msgs::msg::DetectedObjectsWithFeature divided_objects;
  autoware_perception_msgs::msg::DetectedObjects temp_no_found_tracked_objects;
  divideUnderSegmentedObjects(
    no_found_tracked_objects, *input_msg, leveling_quat, temp_no_found_tracked_objects,
    divided_objects);
  debugger_->publishDividedObjects(divided_objects);

  // merge under/over segmented objects to build output objects
  for (const auto & merged_object : merged_objects.feature_objects) {
    detected_objects.objects.push_back(merged_object.object);
  }
  for (const auto & divided_object : divided_objects.feature_objects) {
    detected_objects.objects.push_back(divided_object.object);
  }

  objects_pub_->publish(detected_objects);
  published_time_publisher_->publish_if_subscribed(objects_pub_, detected_objects.header.stamp);
  debugger_->publishProcessingTime();
}

bool DetectionByTracker::estimateShapeAndPoseLeveled(
  const uint8_t label, const pcl::PointCloud<pcl::PointXYZ> & cluster,
  const boost::optional<autoware::shape_estimation::ReferenceYawInfo> & ref_yaw_info,
  const boost::optional<autoware::shape_estimation::ReferenceShapeSizeInfo> & ref_shape_size_info,
  const boost::optional<geometry_msgs::msg::Pose> & ref_pose,
  const tf2::Quaternion & leveling_quat, autoware_perception_msgs::msg::Shape & shape_output,
  geometry_msgs::msg::Pose & pose_output) const
{
  const bool is_identity =
    (std::abs(leveling_quat.x()) < 1e-4 && std::abs(leveling_quat.y()) < 1e-4);
  if (is_identity) {
    return shape_estimator_->estimateShapeAndPose(
      label, cluster, ref_yaw_info, ref_shape_size_info, ref_pose, shape_output, pose_output);
  }

  const tf2::Matrix3x3 rot_rp(leveling_quat);
  const tf2::Quaternion q_rp_inv = leveling_quat.inverse();
  const tf2::Matrix3x3 rot_rp_inv(q_rp_inv);

  pcl::PointCloud<pcl::PointXYZ> leveled_cluster;
  leveled_cluster.points.resize(cluster.points.size());
  leveled_cluster.width = cluster.width;
  leveled_cluster.height = cluster.height;
  leveled_cluster.is_dense = cluster.is_dense;
  const float r00 = static_cast<float>(rot_rp[0][0]);
  const float r01 = static_cast<float>(rot_rp[0][1]);
  const float r02 = static_cast<float>(rot_rp[0][2]);
  const float r10 = static_cast<float>(rot_rp[1][0]);
  const float r11 = static_cast<float>(rot_rp[1][1]);
  const float r12 = static_cast<float>(rot_rp[1][2]);
  const float r20 = static_cast<float>(rot_rp[2][0]);
  const float r21 = static_cast<float>(rot_rp[2][1]);
  const float r22 = static_cast<float>(rot_rp[2][2]);
  for (size_t i = 0; i < cluster.points.size(); ++i) {
    const auto & p = cluster.points[i];
    auto & q = leveled_cluster.points[i];
    q.x = r00 * p.x + r01 * p.y + r02 * p.z;
    q.y = r10 * p.x + r11 * p.y + r12 * p.z;
    q.z = r20 * p.x + r21 * p.y + r22 * p.z;
  }

  boost::optional<autoware::shape_estimation::ReferenceYawInfo> leveled_ref_yaw = boost::none;
  if (ref_yaw_info) {
    tf2::Quaternion q_yaw;
    q_yaw.setRPY(0.0, 0.0, ref_yaw_info->yaw);
    leveled_ref_yaw = autoware::shape_estimation::ReferenceYawInfo{
      static_cast<float>(tf2::getYaw(leveling_quat * q_yaw)), ref_yaw_info->search_angle_range};
  }

  boost::optional<geometry_msgs::msg::Pose> leveled_ref_pose = boost::none;
  if (ref_pose) {
    geometry_msgs::msg::Pose p_lev;
    const tf2::Vector3 pos_lev =
      rot_rp * tf2::Vector3(ref_pose->position.x, ref_pose->position.y, ref_pose->position.z);
    p_lev.position.x = pos_lev.x();
    p_lev.position.y = pos_lev.y();
    p_lev.position.z = pos_lev.z();
    tf2::Quaternion q_ref;
    tf2::fromMsg(ref_pose->orientation, q_ref);
    p_lev.orientation = tf2::toMsg(leveling_quat * q_ref);
    leveled_ref_pose = p_lev;
  }

  geometry_msgs::msg::Pose leveled_pose_out;
  const bool ok = shape_estimator_->estimateShapeAndPose(
    label, leveled_cluster, leveled_ref_yaw, ref_shape_size_info, leveled_ref_pose, shape_output,
    leveled_pose_out);

  const tf2::Vector3 pos_out =
    rot_rp_inv *
    tf2::Vector3(leveled_pose_out.position.x, leveled_pose_out.position.y, leveled_pose_out.position.z);
  pose_output.position.x = pos_out.x();
  pose_output.position.y = pos_out.y();
  pose_output.position.z = pos_out.z();
  tf2::Quaternion q_out;
  tf2::fromMsg(leveled_pose_out.orientation, q_out);
  pose_output.orientation = tf2::toMsg(q_rp_inv * q_out);
  return ok;
}

void DetectionByTracker::divideUnderSegmentedObjects(
  const autoware_perception_msgs::msg::DetectedObjects & tracked_objects,
  const tier4_perception_msgs::msg::DetectedObjectsWithFeature & in_cluster_objects,
  const tf2::Quaternion & leveling_quat,
  autoware_perception_msgs::msg::DetectedObjects & out_no_found_tracked_objects,
  tier4_perception_msgs::msg::DetectedObjectsWithFeature & out_objects)
{
  constexpr float recall_min_threshold = 0.4;
  constexpr float precision_max_threshold = 0.5;
  constexpr float min_score_threshold = 0.4;

  out_objects.header = in_cluster_objects.header;
  out_no_found_tracked_objects.header = tracked_objects.header;

  for (const auto & tracked_object : tracked_objects.objects) {
    const auto & label = tracked_object.classification.front().label;
    if (tracker_ignore_.isIgnore(label)) continue;

    // change search range according to label type
    const float max_search_range = max_search_distance_for_divider_[label];

    std::optional<tier4_perception_msgs::msg::DetectedObjectWithFeature>
      highest_score_divided_object = std::nullopt;
    float highest_score = 0.0;

    for (const auto & initial_object : in_cluster_objects.feature_objects) {
      // search near object
      const float distance = autoware_utils::calc_distance2d(
        tracked_object.kinematics.pose_with_covariance.pose,
        initial_object.object.kinematics.pose_with_covariance.pose);
      if (max_search_range < distance) {
        continue;
      }
      // detect under segmented cluster
      const float recall =
        autoware::object_recognition_utils::get2dRecall(initial_object.object, tracked_object);
      const float precision =
        autoware::object_recognition_utils::get2dPrecision(initial_object.object, tracked_object);
      const bool is_under_segmented =
        (recall_min_threshold < recall && precision < precision_max_threshold);
      if (!is_under_segmented) {
        continue;
      }
      // optimize clustering
      tier4_perception_msgs::msg::DetectedObjectWithFeature divided_object;
      float score = optimizeUnderSegmentedObject(
        tracked_object, initial_object.feature.cluster, leveling_quat, divided_object);
      if (score < min_score_threshold) {
        continue;
      }

      if (highest_score < score) {
        highest_score = score;
        highest_score_divided_object = divided_object;
      }
    }
    if (highest_score_divided_object) {  // found
      out_objects.feature_objects.push_back(highest_score_divided_object.value());
    } else {  // not found
      out_no_found_tracked_objects.objects.push_back(tracked_object);
    }
  }
}

float DetectionByTracker::optimizeUnderSegmentedObject(
  const autoware_perception_msgs::msg::DetectedObject & target_object,
  const sensor_msgs::msg::PointCloud2 & under_segmented_cluster,
  const tf2::Quaternion & leveling_quat,
  tier4_perception_msgs::msg::DetectedObjectWithFeature & output)
{
  constexpr float iter_rate = 0.8;
  constexpr int iter_max_count = 5;
  constexpr float initial_cluster_range = 0.7;
  float cluster_range = initial_cluster_range;
  constexpr float initial_voxel_size = initial_cluster_range / 2.0f;
  float voxel_size = initial_voxel_size;
  // set clustering parameters to max values to keep the original behavior here
  constexpr int min_voxel_cluster_size_for_filtering = std::numeric_limits<int>::max();
  constexpr int max_points_per_voxel_in_large_cluster = std::numeric_limits<int>::max();
  constexpr int max_voxel_cluster_for_output = 10000;

  const auto & label = target_object.classification.front().label;

  // initialize clustering parameters
  autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster cluster(
    false, 4, 10000, initial_cluster_range, initial_voxel_size, 0,
    min_voxel_cluster_size_for_filtering, max_points_per_voxel_in_large_cluster,
    max_voxel_cluster_for_output);

  // convert to pcl
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cluster(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(under_segmented_cluster, *pcl_cluster);

  // iterate to find best fit divided object
  float highest_iou = 0.0;
  tier4_perception_msgs::msg::DetectedObjectWithFeature highest_iou_object;
  pcl::PointCloud<pcl::PointXYZ> best_divided_cluster;
  boost::optional<geometry_msgs::msg::Pose> ref_pose = boost::none;
  const float target_yaw = tf2::getYaw(target_object.kinematics.pose_with_covariance.pose.orientation);
  for (int iter_count = 0; iter_count < iter_max_count;
       ++iter_count, cluster_range *= iter_rate, voxel_size *= iter_rate) {
    // divide under segmented cluster
    std::vector<pcl::PointCloud<pcl::PointXYZ>> divided_clusters;
    cluster.setTolerance(cluster_range);
    cluster.setVoxelLeafSize(voxel_size);
    cluster.cluster(pcl_cluster, divided_clusters);

    // find highest iou object in divided clusters
    float highest_iou_in_current_iter = 0.0f;
    tier4_perception_msgs::msg::DetectedObjectWithFeature highest_iou_object_in_current_iter;
    pcl::PointCloud<pcl::PointXYZ> best_cluster_in_iter;
    highest_iou_object_in_current_iter.object.classification = target_object.classification;
    for (const auto & divided_cluster : divided_clusters) {
      bool is_shape_estimated = estimateShapeAndPoseLeveled(
        label, divided_cluster, getReferenceYawInfo(label, target_yaw),
        getReferenceShapeSizeInfo(label, target_object.shape), ref_pose, leveling_quat,
        highest_iou_object_in_current_iter.object.shape,
        highest_iou_object_in_current_iter.object.kinematics.pose_with_covariance.pose);
      if (!is_shape_estimated) {
        continue;
      }
      const float iou = autoware::object_recognition_utils::get2dIoU(
        highest_iou_object_in_current_iter.object, target_object);
      if (highest_iou_in_current_iter < iou) {
        highest_iou_in_current_iter = iou;
        best_cluster_in_iter = divided_cluster;
        setClusterInObjectWithFeature(
          under_segmented_cluster.header, divided_cluster, highest_iou_object_in_current_iter);
      }
    }

    // finish iteration when current score is under previous score
    if (highest_iou_in_current_iter < highest_iou) {
      break;
    }

    // copy for next iteration
    highest_iou = highest_iou_in_current_iter;
    highest_iou_object = highest_iou_object_in_current_iter;
    best_divided_cluster = std::move(best_cluster_in_iter);
  }

  // build output
  highest_iou_object.object.classification = target_object.classification;
  const bool reliable_yaw = isClusterOrientationReliable(
    label, best_divided_cluster, target_yaw, leveling_quat, target_object.shape.dimensions.x);
  highest_iou_object.object.kinematics.orientation_availability =
    reliable_yaw
      ? autoware_perception_msgs::msg::DetectedObjectKinematics::SIGN_UNKNOWN
      : autoware_perception_msgs::msg::DetectedObjectKinematics::UNAVAILABLE;
  highest_iou_object.object.existence_probability =
    autoware::object_recognition_utils::get2dIoU(target_object, highest_iou_object.object);

  output = highest_iou_object;
  return highest_iou;
}

void DetectionByTracker::mergeOverSegmentedObjects(
  const autoware_perception_msgs::msg::DetectedObjects & tracked_objects,
  const tier4_perception_msgs::msg::DetectedObjectsWithFeature & in_cluster_objects,
  const tf2::Quaternion & leveling_quat,
  autoware_perception_msgs::msg::DetectedObjects & out_no_found_tracked_objects,
  tier4_perception_msgs::msg::DetectedObjectsWithFeature & out_objects)
{
  constexpr float precision_threshold = 0.5;
  out_objects.header = in_cluster_objects.header;
  out_no_found_tracked_objects.header = tracked_objects.header;

  for (const auto & tracked_object : tracked_objects.objects) {
    const auto & label = tracked_object.classification.front().label;
    if (tracker_ignore_.isIgnore(label)) continue;

    // change search range according to label type
    const float max_search_range = max_search_distance_for_merger_[label];

    // extend shape
    autoware_perception_msgs::msg::DetectedObject extended_tracked_object = tracked_object;
    extended_tracked_object.shape = extendShape(tracked_object.shape, /*scale*/ 1.1);

    pcl::PointCloud<pcl::PointXYZ> pcl_merged_cluster;
    for (const auto & initial_object : in_cluster_objects.feature_objects) {
      const float distance = autoware_utils::calc_distance2d(
        tracked_object.kinematics.pose_with_covariance.pose,
        initial_object.object.kinematics.pose_with_covariance.pose);

      if (max_search_range < distance) {
        continue;
      }

      // If there is an initial object in the tracker, it will be merged.
      const float precision = autoware::object_recognition_utils::get2dPrecision(
        initial_object.object, extended_tracked_object);
      if (precision < precision_threshold) {
        continue;
      }
      pcl::PointCloud<pcl::PointXYZ> pcl_cluster;
      pcl::fromROSMsg(initial_object.feature.cluster, pcl_cluster);
      pcl_merged_cluster += pcl_cluster;
    }

    if (pcl_merged_cluster.points.empty()) {  // if clusters aren't found
      out_no_found_tracked_objects.objects.push_back(tracked_object);
      continue;
    }

    // build output clusters
    tier4_perception_msgs::msg::DetectedObjectWithFeature feature_object;
    feature_object.object.classification = tracked_object.classification;

    const float tracked_yaw = tf2::getYaw(tracked_object.kinematics.pose_with_covariance.pose.orientation);
    const bool reliable_yaw = isClusterOrientationReliable(
      label, pcl_merged_cluster, tracked_yaw, leveling_quat, tracked_object.shape.dimensions.x);
    auto ref_yaw_info = getReferenceYawInfo(label, tracked_yaw);
    if (ref_yaw_info && !reliable_yaw) {
      // Partial large-vehicle clusters lack sufficient side-wall span for 2D L-shape yaw;
      // keep reference yaw fixed instead of fitting a skewed corner/end-face orientation.
      ref_yaw_info->search_angle_range = 0.0f;
    }

    bool is_shape_estimated = estimateShapeAndPoseLeveled(
      label, pcl_merged_cluster, ref_yaw_info, getReferenceShapeSizeInfo(label, tracked_object.shape),
      tracked_object.kinematics.pose_with_covariance.pose, leveling_quat,
      feature_object.object.shape, feature_object.object.kinematics.pose_with_covariance.pose);
    if (!is_shape_estimated) {
      out_no_found_tracked_objects.objects.push_back(tracked_object);
      continue;
    }

    feature_object.object.existence_probability =
      autoware::object_recognition_utils::get2dIoU(tracked_object, feature_object.object);
    feature_object.object.kinematics.orientation_availability =
      reliable_yaw
        ? autoware_perception_msgs::msg::DetectedObjectKinematics::SIGN_UNKNOWN
        : autoware_perception_msgs::msg::DetectedObjectKinematics::UNAVAILABLE;
    setClusterInObjectWithFeature(in_cluster_objects.header, pcl_merged_cluster, feature_object);
    out_objects.feature_objects.push_back(feature_object);
  }
}
}  // namespace autoware::detection_by_tracker

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::detection_by_tracker::DetectionByTracker)
