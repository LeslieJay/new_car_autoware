#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <tier4_perception_msgs/msg/detected_objects_with_feature.hpp>
#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <opencv2/opencv.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <std_msgs/msg/u_int8.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <set>
#include <sstream>
#include <string>
#include <vector>

// 后视泊车 BEV 障碍物预警节点：
// 1. 支持 BEV 地面单应投影模式（默认）：将 YOLO 2D 检测框底边有效接地线段通过
//    Kannala-Brandt 鱼眼去畸变 + 地面单应矩阵 H_img_to_ground 映射到自车后方物理地面坐标 (X_g, Y_g)（米），
//    仅当障碍物实际接地位置进入自车正后方物理走廊才触发 WARNING / CAUTION / STOP，彻底消除侧方高大物体误停。
// 2. 支持类别白名单过滤、置信度与尺寸过滤、以及状态机时序防抖（连续 N 帧确认升级 / M 帧确认恢复）。
// 3. 发布左右分屏「泊车双视角」调试图：左屏为实车倒车影像 + 贴地泊车引导线与目标距离，右屏为 BEV 俯视图与落点。
// 4. 若未加载 BEV 矩阵或关闭 use_bev_mode，自动回退为改进版 2D 梯形底边接地判定。
class RearPedestrianWarningNode : public rclcpp::Node {
public:
    RearPedestrianWarningNode() : Node("rear_pedestrian_warning_node") {
        // ---- 1. 声明基础与监控参数 ----
        this->declare_parameter<std::vector<long>>("stop_zone_coords", {469, 1200, 556, 809, 1366, 809, 1453, 1200});
        this->declare_parameter<std::vector<long>>("caution_zone_coords", {556, 809, 697, 366, 1225, 366, 1366, 809});
        this->declare_parameter<std::vector<long>>("warning_zone_coords", {697, 366, 787, 139, 1135, 139, 1225, 366});
        this->declare_parameter<double>("input_timeout_sec", 3.0);
        this->declare_parameter<double>("warn_interval_sec", 5.0);
        this->declare_parameter<double>("sync_diff_warn_sec", 0.2);
        this->declare_parameter<bool>("use_sensor_qos_for_image", true);

        // ---- 2. 声明 BEV 标定与物理走廊参数 ----
        this->declare_parameter<bool>("use_bev_mode", true);
        this->declare_parameter<int>("image_width", 1920);
        this->declare_parameter<int>("image_height", 1200);
        this->declare_parameter<std::vector<double>>("camera_K", std::vector<double>{});
        this->declare_parameter<std::vector<double>>("camera_D", std::vector<double>{});
        this->declare_parameter<std::vector<double>>("camera_P", std::vector<double>{});
        this->declare_parameter<std::vector<double>>("H_img_to_ground", std::vector<double>{});
        this->declare_parameter<std::vector<double>>("H_ground_to_img", std::vector<double>{});
        this->declare_parameter<double>("camera_y_offset_m", 0.0);

        this->declare_parameter<double>("vehicle_width_m", 1.45);
        this->declare_parameter<double>("lateral_margin_m", 0.25);
        this->declare_parameter<double>("stop_max_dist_m", 1.5);
        this->declare_parameter<double>("caution_max_dist_m", 3.5);
        this->declare_parameter<double>("warning_max_dist_m", 6.0);
        this->declare_parameter<double>("min_detect_dist_m", -0.2);
        this->declare_parameter<double>("max_valid_ground_dist_m", 25.0);

        // ---- 3. 声明检测过滤与接地判定参数 ----
        // 默认关闭类别过滤（全类别检测，包含 255）；仅当 enable_class_filter=true 时才启用 allowed_labels 白名单
        this->declare_parameter<bool>("enable_class_filter", false);
        this->declare_parameter<std::vector<long>>("allowed_labels", {0, 1, 2, 3, 5});
        this->declare_parameter<double>("min_confidence", 0.40);
        this->declare_parameter<int>("min_box_width_px", 20);
        this->declare_parameter<int>("min_box_height_px", 25);
        this->declare_parameter<double>("bottom_edge_trim_ratio", 0.15);
        this->declare_parameter<double>("bottom_inner_trim_ratio", 0.0);
        this->declare_parameter<int>("bottom_sample_points", 5);
        this->declare_parameter<int>("bottom_truncation_margin_px", 30);
        this->declare_parameter<double>("bottom_truncated_extra_margin_m", 0.25);
        this->declare_parameter<double>("min_corridor_overlap_m", 0.05);

        // ---- 4. 声明时序防抖（迟滞状态机）参数 ----
        this->declare_parameter<int>("trigger_confirm_frames", 2);
        this->declare_parameter<int>("clear_confirm_frames", 5);

        // ---- 5. 声明双视角调试图参数 ----
        this->declare_parameter<bool>("publish_debug_image", true);
        this->declare_parameter<bool>("show_bev_dual_view", true);
        this->declare_parameter<int>("bev_width_px", 520);
        this->declare_parameter<int>("bev_height_px", 720);
        this->declare_parameter<double>("bev_px_per_m", 80.0);
        this->declare_parameter<int>("bev_bumper_margin_px", 64);

        // 读取监控参数
        input_timeout_sec_ = this->get_parameter("input_timeout_sec").as_double();
        warn_interval_sec_ = this->get_parameter("warn_interval_sec").as_double();
        sync_diff_warn_sec_ = this->get_parameter("sync_diff_warn_sec").as_double();
        bool use_sensor_qos_for_image = this->get_parameter("use_sensor_qos_for_image").as_bool();

        if (input_timeout_sec_ <= 0.0) input_timeout_sec_ = 3.0;
        if (warn_interval_sec_ <= 0.0) warn_interval_sec_ = 5.0;
        if (sync_diff_warn_sec_ <= 0.0) sync_diff_warn_sec_ = 0.2;

        // 读取过滤与防抖参数
        enable_class_filter_ = this->get_parameter("enable_class_filter").as_bool();
        auto labels = this->get_parameter("allowed_labels").as_integer_array();
        for (long l : labels) {
            if (l >= 0 && l <= 255) allowed_labels_.insert(static_cast<uint8_t>(l));
        }
        min_confidence_ = this->get_parameter("min_confidence").as_double();
        min_box_width_px_ = static_cast<int>(this->get_parameter("min_box_width_px").as_int());
        min_box_height_px_ = static_cast<int>(this->get_parameter("min_box_height_px").as_int());
        bottom_edge_trim_ratio_ = std::clamp(this->get_parameter("bottom_edge_trim_ratio").as_double(), 0.0, 0.45);
        bottom_inner_trim_ratio_ = std::clamp(this->get_parameter("bottom_inner_trim_ratio").as_double(), 0.0, 0.45);
        bottom_sample_points_ = std::max(1, static_cast<int>(this->get_parameter("bottom_sample_points").as_int()));
        bottom_truncation_margin_px_ = std::max(0, static_cast<int>(this->get_parameter("bottom_truncation_margin_px").as_int()));
        bottom_truncated_extra_margin_m_ = std::max(0.0, this->get_parameter("bottom_truncated_extra_margin_m").as_double());
        min_corridor_overlap_m_ = std::max(0.0, this->get_parameter("min_corridor_overlap_m").as_double());

        trigger_confirm_frames_ = std::max(1, static_cast<int>(this->get_parameter("trigger_confirm_frames").as_int()));
        clear_confirm_frames_ = std::max(1, static_cast<int>(this->get_parameter("clear_confirm_frames").as_int()));

        publish_debug_image_ = this->get_parameter("publish_debug_image").as_bool();
        show_bev_dual_view_ = this->get_parameter("show_bev_dual_view").as_bool();
        bev_width_px_ = std::max(200, static_cast<int>(this->get_parameter("bev_width_px").as_int()));
        bev_height_px_ = std::max(240, static_cast<int>(this->get_parameter("bev_height_px").as_int()));
        bev_px_per_m_ = std::max(20.0, this->get_parameter("bev_px_per_m").as_double());
        bev_bumper_margin_px_ = std::max(20, static_cast<int>(this->get_parameter("bev_bumper_margin_px").as_int()));

        // 读取物理走廊与 BEV 参数
        vehicle_width_m_ = std::max(0.4, this->get_parameter("vehicle_width_m").as_double());
        lateral_margin_m_ = std::max(0.0, this->get_parameter("lateral_margin_m").as_double());
        corridor_half_width_m_ = vehicle_width_m_ * 0.5 + lateral_margin_m_;
        stop_max_dist_m_ = std::max(0.1, this->get_parameter("stop_max_dist_m").as_double());
        caution_max_dist_m_ = std::max(stop_max_dist_m_, this->get_parameter("caution_max_dist_m").as_double());
        warning_max_dist_m_ = std::max(caution_max_dist_m_, this->get_parameter("warning_max_dist_m").as_double());
        min_detect_dist_m_ = this->get_parameter("min_detect_dist_m").as_double();
        max_valid_ground_dist_m_ = std::max(warning_max_dist_m_ + 2.0, this->get_parameter("max_valid_ground_dist_m").as_double());
        camera_y_offset_m_ = this->get_parameter("camera_y_offset_m").as_double();

        // 加载 2D 兜底多边形与 BEV 标定矩阵
        loadPolygonZones();
        loadBevCalibration();

        // 初始化发布者
        pub_warning_level_ = this->create_publisher<std_msgs::msg::UInt8>("/control/rear_warning_level", 10);
        pub_debug_image_ = this->create_publisher<sensor_msgs::msg::Image>("/perception/rear_pedestrian_warning/debug_image", 10);

        // 配置带有时间同步的订阅者（ApproximateTime）
        rmw_qos_profile_t image_qos = use_sensor_qos_for_image ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
        sub_image_.subscribe(this, "/cam1/image_rect", image_qos);
        sub_objects_.subscribe(this, "/perception/object_recognition/detection/rois0", rmw_qos_profile_default);

        sub_image_.registerCallback(&RearPedestrianWarningNode::onImageReceived, this);
        sub_objects_.registerCallback(&RearPedestrianWarningNode::onObjectsReceived, this);

        sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(30), sub_image_, sub_objects_);
        sync_->registerCallback(std::bind(&RearPedestrianWarningNode::syncCallback, this, std::placeholders::_1, std::placeholders::_2));

        // 输入与同步状态看门狗定时器
        start_time_ = std::chrono::steady_clock::now();
        last_image_recv_time_ = start_time_;
        last_objects_recv_time_ = start_time_;
        last_sync_time_ = start_time_;
        watchdog_timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&RearPedestrianWarningNode::checkInputAndSyncStatus, this));

        RCLCPP_INFO(
            this->get_logger(),
            "【安全警报】倒车后方预警节点已启动！模式: %s | 订阅图像: [%s] (QoS=%s) | 订阅目标: [%s] | 发布预警: [%s]",
            bev_ready_ ? "BEV 泊车俯视物理坐标判定" : "2D 梯形底边接地判定（回退模式）",
            getImageTopicName().c_str(),
            use_sensor_qos_for_image ? "sensor_data(BestEffort)" : "default(Reliable)",
            getObjectsTopicName().c_str(),
            pub_warning_level_->get_topic_name());

        if (bev_ready_) {
            RCLCPP_INFO(
                this->get_logger(),
                "BEV 物理走廊: 车宽=%.2fm + 双侧余量=2x%.2fm (总宽=%.2fm), STOP<=%.2fm, CAUTION<=%.2fm, WARNING<=%.2fm | "
                "过滤: conf>=%.2f, 类别=%s | 防抖: 触发=%d帧, 恢复=%d帧",
                vehicle_width_m_, lateral_margin_m_, corridor_half_width_m_ * 2.0,
                stop_max_dist_m_, caution_max_dist_m_, warning_max_dist_m_,
                min_confidence_, enable_class_filter_ ? "白名单" : "全类别",
                trigger_confirm_frames_, clear_confirm_frames_);
        }
    }

private:
    enum WarningLevel { SAFE = 0, WARNING = 1, CAUTION = 2, STOP = 3 };

    struct GroundDetectionVis {
        cv::Rect raw_box;
        std::string class_name;
        float confidence{0.0f};
        bool filtered_out{false};
        std::string filter_reason;
        WarningLevel level{SAFE};
        bool has_ground{false};
        std::vector<cv::Point2d> ground_pts;   // (X_g, Y_g) in meters
        std::vector<cv::Point> raw_bottom_pts; // sampled bottom points in raw image
        double nearest_y_m{0.0};
        double center_x_m{0.0};
    };

    static const char* levelToString(WarningLevel level) {
        switch (level) {
            case SAFE: return "SAFE";
            case WARNING: return "WARNING";
            case CAUTION: return "CAUTION";
            case STOP: return "STOP";
            default: return "UNKNOWN";
        }
    }

    static cv::Scalar levelToColor(WarningLevel level) {
        switch (level) {
            case WARNING: return cv::Scalar(0, 255, 255);  // 黄
            case CAUTION: return cv::Scalar(0, 165, 255);  // 橙
            case STOP:    return cv::Scalar(0, 0, 255);    // 红
            case SAFE:
            default:      return cv::Scalar(0, 255, 0);    // 绿
        }
    }

    static std::string labelToName(uint8_t label) {
        switch (label) {
            case 0: return "Pedestrian";
            case 1: return "Bicycle";
            case 2: return "Car";
            case 3: return "Truck";
            case 5: return "Bus";
            case 255: return "Unknown";
            default: return "Obstacle";
        }
    }

    std::string getImageTopicName() const {
        return sub_image_.getSubscriber() ? sub_image_.getSubscriber()->get_topic_name() : sub_image_.getTopic();
    }

    std::string getObjectsTopicName() const {
        return sub_objects_.getSubscriber() ? sub_objects_.getSubscriber()->get_topic_name() : sub_objects_.getTopic();
    }

    bool shouldLogThrottled(std::chrono::steady_clock::time_point& last_log_time, double interval_sec) {
        auto now = std::chrono::steady_clock::now();
        if (last_log_time == std::chrono::steady_clock::time_point{} ||
            std::chrono::duration<double>(now - last_log_time).count() >= interval_sec) {
            last_log_time = now;
            return true;
        }
        return false;
    }

    // ---- 加载 BEV 标定矩阵 ----
    void loadBevCalibration() {
        bool want_bev = this->get_parameter("use_bev_mode").as_bool();
        if (!want_bev) {
            bev_ready_ = false;
            return;
        }

        calib_img_width_ = static_cast<int>(this->get_parameter("image_width").as_int());
        calib_img_height_ = static_cast<int>(this->get_parameter("image_height").as_int());
        auto k_vec = this->get_parameter("camera_K").as_double_array();
        auto d_vec = this->get_parameter("camera_D").as_double_array();
        auto p_vec = this->get_parameter("camera_P").as_double_array();
        auto h_i2g_vec = this->get_parameter("H_img_to_ground").as_double_array();
        auto h_g2i_vec = this->get_parameter("H_ground_to_img").as_double_array();

        if (k_vec.size() != 9 || d_vec.size() != 4 || p_vec.size() != 9 || h_i2g_vec.size() != 9) {
            RCLCPP_WARN(
                this->get_logger(),
                "BEV 标定参数不完整 (K=%zu, D=%zu, P=%zu, H_img_to_ground=%zu)，自动回退为 2D 梯形底边判定模式。",
                k_vec.size(), d_vec.size(), p_vec.size(), h_i2g_vec.size());
            bev_ready_ = false;
            return;
        }

        K_calib_ = cv::Mat(3, 3, CV_64F, k_vec.data()).clone();
        D_calib_ = cv::Mat(4, 1, CV_64F, d_vec.data()).clone();
        P_calib_ = cv::Mat(3, 3, CV_64F, p_vec.data()).clone();
        H_img2g_calib_ = cv::Mat(3, 3, CV_64F, h_i2g_vec.data()).clone();

        if (h_g2i_vec.size() == 9) {
            H_g2img_calib_ = cv::Mat(3, 3, CV_64F, h_g2i_vec.data()).clone();
        } else {
            H_g2img_calib_ = H_img2g_calib_.inv();
        }

        bev_ready_ = true;
    }

    // ---- 按当前实际图像分辨率构建运行时内参、H 矩阵与 BEV 快速重映射 LUT ----
    void ensureBevRuntimeCache(int img_w, int img_h) {
        if (!bev_ready_) return;
        if (bev_cache_w_ == img_w && bev_cache_h_ == img_h) return;

        double sx = (calib_img_width_ > 0) ? (static_cast<double>(img_w) / calib_img_width_) : 1.0;
        double sy = (calib_img_height_ > 0) ? (static_cast<double>(img_h) / calib_img_height_) : 1.0;

        cv::Mat S = (cv::Mat_<double>(3, 3) << sx, 0.0, 0.0, 0.0, sy, 0.0, 0.0, 0.0, 1.0);
        cv::Mat S_inv = (cv::Mat_<double>(3, 3) << 1.0 / sx, 0.0, 0.0, 0.0, 1.0 / sy, 0.0, 0.0, 0.0, 1.0);

        K_run_ = S * K_calib_;
        P_run_ = S * P_calib_;
        H_g2img_run_ = S * H_g2img_calib_;
        H_img2g_run_ = H_img2g_calib_ * S_inv;

        // 计算图像底边中点在 H_img2g 下的齐次分母符号，防止高于地平线的点产生反向投影
        double ref_w = H_img2g_run_.at<double>(2, 0) * (img_w * 0.5)
                     + H_img2g_run_.at<double>(2, 1) * (img_h - 1.0)
                     + H_img2g_run_.at<double>(2, 2);
        ground_w_sign_ = (ref_w >= 0.0) ? 1.0 : -1.0;

        // 预计算 BEV 画布像素 -> 原始鱼眼图像像素的直接重映射 LUT（单次 remap < 1ms）
        buildBevLookupTable(img_w, img_h);

        // 预计算投影回原始鱼眼图像的贴地泊车引导线多边形（无需每帧重复投影）
        buildProjectedCameraGuides(img_w, img_h);

        bev_cache_w_ = img_w;
        bev_cache_h_ = img_h;
        RCLCPP_INFO(
            this->get_logger(),
            "已完成 BEV 运行时 LUT 构建（图像 %dx%d，BEV %dx%d，%.1f px/m）。",
            img_w, img_h, bev_width_px_, bev_height_px_, bev_px_per_m_);
    }

    // 批量将地面坐标 (X_g, Y_g) 投影回原始鱼眼图像像素坐标 (u_raw, v_raw)
    std::vector<cv::Point2d> projectGroundToRawFisheye(const std::vector<cv::Point2d>& ground_pts, std::vector<bool>& valid_mask) const {
        const size_t n = ground_pts.size();
        std::vector<cv::Point2d> out(n, cv::Point2d(-1.0, -1.0));
        valid_mask.assign(n, false);
        if (n == 0 || !bev_ready_) return out;

        const double fx_p = P_run_.at<double>(0, 0);
        const double fy_p = P_run_.at<double>(1, 1);
        const double cx_p = P_run_.at<double>(0, 2);
        const double cy_p = P_run_.at<double>(1, 2);

        // 检查参考地面点 (0, 2.0) 的正向符号（确保在相机前方）
        double ref_z = H_g2img_run_.at<double>(2, 1) * 2.0 + H_g2img_run_.at<double>(2, 2);
        double front_sign = (ref_z >= 0.0) ? 1.0 : -1.0;

        std::vector<cv::Point3d> rays;
        std::vector<size_t> ray_indices;
        rays.reserve(n);
        ray_indices.reserve(n);

        for (size_t i = 0; i < n; ++i) {
            double xg = ground_pts[i].x;
            double yg = ground_pts[i].y;
            double u_h = H_g2img_run_.at<double>(0, 0) * xg + H_g2img_run_.at<double>(0, 1) * yg + H_g2img_run_.at<double>(0, 2);
            double v_h = H_g2img_run_.at<double>(1, 0) * xg + H_g2img_run_.at<double>(1, 1) * yg + H_g2img_run_.at<double>(1, 2);
            double w_h = H_g2img_run_.at<double>(2, 0) * xg + H_g2img_run_.at<double>(2, 1) * yg + H_g2img_run_.at<double>(2, 2);

            if (w_h * front_sign <= 1e-4) continue;
            double u_u = u_h / w_h;
            double v_u = v_h / w_h;
            double xn = (u_u - cx_p) / fx_p;
            double yn = (v_u - cy_p) / fy_p;
            rays.emplace_back(xn, yn, 1.0);
            ray_indices.push_back(i);
        }

        if (rays.empty()) return out;

        std::vector<cv::Point2d> raw_uv;
        cv::Vec3d zero_vec(0.0, 0.0, 0.0);
        cv::fisheye::projectPoints(rays, raw_uv, zero_vec, zero_vec, K_run_, D_calib_);

        for (size_t k = 0; k < ray_indices.size(); ++k) {
            out[ray_indices[k]] = raw_uv[k];
            valid_mask[ray_indices[k]] = true;
        }
        return out;
    }

    // 将原始鱼眼图像像素点批量映射到地面物理坐标 (X_g, Y_g)
    bool projectRawFisheyeToGround(const std::vector<cv::Point2d>& raw_pts,
                                   std::vector<cv::Point2d>& ground_pts,
                                   std::vector<bool>& valid_mask) const {
        const size_t n = raw_pts.size();
        ground_pts.assign(n, cv::Point2d(0.0, 0.0));
        valid_mask.assign(n, false);
        if (n == 0 || !bev_ready_) return false;

        std::vector<cv::Point2d> undist_pts;
        cv::fisheye::undistortPoints(raw_pts, undist_pts, K_run_, D_calib_, cv::noArray(), P_run_);

        bool any_valid = false;
        for (size_t i = 0; i < n; ++i) {
            double u = undist_pts[i].x;
            double v = undist_pts[i].y;
            double x_h = H_img2g_run_.at<double>(0, 0) * u + H_img2g_run_.at<double>(0, 1) * v + H_img2g_run_.at<double>(0, 2);
            double y_h = H_img2g_run_.at<double>(1, 0) * u + H_img2g_run_.at<double>(1, 1) * v + H_img2g_run_.at<double>(1, 2);
            double w_h = H_img2g_run_.at<double>(2, 0) * u + H_img2g_run_.at<double>(2, 1) * v + H_img2g_run_.at<double>(2, 2);

            if (w_h * ground_w_sign_ <= 1e-6) continue;
            double xg = x_h / w_h;
            double yg = y_h / w_h;
            if (!std::isfinite(xg) || !std::isfinite(yg)) continue;
            if (yg < min_detect_dist_m_ - 0.5 || yg > max_valid_ground_dist_m_) continue;

            ground_pts[i] = cv::Point2d(xg, yg);
            valid_mask[i] = true;
            any_valid = true;
        }
        return any_valid;
    }

    void buildBevLookupTable(int img_w, int img_h) {
        bev_map_x_ = cv::Mat(bev_height_px_, bev_width_px_, CV_32FC1, cv::Scalar(-1.0f));
        bev_map_y_ = cv::Mat(bev_height_px_, bev_width_px_, CV_32FC1, cv::Scalar(-1.0f));

        const double cx_bev = bev_width_px_ * 0.5;
        const double cy_bev = static_cast<double>(bev_height_px_ - bev_bumper_margin_px_);
        const double min_valid_y = std::max(0.05, camera_y_offset_m_ + 0.05);

        std::vector<cv::Point2d> g_pts;
        std::vector<std::pair<int, int>> bev_coords;
        g_pts.reserve(static_cast<size_t>(bev_width_px_) * static_cast<size_t>(bev_height_px_));
        bev_coords.reserve(g_pts.capacity());

        for (int v = 0; v < bev_height_px_; ++v) {
            double yg = (cy_bev - v) / bev_px_per_m_;
            if (yg < min_valid_y) continue;
            for (int u = 0; u < bev_width_px_; ++u) {
                double xg = (u - cx_bev) / bev_px_per_m_;
                g_pts.emplace_back(xg, yg);
                bev_coords.emplace_back(u, v);
            }
        }

        std::vector<bool> valid;
        auto raw_uv = projectGroundToRawFisheye(g_pts, valid);
        for (size_t i = 0; i < bev_coords.size(); ++i) {
            if (!valid[i]) continue;
            double rx = raw_uv[i].x;
            double ry = raw_uv[i].y;
            if (rx >= 0.0 && rx < static_cast<double>(img_w) && ry >= 0.0 && ry < static_cast<double>(img_h)) {
                int bu = bev_coords[i].first;
                int bv = bev_coords[i].second;
                bev_map_x_.at<float>(bv, bu) = static_cast<float>(rx);
                bev_map_y_.at<float>(bv, bu) = static_cast<float>(ry);
            }
        }

        // 转为定点数格式，OpenCV remap 更快
        cv::convertMaps(bev_map_x_, bev_map_y_, bev_map1_, bev_map2_, CV_16SC2);
    }

    void buildProjectedCameraGuides(int img_w, int img_h) {
        auto build_zone_poly = [this, img_w, img_h](double y0, double y1) -> std::vector<cv::Point> {
            std::vector<cv::Point> poly;
            double min_y = std::max(0.25, camera_y_offset_m_ + 0.15);
            double y0_s = std::max(y0, min_y);
            if (y1 <= y0_s) return poly;

            // 先沿左右边找到刚进入画面底边的最近可见距离，防止底角变形
            auto find_near_y = [this, img_h](double x_side, double ya, double yb) -> double {
                const int steps = 80;
                std::vector<cv::Point2d> samples;
                samples.reserve(steps + 1);
                for (int i = 0; i <= steps; ++i) {
                    double y = ya + (yb - ya) * (static_cast<double>(i) / steps);
                    samples.emplace_back(x_side, y);
                }
                std::vector<bool> valid;
                auto uvs = projectGroundToRawFisheye(samples, valid);
                for (int i = 0; i <= steps; ++i) {
                    if (valid[i] && uvs[i].y <= static_cast<double>(img_h)) {
                        return samples[i].y;
                    }
                }
                return yb;
            };

            double near_l = find_near_y(-corridor_half_width_m_, y0_s, y1);
            double near_r = find_near_y(+corridor_half_width_m_, y0_s, y1);
            double y_start = std::max(near_l, near_r);
            if (y1 <= y_start + 0.02) return poly;

            const int segs = 12;
            std::vector<cv::Point2d> g_poly;
            g_poly.reserve((segs + 1) * 2);
            for (int i = 0; i <= segs; ++i) {
                double y = y_start + (y1 - y_start) * (static_cast<double>(i) / segs);
                g_poly.emplace_back(-corridor_half_width_m_, y);
            }
            for (int i = segs; i >= 0; --i) {
                double y = y_start + (y1 - y_start) * (static_cast<double>(i) / segs);
                g_poly.emplace_back(+corridor_half_width_m_, y);
            }

            std::vector<bool> valid;
            auto uvs = projectGroundToRawFisheye(g_poly, valid);
            for (size_t i = 0; i < uvs.size(); ++i) {
                if (!valid[i]) continue;
                int px = static_cast<int>(std::lround(std::clamp(uvs[i].x, 0.0, static_cast<double>(img_w - 1))));
                int py = static_cast<int>(std::lround(std::clamp(uvs[i].y, 0.0, static_cast<double>(img_h - 1))));
                poly.emplace_back(px, py);
            }
            return poly;
        };

        proj_stop_poly_ = build_zone_poly(0.0, stop_max_dist_m_);
        proj_caution_poly_ = build_zone_poly(stop_max_dist_m_, caution_max_dist_m_);
        proj_warning_poly_ = build_zone_poly(caution_max_dist_m_, warning_max_dist_m_);

        // 预计算每 1m 距离刻度横线
        proj_meter_ticks_.clear();
        int max_m = static_cast<int>(std::floor(warning_max_dist_m_));
        for (int m = 1; m <= max_m; ++m) {
            std::vector<cv::Point2d> seg = {
                cv::Point2d(-corridor_half_width_m_, static_cast<double>(m)),
                cv::Point2d(+corridor_half_width_m_, static_cast<double>(m))
            };
            std::vector<bool> valid;
            auto uvs = projectGroundToRawFisheye(seg, valid);
            if (valid[0] && valid[1] &&
                uvs[0].y >= 0.0 && uvs[0].y < img_h &&
                uvs[1].y >= 0.0 && uvs[1].y < img_h) {
                proj_meter_ticks_.push_back({
                    m,
                    cv::Point(static_cast<int>(std::lround(uvs[0].x)), static_cast<int>(std::lround(uvs[0].y))),
                    cv::Point(static_cast<int>(std::lround(uvs[1].x)), static_cast<int>(std::lround(uvs[1].y)))
                });
            }
        }
    }

    // ---- 核心：BEV 地面坐标判定单个 2D 检测框 ----
    WarningLevel evaluateBoxInBev(const cv::Rect& bbox, int img_w, int img_h, GroundDetectionVis& vis) const {
        const double x_min = static_cast<double>(bbox.x);
        const double x_max = static_cast<double>(bbox.x + bbox.width);
        const double y_bottom = std::min(static_cast<double>(img_h - 1), static_cast<double>(bbox.y + bbox.height));

        // 检测框是否紧贴画面底沿被截断（说明目标极近车尾，脚部已被画面切掉，底边实际在腰/胸高度 z>0）
        const bool bottom_truncated = (bbox.y + bbox.height) >= (img_h - 1 - bottom_truncation_margin_px_);

        // 高位俯视透视规律：位于画面左侧的直立行人头部向左外倾、脚底在框的【右下（内侧）】；
        // 位于画面右侧的直立行人头部向右外倾、脚底在框的【左下（内侧）】。
        // 因此：朝向画面中心的内侧边用 bottom_inner_trim_ratio_（默认 0.0，不削脚！），
        // 仅对外侧边（头部下方空白地面）做 bottom_edge_trim_ratio_ 内缩；贴底截断目标双侧均不内缩。
        const double box_cx = 0.5 * (x_min + x_max);
        const double img_cx = 0.5 * static_cast<double>(img_w);
        double trim_left = 0.0;
        double trim_right = 0.0;
        if (!bottom_truncated) {
            if (box_cx < img_cx - bbox.width * 0.15) {
                // 目标在画面左侧：左为外侧，右为内侧（脚所在侧）
                trim_left = bbox.width * bottom_edge_trim_ratio_;
                trim_right = bbox.width * bottom_inner_trim_ratio_;
            } else if (box_cx > img_cx + bbox.width * 0.15) {
                // 目标在画面右侧：左为内侧（脚所在侧），右为外侧
                trim_left = bbox.width * bottom_inner_trim_ratio_;
                trim_right = bbox.width * bottom_edge_trim_ratio_;
            } else {
                // 目标在正中：双侧温和内缩
                trim_left = bbox.width * bottom_edge_trim_ratio_;
                trim_right = bbox.width * bottom_edge_trim_ratio_;
            }
        }
        const double sample_x0 = std::clamp(x_min + trim_left, 0.0, static_cast<double>(img_w - 1));
        const double sample_x1 = std::clamp(x_max - trim_right, sample_x0, static_cast<double>(img_w - 1));

        // 贴底截断目标因底边实际高于地面 (z>0)，按 z=0 投影时 |x| 会被外扩 h/(h-z) 倍，补偿额外横向余量
        const double effective_half_w = bottom_truncated
            ? (corridor_half_width_m_ + bottom_truncated_extra_margin_m_)
            : corridor_half_width_m_;

        std::vector<cv::Point2d> raw_pts;
        raw_pts.reserve(static_cast<size_t>(bottom_sample_points_));
        vis.raw_bottom_pts.clear();

        if (bottom_sample_points_ == 1) {
            double xc = 0.5 * (sample_x0 + sample_x1);
            raw_pts.emplace_back(xc, y_bottom);
            vis.raw_bottom_pts.emplace_back(static_cast<int>(std::lround(xc)), static_cast<int>(std::lround(y_bottom)));
        } else {
            for (int i = 0; i < bottom_sample_points_; ++i) {
                double alpha = static_cast<double>(i) / (bottom_sample_points_ - 1);
                double xs = sample_x0 + (sample_x1 - sample_x0) * alpha;
                raw_pts.emplace_back(xs, y_bottom);
                vis.raw_bottom_pts.emplace_back(static_cast<int>(std::lround(xs)), static_cast<int>(std::lround(y_bottom)));
            }
        }

        std::vector<cv::Point2d> g_pts;
        std::vector<bool> valid;
        if (!projectRawFisheyeToGround(raw_pts, g_pts, valid)) {
            return SAFE;
        }

        double seg_x_min = 1e9;
        double seg_x_max = -1e9;
        double nearest_y_all = 1e9;
        double sum_x = 0.0;
        int valid_cnt = 0;
        double nearest_y_in_corridor = 1e9;
        bool center_in_corridor = false;
        const int center_idx = bottom_sample_points_ / 2;

        vis.ground_pts.clear();
        for (size_t i = 0; i < g_pts.size(); ++i) {
            if (!valid[i]) continue;
            vis.ground_pts.push_back(g_pts[i]);
            seg_x_min = std::min(seg_x_min, g_pts[i].x);
            seg_x_max = std::max(seg_x_max, g_pts[i].x);
            nearest_y_all = std::min(nearest_y_all, g_pts[i].y);
            sum_x += g_pts[i].x;
            ++valid_cnt;

            if (std::abs(g_pts[i].x) <= effective_half_w) {
                nearest_y_in_corridor = std::min(nearest_y_in_corridor, g_pts[i].y);
                if (static_cast<int>(i) == center_idx) {
                    center_in_corridor = true;
                }
            }
        }

        if (valid_cnt == 0) return SAFE;

        vis.has_ground = true;
        vis.nearest_y_m = nearest_y_all;
        vis.center_x_m = sum_x / valid_cnt;

        // 计算目标底边线段与自车后方走廊 [-effective_half_w, +effective_half_w] 的横向物理重叠宽度（米）
        double overlap_m = std::max(
            0.0,
            std::min(seg_x_max, effective_half_w) - std::max(seg_x_min, -effective_half_w));

        bool enters_corridor = center_in_corridor || (overlap_m >= min_corridor_overlap_m_);
        if (!enters_corridor) {
            return SAFE;
        }

        // 近距离底边截断兜底：目标脚部/车轮已超出画面下沿，且横向进入近场保护范围，直接触发 STOP
        if (bottom_truncated) {
            return STOP;
        }

        double eval_y = (nearest_y_in_corridor < 1e8) ? nearest_y_in_corridor : nearest_y_all;
        if (eval_y < min_detect_dist_m_) {
            return SAFE;
        }
        if (eval_y <= stop_max_dist_m_) {
            return STOP;
        }
        if (eval_y <= caution_max_dist_m_) {
            return CAUTION;
        }
        if (eval_y <= warning_max_dist_m_) {
            return WARNING;
        }
        return SAFE;
    }

    // ---- 回退模式：改进版 2D 梯形底边接地判定（去掉左上/右上/中心点误触） ----
    bool checkBottomEdgeInPolygon(const cv::Rect& bbox, const std::vector<cv::Point>& polygon,
                                  int img_w, int img_h, std::vector<cv::Point>& sampled_pts) const {
        if (polygon.empty()) return false;
        const int y_bot = std::min(img_h - 1, bbox.y + bbox.height);
        const int trim = static_cast<int>(std::lround(bbox.width * bottom_edge_trim_ratio_));
        const int x0 = std::clamp(bbox.x + trim, 0, img_w - 1);
        const int x1 = std::clamp(bbox.x + bbox.width - trim, x0, img_w - 1);

        sampled_pts.clear();
        for (int i = 0; i < bottom_sample_points_; ++i) {
            int xs = (bottom_sample_points_ == 1)
                ? (x0 + x1) / 2
                : x0 + static_cast<int>(std::lround((x1 - x0) * (static_cast<double>(i) / (bottom_sample_points_ - 1))));
            cv::Point pt(xs, y_bot);
            sampled_pts.push_back(pt);
            if (cv::pointPolygonTest(polygon, pt, false) >= 0) {
                return true;
            }
        }
        return false;
    }

    // ---- 时序防抖状态机（迟滞滤波） ----
    WarningLevel updateDebouncedLevel(WarningLevel raw_level) {
        if (raw_level > debounced_level_) {
            clear_counter_ = 0;
            if (raw_level == pending_up_level_) {
                ++trigger_counter_;
            } else {
                pending_up_level_ = raw_level;
                trigger_counter_ = 1;
            }
            if (trigger_counter_ >= trigger_confirm_frames_) {
                debounced_level_ = raw_level;
                trigger_counter_ = 0;
            }
        } else if (raw_level < debounced_level_) {
            trigger_counter_ = 0;
            pending_up_level_ = debounced_level_;
            ++clear_counter_;
            if (clear_counter_ >= clear_confirm_frames_) {
                debounced_level_ = raw_level;
                clear_counter_ = 0;
            }
        } else {
            trigger_counter_ = 0;
            clear_counter_ = 0;
            pending_up_level_ = debounced_level_;
        }
        return debounced_level_;
    }

    // ---- 绘制右侧 BEV 泊车俯视图 ----
    cv::Mat renderBevPanel(const cv::Mat& raw_bgr, const std::vector<GroundDetectionVis>& vis_list) const {
        cv::Mat bev;
        cv::remap(raw_bgr, bev, bev_map1_, bev_map2_, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(25, 25, 25));

        const double cx_bev = bev_width_px_ * 0.5;
        const double cy_bev = static_cast<double>(bev_height_px_ - bev_bumper_margin_px_);
        auto g2bev = [this, cx_bev, cy_bev](double xm, double ym) -> cv::Point {
            return cv::Point(
                static_cast<int>(std::lround(cx_bev + xm * bev_px_per_m_)),
                static_cast<int>(std::lround(cy_bev - ym * bev_px_per_m_)));
        };

        // 遮蔽车尾保险杠底部区域
        int bumper_v = static_cast<int>(std::lround(cy_bev));
        if (bumper_v >= 0 && bumper_v < bev_height_px_) {
            bev(cv::Rect(0, bumper_v, bev_width_px_, bev_height_px_ - bumper_v)).setTo(cv::Scalar(28, 28, 28));
        }

        // 半透明填充物理预警矩形区
        cv::Mat overlay = bev.clone();
        auto fill_rect_zone = [&](double y0, double y1, const cv::Scalar& col) {
            std::vector<cv::Point> pts = {
                g2bev(-corridor_half_width_m_, y0),
                g2bev(-corridor_half_width_m_, y1),
                g2bev(+corridor_half_width_m_, y1),
                g2bev(+corridor_half_width_m_, y0)
            };
            cv::fillPoly(overlay, std::vector<std::vector<cv::Point>>{pts}, col);
        };
        fill_rect_zone(caution_max_dist_m_, warning_max_dist_m_, cv::Scalar(0, 255, 255));
        fill_rect_zone(stop_max_dist_m_, caution_max_dist_m_, cv::Scalar(0, 165, 255));
        fill_rect_zone(0.0, stop_max_dist_m_, cv::Scalar(0, 0, 255));
        cv::addWeighted(overlay, 0.22, bev, 0.78, 0.0, bev);

        // 1m 物理网格线
        int max_ym = static_cast<int>(std::ceil(cy_bev / bev_px_per_m_));
        int max_xm = static_cast<int>(std::ceil(cx_bev / bev_px_per_m_));
        for (int ym = 0; ym <= max_ym; ++ym) {
            cv::Point pl = g2bev(-max_xm, static_cast<double>(ym));
            cv::Point pr = g2bev(+max_xm, static_cast<double>(ym));
            cv::line(bev, pl, pr, cv::Scalar(85, 85, 85), 1, cv::LINE_AA);
            if (ym > 0) {
                cv::putText(bev, std::to_string(ym) + "m", cv::Point(6, pl.y - 4),
                            cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(200, 200, 200), 1, cv::LINE_AA);
            }
        }
        for (int xm = -max_xm; xm <= max_xm; ++xm) {
            cv::Scalar col = (xm == 0) ? cv::Scalar(130, 130, 130) : cv::Scalar(70, 70, 70);
            cv::line(bev, g2bev(xm, 0.0), g2bev(xm, max_ym), col, 1, cv::LINE_AA);
        }

        // 走廊边框线
        auto stroke_rect_zone = [&](double y0, double y1, const cv::Scalar& col) {
            std::vector<cv::Point> pts = {
                g2bev(-corridor_half_width_m_, y0),
                g2bev(-corridor_half_width_m_, y1),
                g2bev(+corridor_half_width_m_, y1),
                g2bev(+corridor_half_width_m_, y0)
            };
            cv::polylines(bev, pts, true, col, 2, cv::LINE_AA);
        };
        stroke_rect_zone(caution_max_dist_m_, warning_max_dist_m_, cv::Scalar(0, 255, 255));
        stroke_rect_zone(stop_max_dist_m_, caution_max_dist_m_, cv::Scalar(0, 165, 255));
        stroke_rect_zone(0.0, stop_max_dist_m_, cv::Scalar(0, 0, 255));

        // 绘制每个检测目标在 BEV 地面上的真实接地线段与落点
        for (const auto& vis : vis_list) {
            if (vis.filtered_out || !vis.has_ground || vis.ground_pts.empty()) continue;
            cv::Scalar col = levelToColor(vis.level);

            std::vector<cv::Point> seg_px;
            seg_px.reserve(vis.ground_pts.size());
            for (const auto& gp : vis.ground_pts) {
                seg_px.push_back(g2bev(gp.x, gp.y));
            }
            if (seg_px.size() >= 2) {
                cv::polylines(bev, seg_px, false, col, 4, cv::LINE_AA);
            }
            cv::Point center_px = g2bev(vis.center_x_m, vis.nearest_y_m);
            cv::circle(bev, center_px, 6, col, -1, cv::LINE_AA);
            cv::circle(bev, center_px, 7, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);

            std::ostringstream oss;
            oss << vis.class_name.substr(0, 3) << " " << std::fixed << std::setprecision(1) << vis.nearest_y_m << "m";
            cv::putText(bev, oss.str(), cv::Point(center_px.x + 8, center_px.y - 4),
                        cv::FONT_HERSHEY_SIMPLEX, 0.50, col, 2, cv::LINE_AA);
        }

        // 自车车尾轮廓
        cv::Point ego_tl = g2bev(-vehicle_width_m_ * 0.5, 0.0);
        cv::Point ego_br(g2bev(+vehicle_width_m_ * 0.5, 0.0).x, bev_height_px_ - 4);
        cv::rectangle(bev, ego_tl, ego_br, cv::Scalar(225, 225, 225), 2);
        std::ostringstream ego_oss;
        ego_oss << "EGO W=" << std::fixed << std::setprecision(2) << vehicle_width_m_ << "m";
        cv::putText(bev, ego_oss.str(), cv::Point(ego_tl.x + 6, std::min(bev_height_px_ - 12, ego_tl.y + 24)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(235, 235, 235), 1, cv::LINE_AA);

        cv::putText(bev, "BEV Parking View (Ground Plane)", cv::Point(10, 24),
                    cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
        return bev;
    }

    // ---- 输入监控回调（保持原有诊断能力） ----
    void onImageReceived(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        auto now = std::chrono::steady_clock::now();
        last_image_recv_time_ = now;
        ++image_msg_count_;

        if (!msg) return;
        last_image_stamp_ = rclcpp::Time(msg->header.stamp);
        if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0 &&
            shouldLogThrottled(last_zero_stamp_warn_time_, warn_interval_sec_)) {
            RCLCPP_WARN(this->get_logger(), "图像消息 header.stamp 为 0 (话题: [%s])！", getImageTopicName().c_str());
        }
        if (msg->data.empty() || msg->width == 0 || msg->height == 0) return;

        if (!has_received_image_) {
            has_received_image_ = true;
            if (has_received_objects_ && first_both_active_time_ == std::chrono::steady_clock::time_point{}) {
                first_both_active_time_ = now;
            }
            RCLCPP_INFO(this->get_logger(), "首次接收到图像输入: [%s], %ux%u, '%s'",
                        getImageTopicName().c_str(), msg->width, msg->height, msg->encoding.c_str());
        } else if (is_image_timed_out_) {
            is_image_timed_out_ = false;
            RCLCPP_INFO(this->get_logger(), "已恢复接收图像输入: [%s]", getImageTopicName().c_str());
        }
    }

    void onObjectsReceived(const tier4_perception_msgs::msg::DetectedObjectsWithFeature::ConstSharedPtr& msg) {
        auto now = std::chrono::steady_clock::now();
        last_objects_recv_time_ = now;
        ++objects_msg_count_;

        if (!msg) return;
        last_objects_stamp_ = rclcpp::Time(msg->header.stamp);
        if (!has_received_objects_) {
            has_received_objects_ = true;
            if (has_received_image_ && first_both_active_time_ == std::chrono::steady_clock::time_point{}) {
                first_both_active_time_ = now;
            }
            RCLCPP_INFO(this->get_logger(), "首次接收到检测目标输入: [%s], 数量: %zu",
                        getObjectsTopicName().c_str(), msg->feature_objects.size());
        } else if (is_objects_timed_out_) {
            is_objects_timed_out_ = false;
            RCLCPP_INFO(this->get_logger(), "已恢复接收检测目标输入: [%s]", getObjectsTopicName().c_str());
        }
    }

    void checkInputAndSyncStatus() {
        auto now = std::chrono::steady_clock::now();
        size_t img_pubs = sub_image_.getSubscriber() ? sub_image_.getSubscriber()->get_publisher_count() : 0;
        size_t obj_pubs = sub_objects_.getSubscriber() ? sub_objects_.getSubscriber()->get_publisher_count() : 0;

        bool image_missing = false;
        if (!has_received_image_) {
            double wait_sec = std::chrono::duration<double>(now - start_time_).count();
            if (wait_sec >= input_timeout_sec_) {
                image_missing = true;
                if (shouldLogThrottled(last_no_image_warn_time_, warn_interval_sec_)) {
                    RCLCPP_WARN(this->get_logger(), "尚未接收到图像输入 (%.1fs) 话题: [%s], pub=%zu",
                                wait_sec, getImageTopicName().c_str(), img_pubs);
                }
            }
        } else {
            double since_img = std::chrono::duration<double>(now - last_image_recv_time_).count();
            if (since_img >= input_timeout_sec_) {
                image_missing = true;
                is_image_timed_out_ = true;
                if (shouldLogThrottled(last_no_image_warn_time_, warn_interval_sec_)) {
                    RCLCPP_WARN(this->get_logger(), "已超过 %.1fs 未收到图像输入 话题: [%s], pub=%zu",
                                since_img, getImageTopicName().c_str(), img_pubs);
                }
            }
        }

        bool objects_missing = false;
        if (!has_received_objects_) {
            double wait_sec = std::chrono::duration<double>(now - start_time_).count();
            if (wait_sec >= input_timeout_sec_) {
                objects_missing = true;
                if (shouldLogThrottled(last_no_objects_warn_time_, warn_interval_sec_)) {
                    RCLCPP_WARN(this->get_logger(), "尚未接收到检测目标输入 (%.1fs) 话题: [%s], pub=%zu",
                                wait_sec, getObjectsTopicName().c_str(), obj_pubs);
                }
            }
        } else {
            double since_obj = std::chrono::duration<double>(now - last_objects_recv_time_).count();
            if (since_obj >= input_timeout_sec_) {
                objects_missing = true;
                is_objects_timed_out_ = true;
                if (shouldLogThrottled(last_no_objects_warn_time_, warn_interval_sec_)) {
                    RCLCPP_WARN(this->get_logger(), "已超过 %.1fs 未收到检测目标 话题: [%s], pub=%zu",
                                since_obj, getObjectsTopicName().c_str(), obj_pubs);
                }
            }
        }

        if (!image_missing && !objects_missing && has_received_image_ && has_received_objects_) {
            auto ref_time = has_synced_once_ ? last_sync_time_ : first_both_active_time_;
            if (ref_time != std::chrono::steady_clock::time_point{}) {
                double sync_wait = std::chrono::duration<double>(now - ref_time).count();
                if (sync_wait >= input_timeout_sec_) {
                    is_sync_timed_out_ = true;
                    if (shouldLogThrottled(last_sync_timeout_warn_time_, warn_interval_sec_)) {
                        double stamp_diff = std::abs((last_image_stamp_ - last_objects_stamp_).seconds());
                        RCLCPP_WARN(this->get_logger(),
                                    "两路均有输入但 %.1fs 未同步 (stamp_diff=%.3fs, img=%zu, obj=%zu, sync=%zu)",
                                    sync_wait, stamp_diff, image_msg_count_, objects_msg_count_, sync_count_);
                    }
                }
            }
        }
    }

    void loadPolygonZones() {
        auto parse_coords = [this](const std::string& param_name, std::vector<cv::Point>& zone) {
            zone.clear();
            auto coords = this->get_parameter(param_name).as_integer_array();
            if (coords.size() % 2 != 0 || coords.size() < 6) {
                RCLCPP_WARN(this->get_logger(), "参数 %s 长度非法 (%zu)，2D 兜底区域未生效。",
                            param_name.c_str(), coords.size());
                return;
            }
            for (size_t i = 0; i < coords.size(); i += 2) {
                zone.emplace_back(static_cast<int>(coords[i]), static_cast<int>(coords[i + 1]));
            }
        };
        parse_coords("stop_zone_coords", stop_zone_);
        parse_coords("caution_zone_coords", caution_zone_);
        parse_coords("warning_zone_coords", warning_zone_);
    }

    struct EncodingSpec {
        const char* name;
        int channels;
        int cv_type;
        int cvt_code;
    };

    bool imageMsgToBgrMat(const sensor_msgs::msg::Image& msg, cv::Mat& out_bgr, std::string& err_msg) {
        static const EncodingSpec kSpecs[] = {
            {sensor_msgs::image_encodings::BGR8, 3, CV_8UC3, -1},
            {sensor_msgs::image_encodings::TYPE_8UC3, 3, CV_8UC3, -1},
            {sensor_msgs::image_encodings::RGB8, 3, CV_8UC3, cv::COLOR_RGB2BGR},
            {sensor_msgs::image_encodings::BGRA8, 4, CV_8UC4, cv::COLOR_BGRA2BGR},
            {sensor_msgs::image_encodings::RGBA8, 4, CV_8UC4, cv::COLOR_RGBA2BGR},
            {sensor_msgs::image_encodings::MONO8, 1, CV_8UC1, cv::COLOR_GRAY2BGR},
            {sensor_msgs::image_encodings::TYPE_8UC1, 1, CV_8UC1, cv::COLOR_GRAY2BGR},
            {sensor_msgs::image_encodings::YUV422, 2, CV_8UC2, cv::COLOR_YUV2BGR_UYVY},
            {sensor_msgs::image_encodings::YUV422_YUY2, 2, CV_8UC2, cv::COLOR_YUV2BGR_YUY2},
        };

        const EncodingSpec* matched = nullptr;
        for (const auto& spec : kSpecs) {
            if (msg.encoding == spec.name) {
                matched = &spec;
                break;
            }
        }
        if (!matched) {
            err_msg = "不支持的图像编码格式: '" + msg.encoding + "'";
            return false;
        }

        const size_t min_step = static_cast<size_t>(msg.width) * static_cast<size_t>(matched->channels);
        if (msg.step < min_step) {
            err_msg = "图像 step 过小";
            return false;
        }
        const size_t required_bytes = static_cast<size_t>(msg.height) * static_cast<size_t>(msg.step);
        if (msg.data.size() < required_bytes) {
            err_msg = "图像数据长度不足";
            return false;
        }

        try {
            cv::Mat raw(
                static_cast<int>(msg.height),
                static_cast<int>(msg.width),
                matched->cv_type,
                const_cast<uint8_t*>(msg.data.data()),
                static_cast<size_t>(msg.step));
            if (matched->cvt_code < 0) {
                out_bgr = raw.clone();
            } else {
                cv::cvtColor(raw, out_bgr, matched->cvt_code);
            }
        } catch (const cv::Exception& e) {
            err_msg = e.what();
            return false;
        }
        return !out_bgr.empty();
    }

    sensor_msgs::msg::Image::SharedPtr bgrMatToImageMsg(const std_msgs::msg::Header& header, const cv::Mat& bgr_img) {
        cv::Mat contiguous = bgr_img.isContinuous() ? bgr_img : bgr_img.clone();
        auto out_msg = std::make_shared<sensor_msgs::msg::Image>();
        out_msg->header = header;
        out_msg->height = static_cast<uint32_t>(contiguous.rows);
        out_msg->width = static_cast<uint32_t>(contiguous.cols);
        out_msg->encoding = sensor_msgs::image_encodings::BGR8;
        out_msg->is_bigendian = false;
        out_msg->step = static_cast<uint32_t>(contiguous.cols * contiguous.channels());
        const size_t total_bytes = static_cast<size_t>(out_msg->step) * out_msg->height;
        out_msg->data.resize(total_bytes);
        if (total_bytes > 0) {
            std::memcpy(out_msg->data.data(), contiguous.data, total_bytes);
        }
        return out_msg;
    }

    // ---- 主同步回调 ----
    void syncCallback(const sensor_msgs::msg::Image::ConstSharedPtr& img_msg,
                      const tier4_perception_msgs::msg::DetectedObjectsWithFeature::ConstSharedPtr& obj_msg) {
        if (!img_msg || !obj_msg || img_msg->data.empty() || img_msg->width == 0 || img_msg->height == 0) {
            return;
        }

        cv::Mat raw_bgr;
        std::string convert_err;
        if (!imageMsgToBgrMat(*img_msg, raw_bgr, convert_err)) {
            if (shouldLogThrottled(last_invalid_msg_warn_time_, warn_interval_sec_)) {
                RCLCPP_ERROR(this->get_logger(), "图像格式转换失败 (encoding='%s'): %s",
                             img_msg->encoding.c_str(), convert_err.c_str());
            }
            return;
        }

        const int img_w = raw_bgr.cols;
        const int img_h = raw_bgr.rows;
        ensureBevRuntimeCache(img_w, img_h);

        last_sync_time_ = std::chrono::steady_clock::now();
        ++sync_count_;
        double stamp_diff_sec = std::abs((rclcpp::Time(img_msg->header.stamp) - rclcpp::Time(obj_msg->header.stamp)).seconds());
        if (!has_synced_once_) {
            has_synced_once_ = true;
            RCLCPP_INFO(this->get_logger(),
                        "首次完成时间同步！分辨率: %dx%d, 目标数: %zu, 时间戳差: %.3fs",
                        img_w, img_h, obj_msg->feature_objects.size(), stamp_diff_sec);
        } else if (is_sync_timed_out_) {
            is_sync_timed_out_ = false;
            RCLCPP_INFO(this->get_logger(), "时间同步已恢复正常！");
        }

        if (stamp_diff_sec > sync_diff_warn_sec_ &&
            shouldLogThrottled(last_sync_diff_warn_time_, warn_interval_sec_)) {
            RCLCPP_WARN(this->get_logger(), "图像与目标时间戳偏差较大: %.3fs (阈值: %.3fs)",
                        stamp_diff_sec, sync_diff_warn_sec_);
        }

        // ---- 1. 遍历检测目标：过滤 + BEV 地面坐标判定（或 2D 底边兜底） ----
        WarningLevel raw_highest_level = SAFE;
        std::vector<GroundDetectionVis> vis_list;
        vis_list.reserve(obj_msg->feature_objects.size());

        for (const auto& feature_obj : obj_msg->feature_objects) {
            const auto& obj = feature_obj.object;
            const auto& bbox_msg = feature_obj.feature.roi;

            GroundDetectionVis vis;
            vis.raw_box = cv::Rect(
                static_cast<int>(bbox_msg.x_offset),
                static_cast<int>(bbox_msg.y_offset),
                static_cast<int>(bbox_msg.width),
                static_cast<int>(bbox_msg.height));

            uint8_t current_label = 255;
            if (!obj.classification.empty()) {
                current_label = obj.classification[0].label;
            }
            vis.class_name = labelToName(current_label);
            vis.confidence = obj.existence_probability;

            // 类别白名单过滤（默认关闭，保留全类别）
            if (enable_class_filter_ && !allowed_labels_.empty() &&
                allowed_labels_.find(current_label) == allowed_labels_.end()) {
                vis.filtered_out = true;
                vis.filter_reason = "cls";
                vis_list.push_back(std::move(vis));
                continue;
            }

            // 置信度过滤
            if (vis.confidence < min_confidence_) {
                vis.filtered_out = true;
                vis.filter_reason = "conf";
                vis_list.push_back(std::move(vis));
                continue;
            }

            // 极小噪声框过滤
            if (vis.raw_box.width < min_box_width_px_ || vis.raw_box.height < min_box_height_px_) {
                vis.filtered_out = true;
                vis.filter_reason = "size";
                vis_list.push_back(std::move(vis));
                continue;
            }

            WarningLevel obj_level = SAFE;
            if (bev_ready_) {
                obj_level = evaluateBoxInBev(vis.raw_box, img_w, img_h, vis);
            } else {
                if (checkBottomEdgeInPolygon(vis.raw_box, stop_zone_, img_w, img_h, vis.raw_bottom_pts)) {
                    obj_level = STOP;
                } else if (checkBottomEdgeInPolygon(vis.raw_box, caution_zone_, img_w, img_h, vis.raw_bottom_pts)) {
                    obj_level = CAUTION;
                } else if (checkBottomEdgeInPolygon(vis.raw_box, warning_zone_, img_w, img_h, vis.raw_bottom_pts)) {
                    obj_level = WARNING;
                }
            }

            vis.level = obj_level;
            raw_highest_level = std::max(raw_highest_level, obj_level);
            vis_list.push_back(std::move(vis));
        }

        // ---- 2. 时序防抖并发布最终预警等级 ----
        WarningLevel final_level = updateDebouncedLevel(raw_highest_level);
        std_msgs::msg::UInt8 warning_msg;
        warning_msg.data = static_cast<uint8_t>(final_level);
        pub_warning_level_->publish(warning_msg);

        if (!has_last_warning_level_ || final_level != last_warning_level_) {
            RCLCPP_INFO(
                this->get_logger(),
                "倒车预警等级变更: %s -> %s (raw=%s, 目标数=%zu)",
                has_last_warning_level_ ? levelToString(last_warning_level_) : "INIT",
                levelToString(final_level),
                levelToString(raw_highest_level),
                obj_msg->feature_objects.size());
            has_last_warning_level_ = true;
            last_warning_level_ = final_level;
        }

        // ---- 3. 渲染并发布泊车双视角调试图 ----
        if (!publish_debug_image_) return;

        cv::Mat cam_vis = raw_bgr.clone();
        cv::Mat overlay = cam_vis.clone();
        const auto& draw_warn_poly = bev_ready_ ? proj_warning_poly_ : warning_zone_;
        const auto& draw_caut_poly = bev_ready_ ? proj_caution_poly_ : caution_zone_;
        const auto& draw_stop_poly = bev_ready_ ? proj_stop_poly_ : stop_zone_;

        if (!draw_warn_poly.empty()) cv::fillPoly(overlay, std::vector<std::vector<cv::Point>>{draw_warn_poly}, cv::Scalar(0, 255, 255));
        if (!draw_caut_poly.empty()) cv::fillPoly(overlay, std::vector<std::vector<cv::Point>>{draw_caut_poly}, cv::Scalar(0, 165, 255));
        if (!draw_stop_poly.empty()) cv::fillPoly(overlay, std::vector<std::vector<cv::Point>>{draw_stop_poly}, cv::Scalar(0, 0, 255));
        cv::addWeighted(overlay, 0.22, cam_vis, 0.78, 0.0, cam_vis);

        if (!draw_warn_poly.empty()) cv::polylines(cam_vis, draw_warn_poly, true, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
        if (!draw_caut_poly.empty()) cv::polylines(cam_vis, draw_caut_poly, true, cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
        if (!draw_stop_poly.empty()) cv::polylines(cam_vis, draw_stop_poly, true, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);

        // 绘制每 1m 贴地距离刻度线
        if (bev_ready_) {
            for (const auto& tick : proj_meter_ticks_) {
                cv::line(cam_vis, tick.p1, tick.p2, cv::Scalar(240, 240, 240), 1, cv::LINE_AA);
                cv::putText(cam_vis, std::to_string(tick.meter) + "m",
                            cv::Point(tick.p2.x + 8, tick.p2.y + 5),
                            cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
            }
        }

        // 在左图叠加检测框与底边接地采样点
        for (const auto& vis : vis_list) {
            if (vis.filtered_out) {
                cv::rectangle(cam_vis, vis.raw_box, cv::Scalar(140, 140, 140), 1);
                continue;
            }
            cv::Scalar box_color = levelToColor(vis.level);
            cv::rectangle(cam_vis, vis.raw_box, box_color, 2);

            // 高亮用于判定的底边有效接地段
            if (vis.raw_bottom_pts.size() >= 2) {
                cv::line(cam_vis, vis.raw_bottom_pts.front(), vis.raw_bottom_pts.back(), box_color, 4, cv::LINE_AA);
            }
            for (const auto& pt : vis.raw_bottom_pts) {
                cv::circle(cam_vis, pt, 4, cv::Scalar(255, 255, 255), -1, cv::LINE_AA);
            }

            std::ostringstream lbl;
            lbl << vis.class_name << " " << std::fixed << std::setprecision(2) << vis.confidence;
            if (vis.has_ground) {
                lbl << " | d=" << std::setprecision(1) << vis.nearest_y_m
                    << "m x=" << std::showpos << vis.center_x_m << "m" << std::noshowpos;
            }
            if (vis.level != SAFE) {
                lbl << " [" << levelToString(vis.level) << "]";
            }
            int text_y = std::max(28, vis.raw_box.y - 10);
            cv::putText(cam_vis, lbl.str(), cv::Point(vis.raw_box.x, text_y),
                        cv::FONT_HERSHEY_SIMPLEX, 0.65, box_color, 2, cv::LINE_AA);
        }

        // 顶部状态栏 HUD
        cv::Scalar status_color = levelToColor(final_level);
        std::ostringstream hud;
        hud << "STATUS: " << levelToString(final_level)
            << " (raw: " << levelToString(raw_highest_level) << ")"
            << (bev_ready_ ? " | BEV Mode" : " | 2D Fallback");
        cv::rectangle(cam_vis, cv::Point(20, 18), cv::Point(820, 74), cv::Scalar(0, 0, 0), -1);
        cv::putText(cam_vis, hud.str(), cv::Point(32, 56),
                    cv::FONT_HERSHEY_SIMPLEX, 0.9, status_color, 2, cv::LINE_AA);

        cv::Mat out_debug;
        if (bev_ready_ && show_bev_dual_view_) {
            cv::Mat bev_panel = renderBevPanel(raw_bgr, vis_list);
            double scale = static_cast<double>(bev_panel.rows) / static_cast<double>(cam_vis.rows);
            int left_w = std::max(1, static_cast<int>(std::lround(cam_vis.cols * scale)));
            cv::Mat left_resized;
            cv::resize(cam_vis, left_resized, cv::Size(left_w, bev_panel.rows), 0, 0, cv::INTER_AREA);
            cv::hconcat(left_resized, bev_panel, out_debug);
        } else {
            out_debug = cam_vis;
        }

        pub_debug_image_->publish(*bgrMatToImageMsg(img_msg->header, out_debug));
    }

    struct MeterTick {
        int meter;
        cv::Point p1;
        cv::Point p2;
    };

    // ROS2 通信组件
    message_filters::Subscriber<sensor_msgs::msg::Image> sub_image_;
    message_filters::Subscriber<tier4_perception_msgs::msg::DetectedObjectsWithFeature> sub_objects_;

    typedef message_filters::sync_policies::ApproximateTime<
        sensor_msgs::msg::Image,
        tier4_perception_msgs::msg::DetectedObjectsWithFeature
    > SyncPolicy;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr pub_warning_level_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_image_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    // 2D 兜底多边形
    std::vector<cv::Point> stop_zone_;
    std::vector<cv::Point> caution_zone_;
    std::vector<cv::Point> warning_zone_;

    // BEV 标定与运行时缓存
    bool bev_ready_{false};
    int calib_img_width_{1920};
    int calib_img_height_{1200};
    int bev_cache_w_{0};
    int bev_cache_h_{0};
    cv::Mat K_calib_, D_calib_, P_calib_, H_img2g_calib_, H_g2img_calib_;
    cv::Mat K_run_, P_run_, H_img2g_run_, H_g2img_run_;
    double ground_w_sign_{1.0};
    double camera_y_offset_m_{0.0};

    cv::Mat bev_map_x_, bev_map_y_, bev_map1_, bev_map2_;
    std::vector<cv::Point> proj_stop_poly_;
    std::vector<cv::Point> proj_caution_poly_;
    std::vector<cv::Point> proj_warning_poly_;
    std::vector<MeterTick> proj_meter_ticks_;

    // 物理走廊尺寸
    double vehicle_width_m_{1.45};
    double lateral_margin_m_{0.25};
    double corridor_half_width_m_{0.975};
    double stop_max_dist_m_{1.5};
    double caution_max_dist_m_{3.5};
    double warning_max_dist_m_{6.0};
    double min_detect_dist_m_{-0.2};
    double max_valid_ground_dist_m_{25.0};

    // 过滤与接地采样参数
    bool enable_class_filter_{false};
    std::set<uint8_t> allowed_labels_;
    double min_confidence_{0.40};
    int min_box_width_px_{20};
    int min_box_height_px_{25};
    double bottom_edge_trim_ratio_{0.15};
    double bottom_inner_trim_ratio_{0.0};
    int bottom_sample_points_{5};
    int bottom_truncation_margin_px_{30};
    double bottom_truncated_extra_margin_m_{0.25};
    double min_corridor_overlap_m_{0.05};

    // 时序防抖状态
    int trigger_confirm_frames_{2};
    int clear_confirm_frames_{5};
    WarningLevel debounced_level_{SAFE};
    WarningLevel pending_up_level_{SAFE};
    int trigger_counter_{0};
    int clear_counter_{0};

    // 调试可视化配置
    bool publish_debug_image_{true};
    bool show_bev_dual_view_{true};
    int bev_width_px_{520};
    int bev_height_px_{720};
    double bev_px_per_m_{80.0};
    int bev_bumper_margin_px_{64};

    // 监控与日志节流状态
    double input_timeout_sec_{3.0};
    double warn_interval_sec_{5.0};
    double sync_diff_warn_sec_{0.2};

    bool has_received_image_{false};
    bool has_received_objects_{false};
    bool has_synced_once_{false};
    bool is_image_timed_out_{false};
    bool is_objects_timed_out_{false};
    bool is_sync_timed_out_{false};

    bool has_last_warning_level_{false};
    WarningLevel last_warning_level_{SAFE};

    size_t image_msg_count_{0};
    size_t objects_msg_count_{0};
    size_t sync_count_{0};

    rclcpp::Time last_image_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_objects_stamp_{0, 0, RCL_ROS_TIME};

    std::chrono::steady_clock::time_point start_time_;
    std::chrono::steady_clock::time_point first_both_active_time_{};
    std::chrono::steady_clock::time_point last_image_recv_time_;
    std::chrono::steady_clock::time_point last_objects_recv_time_;
    std::chrono::steady_clock::time_point last_sync_time_;
    std::chrono::steady_clock::time_point last_no_image_warn_time_{};
    std::chrono::steady_clock::time_point last_no_objects_warn_time_{};
    std::chrono::steady_clock::time_point last_sync_timeout_warn_time_{};
    std::chrono::steady_clock::time_point last_sync_diff_warn_time_{};
    std::chrono::steady_clock::time_point last_invalid_msg_warn_time_{};
    std::chrono::steady_clock::time_point last_zero_stamp_warn_time_{};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RearPedestrianWarningNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
