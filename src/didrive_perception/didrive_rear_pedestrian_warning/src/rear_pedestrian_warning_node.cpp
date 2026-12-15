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
#include <vector>
#include <string>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

// 该版本为梯形区域版本，但是行人检测框与区域的相交判定方式由单点（脚底中心）判断改为四角+中心五点综合判断，提升了对大尺寸行人检测框的覆盖率和安全性
//“检测框 5 关键点触线判定法”（左上、右上、左下、右下、中心点）
class RearPedestrianWarningNode : public rclcpp::Node {
public:
    RearPedestrianWarningNode() : Node("rear_pedestrian_warning_node") {
        // 1. 初始化 ROS2 参数并设置默认值
        // 这里的默认值适用于宽 810、高 1080 的图像，采用“远窄近宽”的透视梯形
        // 坐标顺序：[左下, 左上, 右上, 右下] 的顺时针/逆时针闭合多边形
        this->declare_parameter<std::vector<long>>("stop_zone_coords", {50, 1080, 200, 900, 610, 900, 760, 1080});
        this->declare_parameter<std::vector<long>>("caution_zone_coords", {50, 1080, 280, 700, 530, 700, 760, 1080});
        this->declare_parameter<std::vector<long>>("warning_zone_coords", {50, 1080, 330, 550, 480, 550, 760, 1080});
        this->declare_parameter<double>("input_timeout_sec", 3.0);
        this->declare_parameter<double>("warn_interval_sec", 5.0);
        this->declare_parameter<double>("sync_diff_warn_sec", 0.2);
        this->declare_parameter<bool>("use_sensor_qos_for_image", true);

        input_timeout_sec_ = this->get_parameter("input_timeout_sec").as_double();
        warn_interval_sec_ = this->get_parameter("warn_interval_sec").as_double();
        sync_diff_warn_sec_ = this->get_parameter("sync_diff_warn_sec").as_double();
        bool use_sensor_qos_for_image = this->get_parameter("use_sensor_qos_for_image").as_bool();

        if (input_timeout_sec_ <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "input_timeout_sec=%.2f 无效，已重置为默认值 3.0 秒。", input_timeout_sec_);
            input_timeout_sec_ = 3.0;
        }
        if (warn_interval_sec_ <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "warn_interval_sec=%.2f 无效，已重置为默认值 5.0 秒。", warn_interval_sec_);
            warn_interval_sec_ = 5.0;
        }
        if (sync_diff_warn_sec_ <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "sync_diff_warn_sec=%.2f 无效，已重置为默认值 0.2 秒。", sync_diff_warn_sec_);
            sync_diff_warn_sec_ = 0.2;
        }

        // 解析并加载多边形区域
        loadPolygonZones();

        // 2. 初始化发布者
        pub_warning_level_ = this->create_publisher<std_msgs::msg::UInt8>("/control/rear_warning_level", 10);
        pub_debug_image_ = this->create_publisher<sensor_msgs::msg::Image>("/perception/rear_pedestrian_warning/debug_image", 10);

        // 3. 配置带有时间同步的订阅者（采用近似时间同步策略 ApproximateTime）
        rmw_qos_profile_t image_qos = use_sensor_qos_for_image ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
        sub_image_.subscribe(this, "/cam1/image_rect", image_qos);
        sub_objects_.subscribe(this, "/perception/object_recognition/detection/rois0", rmw_qos_profile_default);

        // 独立监听两路原始输入，便于区分“无图像”、“无目标”还是“同步失败”
        sub_image_.registerCallback(&RearPedestrianWarningNode::onImageReceived, this);
        sub_objects_.registerCallback(&RearPedestrianWarningNode::onObjectsReceived, this);

        sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(30), sub_image_, sub_objects_);
        sync_->registerCallback(std::bind(&RearPedestrianWarningNode::syncCallback, this, std::placeholders::_1, std::placeholders::_2));

        // 4. 启动输入与同步状态看门狗定时器（基于 steady_clock，不受 use_sim_time 影响）
        start_time_ = std::chrono::steady_clock::now();
        last_image_recv_time_ = start_time_;
        last_objects_recv_time_ = start_time_;
        last_sync_time_ = start_time_;
        watchdog_timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&RearPedestrianWarningNode::checkInputAndSyncStatus, this));

        RCLCPP_INFO(
            this->get_logger(),
            "【安全警报】倒车全框判定行人预警节点已启动！订阅图像: [%s] (QoS=%s), 订阅目标: [%s] (QoS=default), 发布预警: [%s], 发布调试图: [%s]",
            getImageTopicName().c_str(),
            use_sensor_qos_for_image ? "sensor_data(BestEffort)" : "default(Reliable)",
            getObjectsTopicName().c_str(),
            pub_warning_level_->get_topic_name(),
            pub_debug_image_->get_topic_name());
        RCLCPP_INFO(
            this->get_logger(),
            "区域多边形顶点数: stop=%zu, caution=%zu, warning=%zu; 超时阈值=%.1fs, 告警间隔=%.1fs, 同步偏差告警=%.2fs",
            stop_zone_.size(), caution_zone_.size(), warning_zone_.size(),
            input_timeout_sec_, warn_interval_sec_, sync_diff_warn_sec_);
    }

private:
    // 预警状态枚举定义
    enum WarningLevel { SAFE = 0, WARNING = 1, CAUTION = 2, STOP = 3 };

    static const char* levelToString(WarningLevel level) {
        switch (level) {
            case SAFE: return "SAFE";
            case WARNING: return "WARNING";
            case CAUTION: return "CAUTION";
            case STOP: return "STOP";
            default: return "UNKNOWN";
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

    void onImageReceived(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        auto now = std::chrono::steady_clock::now();
        last_image_recv_time_ = now;
        ++image_msg_count_;

        if (!msg) {
            if (shouldLogThrottled(last_invalid_msg_warn_time_, warn_interval_sec_)) {
                RCLCPP_WARN(this->get_logger(), "收到空图像指针，话题 [%s]。", getImageTopicName().c_str());
            }
            return;
        }

        last_image_stamp_ = rclcpp::Time(msg->header.stamp);
        if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0 &&
            shouldLogThrottled(last_zero_stamp_warn_time_, warn_interval_sec_)) {
            RCLCPP_WARN(
                this->get_logger(),
                "图像消息 header.stamp 为 0 (话题: [%s])，可能导致 ApproximateTime 时间同步异常！",
                getImageTopicName().c_str());
        }

        if (msg->data.empty() || msg->width == 0 || msg->height == 0) {
            if (shouldLogThrottled(last_invalid_msg_warn_time_, warn_interval_sec_)) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "收到无效图像消息 (width=%u, height=%u, data_size=%zu, 话题: [%s])。",
                    msg->width, msg->height, msg->data.size(), getImageTopicName().c_str());
            }
            return;
        }

        if (!has_received_image_) {
            has_received_image_ = true;
            if (has_received_objects_ && first_both_active_time_ == std::chrono::steady_clock::time_point{}) {
                first_both_active_time_ = now;
            }
            RCLCPP_INFO(
                this->get_logger(),
                "首次接收到图像输入: 话题 [%s], 分辨率 %ux%u, 编码 '%s'。",
                getImageTopicName().c_str(), msg->width, msg->height, msg->encoding.c_str());
        } else if (is_image_timed_out_) {
            is_image_timed_out_ = false;
            RCLCPP_INFO(this->get_logger(), "已恢复接收图像输入: 话题 [%s]。", getImageTopicName().c_str());
        }
    }

    void onObjectsReceived(const tier4_perception_msgs::msg::DetectedObjectsWithFeature::ConstSharedPtr& msg) {
        auto now = std::chrono::steady_clock::now();
        last_objects_recv_time_ = now;
        ++objects_msg_count_;

        if (!msg) {
            if (shouldLogThrottled(last_invalid_msg_warn_time_, warn_interval_sec_)) {
                RCLCPP_WARN(this->get_logger(), "收到空检测目标指针，话题 [%s]。", getObjectsTopicName().c_str());
            }
            return;
        }

        last_objects_stamp_ = rclcpp::Time(msg->header.stamp);
        if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0 &&
            shouldLogThrottled(last_zero_stamp_warn_time_, warn_interval_sec_)) {
            RCLCPP_WARN(
                this->get_logger(),
                "检测目标消息 header.stamp 为 0 (话题: [%s])，可能导致 ApproximateTime 时间同步异常！",
                getObjectsTopicName().c_str());
        }

        if (!has_received_objects_) {
            has_received_objects_ = true;
            if (has_received_image_ && first_both_active_time_ == std::chrono::steady_clock::time_point{}) {
                first_both_active_time_ = now;
            }
            RCLCPP_INFO(
                this->get_logger(),
                "首次接收到检测目标输入: 话题 [%s], 目标数量: %zu。",
                getObjectsTopicName().c_str(), msg->feature_objects.size());
        } else if (is_objects_timed_out_) {
            is_objects_timed_out_ = false;
            RCLCPP_INFO(this->get_logger(), "已恢复接收检测目标输入: 话题 [%s]。", getObjectsTopicName().c_str());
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
                    RCLCPP_WARN(
                        this->get_logger(),
                        "尚未接收到任何图像输入 (已等待 %.1f 秒)！话题: [%s], 发布者数量: %zu%s",
                        wait_sec, getImageTopicName().c_str(), img_pubs,
                        img_pubs > 0 ? "（存在发布者但未收到消息，请检查 QoS 是否匹配）" : "（请检查上游相机节点是否启动）");
                }
            }
        } else {
            double since_img = std::chrono::duration<double>(now - last_image_recv_time_).count();
            if (since_img >= input_timeout_sec_) {
                image_missing = true;
                is_image_timed_out_ = true;
                if (shouldLogThrottled(last_no_image_warn_time_, warn_interval_sec_)) {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "已超过 %.1f 秒未接收到图像输入 (超时阈值: %.1f 秒)！话题: [%s], 发布者数量: %zu",
                        since_img, input_timeout_sec_, getImageTopicName().c_str(), img_pubs);
                }
            }
        }

        bool objects_missing = false;
        if (!has_received_objects_) {
            double wait_sec = std::chrono::duration<double>(now - start_time_).count();
            if (wait_sec >= input_timeout_sec_) {
                objects_missing = true;
                if (shouldLogThrottled(last_no_objects_warn_time_, warn_interval_sec_)) {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "尚未接收到任何检测目标输入 (已等待 %.1f 秒)！话题: [%s], 发布者数量: %zu%s",
                        wait_sec, getObjectsTopicName().c_str(), obj_pubs,
                        obj_pubs > 0 ? "（存在发布者但未收到消息，请检查 QoS 是否匹配）" : "（请检查上游 YOLO 检测节点是否正常输出）");
                }
            }
        } else {
            double since_obj = std::chrono::duration<double>(now - last_objects_recv_time_).count();
            if (since_obj >= input_timeout_sec_) {
                objects_missing = true;
                is_objects_timed_out_ = true;
                if (shouldLogThrottled(last_no_objects_warn_time_, warn_interval_sec_)) {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "已超过 %.1f 秒未接收到检测目标输入 (超时阈值: %.1f 秒)！话题: [%s], 发布者数量: %zu",
                        since_obj, input_timeout_sec_, getObjectsTopicName().c_str(), obj_pubs);
                }
            }
        }

        // 两路输入都在正常到来，但 ApproximateTime 同步回调长期未触发（导致输出话题无数据）
        if (!image_missing && !objects_missing && has_received_image_ && has_received_objects_) {
            auto ref_time = has_synced_once_ ? last_sync_time_ : first_both_active_time_;
            if (ref_time != std::chrono::steady_clock::time_point{}) {
                double sync_wait = std::chrono::duration<double>(now - ref_time).count();
                if (sync_wait >= input_timeout_sec_) {
                    is_sync_timed_out_ = true;
                    if (shouldLogThrottled(last_sync_timeout_warn_time_, warn_interval_sec_)) {
                        double stamp_diff = std::abs((last_image_stamp_ - last_objects_stamp_).seconds());
                        RCLCPP_WARN(
                            this->get_logger(),
                            "图像与检测目标均有输入，但已超过 %.1f 秒未能完成时间同步 (输出话题暂无数据)！"
                            "最新 header.stamp 差: %.3f 秒 (累计收图=%zu, 收目标=%zu, 同步成功=%zu)。"
                            "请检查两路时钟源/时间戳是否一致或帧率是否差异过大。",
                            sync_wait, stamp_diff, image_msg_count_, objects_msg_count_, sync_count_);
                    }
                }
            }
        }
    }

    // 将一维 Param 数组解析为 OpenCV 的 cv::Point 数组
    void loadPolygonZones() {
        auto parse_coords = [this](const std::string& param_name, std::vector<cv::Point>& zone) {
            zone.clear();
            auto coords = this->get_parameter(param_name).as_integer_array();
            if (coords.size() % 2 != 0 || coords.size() < 6) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "参数 %s 长度非法 (%zu)，多边形至少需要 3 个顶点(6个数值)且为偶数，区域未生效！",
                    param_name.c_str(), coords.size());
                return;
            }
            for (size_t i = 0; i < coords.size(); i += 2) {
                zone.push_back(cv::Point(static_cast<int>(coords[i]), static_cast<int>(coords[i+1])));
            }
        };
        parse_coords("stop_zone_coords", stop_zone_);
        parse_coords("caution_zone_coords", caution_zone_);
        parse_coords("warning_zone_coords", warning_zone_);
    }

    // 【核心辅助函数】：利用 5 个关键点严苛判定检测框（矩形）与安全多边形是否相交
    bool checkBoxInPolygon(const cv::Rect& bbox, const std::vector<cv::Point>& polygon) {
        if (polygon.empty()) return false;

        std::vector<cv::Point> test_points;
        test_points.push_back(cv::Point(bbox.x, bbox.y));                                 // 1. 左上角点
        test_points.push_back(cv::Point(bbox.x + bbox.width, bbox.y));                    // 2. 右上角点
        test_points.push_back(cv::Point(bbox.x, bbox.y + bbox.height));                   // 3. 左下角点
        test_points.push_back(cv::Point(bbox.x + bbox.width, bbox.y + bbox.height));           // 4. 右下角点
        test_points.push_back(cv::Point(bbox.x + bbox.width / 2, bbox.y + bbox.height / 2));   // 5. 几何中心点

        // 只要 5 个关键点中任意一个点落在多边形内部或边缘（pointPolygonTest 返回值 >= 0），即触发警报
        for (const auto& pt : test_points) {
            if (cv::pointPolygonTest(polygon, pt, false) >= 0) {
                return true; 
            }
        }
        return false;
    }

    struct EncodingSpec {
        const char* name;
        int channels;
        int cv_type;
        int cvt_code; // -1 means already BGR8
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
            err_msg = "图像 step 过小 (step=" + std::to_string(msg.step) + ", expected>=" + std::to_string(min_step) + ")";
            return false;
        }

        const size_t required_bytes = static_cast<size_t>(msg.height) * static_cast<size_t>(msg.step);
        if (msg.data.size() < required_bytes) {
            err_msg = "图像数据长度不足 (data_size=" + std::to_string(msg.data.size()) + ", required=" + std::to_string(required_bytes) + ")";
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

    // 时间同步回调函数
    void syncCallback(const sensor_msgs::msg::Image::ConstSharedPtr& img_msg,
                      const tier4_perception_msgs::msg::DetectedObjectsWithFeature::ConstSharedPtr& obj_msg) {
        if (!img_msg || img_msg->data.empty() || img_msg->width == 0 || img_msg->height == 0) {
            if (shouldLogThrottled(last_invalid_msg_warn_time_, warn_interval_sec_)) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "同步回调收到无效或空图像消息 (width=%u, height=%u, data_size=%zu)，已跳过！",
                    img_msg ? img_msg->width : 0U, img_msg ? img_msg->height : 0U, img_msg ? img_msg->data.size() : 0U);
            }
            return;
        }
        if (!obj_msg) {
            if (shouldLogThrottled(last_invalid_msg_warn_time_, warn_interval_sec_)) {
                RCLCPP_WARN(this->get_logger(), "同步回调收到空目标消息，已跳过！");
            }
            return;
        }

        // 将 ROS 图像消息转换为 OpenCV 矩阵，并显式指定图像格式为 BGR8
        cv::Mat debug_img;
        std::string convert_err;
        if (!imageMsgToBgrMat(*img_msg, debug_img, convert_err)) {
            if (shouldLogThrottled(last_invalid_msg_warn_time_, warn_interval_sec_)) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "图像格式转换失败 (encoding='%s'): %s",
                    img_msg->encoding.c_str(), convert_err.c_str());
            }
            return;
        }

        last_sync_time_ = std::chrono::steady_clock::now();
        ++sync_count_;
        double stamp_diff_sec = std::abs((rclcpp::Time(img_msg->header.stamp) - rclcpp::Time(obj_msg->header.stamp)).seconds());
        if (!has_synced_once_) {
            has_synced_once_ = true;
            RCLCPP_INFO(
                this->get_logger(),
                "首次完成图像与检测目标时间同步并开始输出！分辨率: %dx%d, 当前目标数: %zu, 时间戳差: %.3f 秒。",
                debug_img.cols, debug_img.rows, obj_msg->feature_objects.size(), stamp_diff_sec);
        } else if (is_sync_timed_out_) {
            is_sync_timed_out_ = false;
            RCLCPP_INFO(
                this->get_logger(),
                "时间同步已恢复正常输出！时间戳差: %.3f 秒, 当前目标数: %zu。",
                stamp_diff_sec, obj_msg->feature_objects.size());
        }

        if (stamp_diff_sec > sync_diff_warn_sec_ &&
            shouldLogThrottled(last_sync_diff_warn_time_, warn_interval_sec_)) {
            RCLCPP_WARN(
                this->get_logger(),
                "图像与检测目标时间戳偏差较大: %.3f 秒 (告警阈值: %.3f 秒)，请检查上游感知延迟或帧率匹配。",
                stamp_diff_sec, sync_diff_warn_sec_);
        }

        WarningLevel highest_level = SAFE;

        // --- 第一步：半透明叠加渲染三个透视梯形区域 ---
        cv::Mat overlay = debug_img.clone();
        std::vector<std::vector<cv::Point>> fill_pts;
        
        if (!warning_zone_.empty()) { fill_pts = {warning_zone_}; cv::fillPoly(overlay, fill_pts, cv::Scalar(0, 255, 255)); }   // 黄色预警区
        if (!caution_zone_.empty()) { fill_pts = {caution_zone_}; cv::fillPoly(overlay, fill_pts, cv::Scalar(0, 165, 255)); }   // 橙色减速区
        if (!stop_zone_.empty())    { fill_pts = {stop_zone_};    cv::fillPoly(overlay, fill_pts, cv::Scalar(0, 0, 255)); }     // 红色绝对停车区
        
        // 图层融合（不遮挡画面背景物）
        float alpha = 0.25;
        cv::addWeighted(overlay, alpha, debug_img, 1.0 - alpha, 0, debug_img);

        // 绘制高亮多边形边界轮廓线
        if (!warning_zone_.empty()) cv::polylines(debug_img, warning_zone_, true, cv::Scalar(0, 255, 255), 2);
        if (!caution_zone_.empty()) cv::polylines(debug_img, caution_zone_, true, cv::Scalar(0, 165, 255), 2);
        if (!stop_zone_.empty())    cv::polylines(debug_img, stop_zone_, true, cv::Scalar(0, 0, 255), 2);

        // --- 第二步：遍历并过滤 Autoware 检测到的 2D 目标 ---
        // for (const auto& feature_obj : obj_msg->feature_objects) {
        //     const auto& obj = feature_obj.object;
            
        //     // 过滤行人标签 (PEDESTRIAN)
        //     if (obj.classification.empty() || 
        //         obj.classification[0].label != autoware_perception_msgs::msg::ObjectClassification::PEDESTRIAN) {
        //         continue;
        //     }

        //     // 获取图像中的 2D Bounding Box 并转化为 OpenCV 矩形类
        //     const auto& bbox_msg = feature_obj.feature.roi;
        //     cv::Rect pedestrian_box(bbox_msg.x_offset, bbox_msg.y_offset, bbox_msg.width, bbox_msg.height);

        //     // 核心级改进：利用多点包络相交检测替代原有的“脚底中心单点”检测
        //     WarningLevel current_obj_level = SAFE;
        //     if (checkBoxInPolygon(pedestrian_box, stop_zone_)) {
        //         current_obj_level = STOP;
        //     } else if (checkBoxInPolygon(pedestrian_box, caution_zone_)) {
        //         current_obj_level = CAUTION;
        //     } else if (checkBoxInPolygon(pedestrian_box, warning_zone_)) {
        //         current_obj_level = WARNING;
        //     }

        //     // 维持全域的最高预警等级
        //     highest_level = std::max(highest_level, current_obj_level);

        //     // --- 第三步：针对不同等级为当前行人绘制彩色检测框与状态说明 ---
        //     cv::Scalar box_color = cv::Scalar(0, 255, 0); // 默认安全（绿色）
        //     std::string label_text = "Pedestrian";
            
        //     if (current_obj_level == WARNING)      { box_color = cv::Scalar(0, 255, 255); label_text = "WARN!"; }
        //     else if (current_obj_level == CAUTION)  { box_color = cv::Scalar(0, 165, 255); label_text = "CAUTION!"; }
        //     else if (current_obj_level == STOP)     { box_color = cv::Scalar(0, 0, 255);   label_text = "!!!STOP!!!"; }

        //     // 绘制行人矩形框以及标签文本
        //     cv::rectangle(debug_img, pedestrian_box, box_color, 2);
        //     cv::putText(debug_img, label_text, cv::Point(pedestrian_box.x, pedestrian_box.y - 10), 
        //                 cv::FONT_HERSHEY_SIMPLEX, 0.5, box_color, 2);
        // }
        // --- 第二步：遍历 Autoware 检测到的 2D 目标（不再仅限行人，面向全目标检测） ---
        for (const auto& feature_obj : obj_msg->feature_objects) {
            const auto& obj = feature_obj.object;
            
            // 【修改点 1】：安全防空指针检查。若没有分类数据，显式设为 UNKNOWN（避免默认展示为 Pedestrian）
            uint8_t current_label = 255; // 255 表示 UNKNOWN / 未知类别
            if (!obj.classification.empty()) {
                current_label = obj.classification[0].label;
            }

            // 获取图像中的 2D Bounding Box 并转化为 OpenCV 矩形类
            const auto& bbox_msg = feature_obj.feature.roi;
            cv::Rect object_box(bbox_msg.x_offset, bbox_msg.y_offset, bbox_msg.width, bbox_msg.height);

            // 核心级改进：利用多点包络相交检测判定当前物体处于哪一个警报区域
            WarningLevel current_obj_level = SAFE;
            if (checkBoxInPolygon(object_box, stop_zone_)) {
                current_obj_level = STOP;
            } else if (checkBoxInPolygon(object_box, caution_zone_)) {
                current_obj_level = CAUTION;
            } else if (checkBoxInPolygon(object_box, warning_zone_)) {
                current_obj_level = WARNING;
            }

            // 维持全域的最高预警等级
            highest_level = std::max(highest_level, current_obj_level);

            // --- 第三步：动态转换标签名称，针对不同等级绘制彩色检测框 ---
            cv::Scalar box_color = cv::Scalar(0, 255, 0); // 默认安全（绿色）
            
            // 【修改点 2】：根据 YOLO26 转换出的标准 Autoware 类别数字，映射为可视化文字
            std::string class_name = "Unknown";
            switch (current_label) {
                case 0: class_name = "Pedestrian"; break; // PEDESTRIAN
                case 1: class_name = "Bicycle";    break; // BICYCLE
                case 2: class_name = "Car";        break; // CAR
                case 3: class_name = "Truck";      break; // TRUCK
                case 5: class_name = "Bus";        break; // BUS
                case 255: class_name = "Unknown";  break; // unknown / unsupported label
                default: class_name = "Obstacle";  break;
            }

            // 根据危险程度追加状态文字，并改变边框颜色
            std::string label_text = class_name;
            if (current_obj_level == WARNING)      { box_color = cv::Scalar(0, 255, 255); label_text += " [WARN]"; }
            else if (current_obj_level == CAUTION)  { box_color = cv::Scalar(0, 165, 255); label_text += " [CAUTION]"; }
            else if (current_obj_level == STOP)     { box_color = cv::Scalar(0, 0, 255);   label_text += " [!!!STOP!!!]"; }

            // 绘制物体矩形框以及状态文本
            cv::rectangle(debug_img, object_box, box_color, 2);
            cv::putText(debug_img, label_text, cv::Point(object_box.x, object_box.y - 10), 
                        cv::FONT_HERSHEY_SIMPLEX, 0.8, box_color, 2);
        }

        // --- 第四步：对外发布全局警告数据与 Debug 图像 ---
        std_msgs::msg::UInt8 warning_msg;
        warning_msg.data = highest_level;
        pub_warning_level_->publish(warning_msg);

        if (!has_last_warning_level_) {
            has_last_warning_level_ = true;
            last_warning_level_ = highest_level;
            RCLCPP_DEBUG(
                this->get_logger(),
                "初始倒车预警等级: %s (level=%d, 当前检测目标数: %zu)。",
                levelToString(highest_level), static_cast<int>(highest_level), obj_msg->feature_objects.size());
        } else if (highest_level != last_warning_level_) {
            RCLCPP_DEBUG(
                this->get_logger(),
                "倒车预警等级变更: %s -> %s (level=%d, 当前检测目标数: %zu)。",
                levelToString(last_warning_level_), levelToString(highest_level),
                static_cast<int>(highest_level), obj_msg->feature_objects.size());
            last_warning_level_ = highest_level;
        }

        // 画面左上角渲染系统的全局总控状态
        std::string status_text = "System Status: SAFE";
        cv::Scalar status_color = cv::Scalar(0, 255, 0);
        if (highest_level == WARNING)      { status_text = "STATUS: WARNING"; status_color = cv::Scalar(0, 255, 255); }
        else if (highest_level == CAUTION)  { status_text = "STATUS: CAUTION"; status_color = cv::Scalar(0, 165, 255); }
        else if (highest_level == STOP)     { status_text = "STATUS: EMERGENCY STOP"; status_color = cv::Scalar(0, 0, 255); }
        
        cv::putText(debug_img, status_text, cv::Point(30, 60), cv::FONT_HERSHEY_SIMPLEX, 0.9, status_color, 3);

        // 将渲染好的图片通过自定义 Debug 话题发送出去，方便在 Rviz 中监测
        pub_debug_image_->publish(*bgrMatToImageMsg(img_msg->header, debug_img));
    }

    // 基础底层会话管理组件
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

    // 多边形顶点数组
    std::vector<cv::Point> stop_zone_;
    std::vector<cv::Point> caution_zone_;
    std::vector<cv::Point> warning_zone_;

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