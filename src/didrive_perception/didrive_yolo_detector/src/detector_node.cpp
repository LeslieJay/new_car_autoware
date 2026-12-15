#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <autoware_perception_msgs/msg/object_classification.hpp>

// 引入 Tier4 感知特有消息头文件和图像传输库
#include <tier4_perception_msgs/msg/detected_objects_with_feature.hpp>
#include <image_transport/image_transport.hpp>

#include <opencv2/opencv.hpp>
#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <fstream>
#include <iostream>
#include <memory>
#include <vector>
#include <string>
#include <algorithm>
#include <chrono>
#include <cstring>

// TensorRT 日志接收器
class Logger : public nvinfer1::ILogger {
    void log(Severity severity, const char* msg) noexcept override {
        if (severity <= Severity::kERROR) {
            RCLCPP_ERROR(rclcpp::get_logger("yolo26_tensorrt"), "%s", msg);
        } else if (severity <= Severity::kWARNING) {
            RCLCPP_WARN(rclcpp::get_logger("yolo26_tensorrt"), "%s", msg);
        }
    }
} gLogger;

struct YOLO26Result {
    int class_id;
    float confidence;
    cv::Rect2f box;
};

class YOLO26DetectorNode : public rclcpp::Node {
public:
    YOLO26DetectorNode() : Node("yolo26_detector_node") {
        // ---- 1. 参数声明与读取 ----
        this->declare_parameter<std::string>("model_path", "yolo26n.engine");
        this->declare_parameter<std::string>("input_topic", "~/in/image"); // 【对齐 YoloX 节点】推荐使用相对路径
        this->declare_parameter<double>("score_threshold", 0.25);
        this->declare_parameter<double>("image_timeout_sec", 3.0);
        this->declare_parameter<double>("warn_interval_sec", 5.0);

        model_path_ = this->get_parameter("model_path").as_string();
        std::string input_topic = this->get_parameter("input_topic").as_string();
        score_threshold_ = this->get_parameter("score_threshold").as_double();
        image_timeout_sec_ = this->get_parameter("image_timeout_sec").as_double();
        warn_interval_sec_ = this->get_parameter("warn_interval_sec").as_double();

        if (score_threshold_ < 0.0 || score_threshold_ > 1.0) {
            RCLCPP_WARN(this->get_logger(), "score_threshold=%.3f 超出常见范围 [0.0, 1.0]，请确认参数配置是否正确。", score_threshold_);
        }
        if (image_timeout_sec_ <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "image_timeout_sec=%.2f 无效，已重置为默认值 3.0 秒。", image_timeout_sec_);
            image_timeout_sec_ = 3.0;
        }
        if (warn_interval_sec_ <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "warn_interval_sec=%.2f 无效，已重置为默认值 5.0 秒。", warn_interval_sec_);
            warn_interval_sec_ = 5.0;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "加载参数: model_path='%s', input_topic='%s', score_threshold=%.2f, image_timeout_sec=%.1f, warn_interval_sec=%.1f",
            model_path_.c_str(), input_topic.c_str(), score_threshold_, image_timeout_sec_, warn_interval_sec_);

        // ---- 2. 初始化 TensorRT 引擎 ----
        if (!initTensorRT()) {
            RCLCPP_ERROR(this->get_logger(), "TensorRT Engine 初始化失败，节点无法执行目标检测！");
            return;
        }

        // ---- 3. ROS2 订阅与发布 ----
        // 【对齐 YoloX 节点】YoloX 使用的是 rmw_qos_profile_sensor_data (Best Effort)
        image_sub_ = image_transport::create_subscription(
            this, input_topic, std::bind(&YOLO26DetectorNode::imageCallback, this, std::placeholders::_1), 
            "raw", rmw_qos_profile_sensor_data);
        subscribed_topic_ = image_sub_.getTopic();

        // 【对齐 YoloX 节点】核心修改 1：将 objects_pub_ 的类型和话题名完全对齐 YoloX
        objects_pub_ = this->create_publisher<tier4_perception_msgs::msg::DetectedObjectsWithFeature>(
            "~/out/objects", 1);

        // 【对齐 YoloX 节点】核心修改 2：将 image_pub_ 的话题名对齐为 ~/out/image
        image_pub_ = image_transport::create_publisher(this, "~/out/image");

        // ---- 4. 图像输入超时检测定时器（使用 steady_clock，不受 use_sim_time 影响） ----
        start_time_ = std::chrono::steady_clock::now();
        last_image_time_ = start_time_;
        watchdog_timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&YOLO26DetectorNode::checkImageTimeout, this));

        RCLCPP_INFO(
            this->get_logger(),
            "YOLO26 节点启动完成。订阅图像话题: [%s], 发布目标话题: [%s], 发布调试图像话题: [%s]",
            subscribed_topic_.c_str(), objects_pub_->get_topic_name(), image_pub_.getTopic().c_str());
    }

    ~YOLO26DetectorNode() {
        if (device_buffers_[0]) cudaFree(device_buffers_[0]);
        if (device_buffers_[1]) cudaFree(device_buffers_[1]);
    }

private:
    bool shouldLogThrottled(std::chrono::steady_clock::time_point& last_log_time, double interval_sec) {
        auto now = std::chrono::steady_clock::now();
        if (last_log_time == std::chrono::steady_clock::time_point{} ||
            std::chrono::duration<double>(now - last_log_time).count() >= interval_sec) {
            last_log_time = now;
            return true;
        }
        return false;
    }

    void checkImageTimeout() {
        auto now = std::chrono::steady_clock::now();
        size_t num_publishers = image_sub_.getNumPublishers();

        if (!has_received_image_) {
            double wait_sec = std::chrono::duration<double>(now - start_time_).count();
            if (wait_sec >= image_timeout_sec_ && shouldLogThrottled(last_no_image_warn_time_, warn_interval_sec_)) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "尚未接收到任何图像输入 (已等待 %.1f 秒)！请检查话题 [%s] 是否有相机或节点发布 (当前发布者数量: %zu)。",
                    wait_sec, subscribed_topic_.c_str(), num_publishers);
            }
            return;
        }

        double since_last_sec = std::chrono::duration<double>(now - last_image_time_).count();
        if (since_last_sec >= image_timeout_sec_) {
            is_image_timed_out_ = true;
            if (shouldLogThrottled(last_no_image_warn_time_, warn_interval_sec_)) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "已超过 %.1f 秒未接收到图像输入 (超时阈值: %.1f 秒)！请检查话题 [%s] 图像流是否中断 (当前发布者数量: %zu)。",
                    since_last_sec, image_timeout_sec_, subscribed_topic_.c_str(), num_publishers);
            }
        }
    }

    bool initTensorRT() {
        std::ifstream file(model_path_, std::ios::binary);
        if (!file.good()) {
            RCLCPP_ERROR(this->get_logger(), "无法打开 TensorRT 模型文件: '%s'", model_path_.c_str());
            return false;
        }
        file.seekg(0, std::ios::end);
        std::streamoff file_size = file.tellg();
        if (file_size <= 0) {
            RCLCPP_ERROR(this->get_logger(), "TensorRT 模型文件为空或读取失败: '%s'", model_path_.c_str());
            return false;
        }
        size_t size = static_cast<size_t>(file_size);
        file.seekg(0, std::ios::beg);
        std::vector<char> engine_data(size);
        file.read(engine_data.data(), size);
        file.close();

        runtime_ = std::unique_ptr<nvinfer1::IRuntime>(nvinfer1::createInferRuntime(gLogger));
        if (!runtime_) {
            RCLCPP_ERROR(this->get_logger(), "创建 TensorRT IRuntime 失败！");
            return false;
        }
        engine_ = std::shared_ptr<nvinfer1::ICudaEngine>(
            runtime_->deserializeCudaEngine(engine_data.data(), size),
            std::default_delete<nvinfer1::ICudaEngine>()
        );
        if (!engine_) {
            RCLCPP_ERROR(this->get_logger(), "反序列化 TensorRT Engine 失败: '%s'", model_path_.c_str());
            return false;
        }
        context_ = std::unique_ptr<nvinfer1::IExecutionContext>(engine_->createExecutionContext());
        if (!context_) {
            RCLCPP_ERROR(this->get_logger(), "创建 TensorRT ExecutionContext 失败！");
            return false;
        }

        cudaError_t err0 = cudaMalloc(&device_buffers_[0], 1 * 3 * 640 * 640 * sizeof(float));
        cudaError_t err1 = cudaMalloc(&device_buffers_[1], 1 * 300 * 6 * sizeof(float));
        if (err0 != cudaSuccess || err1 != cudaSuccess) {
            RCLCPP_ERROR(
                this->get_logger(),
                "CUDA 显存分配失败: input='%s', output='%s'",
                cudaGetErrorString(err0), cudaGetErrorString(err1));
            return false;
        }
        output_host_buffer_.resize(1 * 300 * 6);
        RCLCPP_INFO(this->get_logger(), "TensorRT 引擎初始化成功: '%s' (大小: %.2f MB)", model_path_.c_str(), size / (1024.0 * 1024.0));
        return true;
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

    cv::Mat preprocessLetterbox(const cv::Mat& src, cv::Size target_size, float& scale, int& dw, int& dh) {
        int w = src.cols;
        int h = src.rows;
        scale = std::min((float)target_size.width / w, (float)target_size.height / h);
        int new_w = std::round(w * scale);
        int new_h = std::round(h * scale);
        dw = (target_size.width - new_w) / 2;
        dh = (target_size.height - new_h) / 2;
        cv::Mat resized_img;
        if (w != new_w || h != new_h) cv::resize(src, resized_img, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);
        else resized_img = src;
        cv::Mat dst;
        cv::copyMakeBorder(resized_img, dst, dh, target_size.height - new_h - dh, dw, target_size.width - new_w - dw, cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));
        return dst;
    }

    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
        if (!msg || msg->data.empty() || msg->width == 0 || msg->height == 0) {
            if (shouldLogThrottled(last_invalid_image_warn_time_, warn_interval_sec_)) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "收到空或无效的图像消息 (width=%u, height=%u, data_size=%zu)，已跳过！",
                    msg ? msg->width : 0U, msg ? msg->height : 0U, msg ? msg->data.size() : 0U);
            }
            return;
        }

        cv::Mat frame;
        std::string convert_err;
        if (!imageMsgToBgrMat(*msg, frame, convert_err)) {
            if (shouldLogThrottled(last_invalid_image_warn_time_, warn_interval_sec_)) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "图像格式转换失败 (encoding='%s'): %s",
                    msg->encoding.c_str(), convert_err.c_str());
            }
            return;
        }

        last_image_time_ = std::chrono::steady_clock::now();
        if (!has_received_image_) {
            has_received_image_ = true;
            RCLCPP_INFO(
                this->get_logger(),
                "首次接收到图像输入: 话题 [%s], 分辨率 %dx%d, 编码 '%s'。",
                subscribed_topic_.c_str(), frame.cols, frame.rows, msg->encoding.c_str());
        } else if (is_image_timed_out_) {
            is_image_timed_out_ = false;
            RCLCPP_INFO(
                this->get_logger(),
                "已恢复接收图像输入: 话题 [%s], 分辨率 %dx%d。",
                subscribed_topic_.c_str(), frame.cols, frame.rows);
        }

        float scale; int dw, dh;
        cv::Mat letterbox_img = preprocessLetterbox(frame, cv::Size(640, 640), scale, dw, dh);
        cv::Mat blob;
        cv::dnn::blobFromImage(letterbox_img, blob, 1.0 / 255.0, cv::Size(640, 640), cv::Scalar(), true, false);

        cudaError_t h2d_err = cudaMemcpy(device_buffers_[0], blob.ptr<float>(), 1 * 3 * 640 * 640 * sizeof(float), cudaMemcpyHostToDevice);
        if (h2d_err != cudaSuccess) {
            if (shouldLogThrottled(last_infer_err_time_, warn_interval_sec_)) {
                RCLCPP_ERROR(this->get_logger(), "CUDA 拷贝输入数据到显存失败: %s", cudaGetErrorString(h2d_err));
            }
            return;
        }
        
        // ====== 【核心修复：针对动态 Engine 显式设置当前输入的 Shape】 ======
        nvinfer1::Dims input_dims;
        input_dims.nbDims = 4;
        input_dims.d[0] = 1;   // 当前实际推理的 Batch Size 为 1
        input_dims.d[1] = 3;   // Channels
        input_dims.d[2] = 640; // Height
        input_dims.d[3] = 640; // Width
        
        if (!context_->setInputShape("images", input_dims)) {
            if (shouldLogThrottled(last_infer_err_time_, warn_interval_sec_)) {
                RCLCPP_ERROR(this->get_logger(), "无法为 TensorRT 设置输入 Shape！");
            }
            return;
        }
        // ==================================================================
        context_->setInputTensorAddress("images", device_buffers_[0]);
        context_->setOutputTensorAddress("output0", device_buffers_[1]);
        if (!context_->enqueueV3(0)) {
            if (shouldLogThrottled(last_infer_err_time_, warn_interval_sec_)) {
                RCLCPP_ERROR(this->get_logger(), "TensorRT 推理执行 (enqueueV3) 失败！");
            }
            return;
        }
        cudaError_t d2h_err = cudaMemcpy(output_host_buffer_.data(), device_buffers_[1], 1 * 300 * 6 * sizeof(float), cudaMemcpyDeviceToHost);
        if (d2h_err != cudaSuccess) {
            if (shouldLogThrottled(last_infer_err_time_, warn_interval_sec_)) {
                RCLCPP_ERROR(this->get_logger(), "CUDA 拷贝输出数据到主机内存失败: %s", cudaGetErrorString(d2h_err));
            }
            return;
        }

        std::vector<YOLO26Result> detections;
        for (int i = 0; i < 300; ++i) {
            int index = i * 6;
            float score = output_host_buffer_[index + 4];
            if (score < score_threshold_) continue;

            float x_min = output_host_buffer_[index + 0];
            float y_min = output_host_buffer_[index + 1];
            float x_max = output_host_buffer_[index + 2];
            float y_max = output_host_buffer_[index + 3];
            int class_id = static_cast<int>(output_host_buffer_[index + 5]);

            if (x_max <= 1.01f && y_max <= 1.01f) {
                x_min *= 640.0f; y_min *= 640.0f; x_max *= 640.0f; y_max *= 640.0f;
            }
            float x = (x_min - dw) / scale;
            float y = (y_min - dh) / scale;
            float w = (x_max - x_min) / scale;
            float h = (y_max - y_min) / scale;

            YOLO26Result det;
            det.class_id = class_id;
            det.confidence = score;
            det.box = cv::Rect2f(std::max(0.0f, x), std::max(0.0f, y), std::min(w, (float)frame.cols - x), std::min(h, (float)frame.rows - y));
            detections.push_back(det);
        }

        // 绘制 Debug 图像
        cv::Mat debug_frame = frame.clone();
        for (const auto& det : detections) {
            cv::rectangle(debug_frame, det.box, cv::Scalar(0, 0, 255), 3); // 【对齐 YoloX 节点】改用红色(0,0,255)和线宽 3
        }

        // 发布与 YoloX 完全一致的图像消息
        sensor_msgs::msg::Image::SharedPtr debug_img_msg = bgrMatToImageMsg(msg->header, debug_frame);
        image_pub_.publish(debug_img_msg);

        // ---- 4. 封装并发布对齐 YoloX 的特征目标消息 ----
        tier4_perception_msgs::msg::DetectedObjectsWithFeature output_objects_msg;
        output_objects_msg.header = msg->header;

        for (const auto& det : detections) {
            tier4_perception_msgs::msg::DetectedObjectWithFeature obj_with_feature;
            
            // 基础 3D 结构体对齐（初始化零位）
            obj_with_feature.object.existence_probability = det.confidence;
            autoware_perception_msgs::msg::ObjectClassification classification;
            classification.label = convertClassIdToAutowareLabel(det.class_id);
            classification.probability = 1.0f; // 【对齐 YoloX 节点】概率直接给 1.0f
            obj_with_feature.object.classification.push_back(classification);

            obj_with_feature.object.kinematics.pose_with_covariance.pose.orientation.w = 1.0;
            obj_with_feature.object.shape.type = 0; 

            // 核心 2D ROI 像素坐标填充
            obj_with_feature.feature.roi.x_offset = static_cast<uint32_t>(det.box.x);
            obj_with_feature.feature.roi.y_offset = static_cast<uint32_t>(det.box.y);
            obj_with_feature.feature.roi.width    = static_cast<uint32_t>(det.box.width);
            obj_with_feature.feature.roi.height   = static_cast<uint32_t>(det.box.height);
            obj_with_feature.feature.roi.do_rectify = false;

            output_objects_msg.feature_objects.push_back(obj_with_feature);
        }

        // 【对齐 YoloX 节点】核心发布
        objects_pub_->publish(output_objects_msg);
    }

    uint8_t convertClassIdToAutowareLabel(int yolo_id) {
        switch (yolo_id) {
            case 0: return 0; // PEDESTRIAN
            case 1: return 1; // BICYCLE
            case 2: return 2; // CAR
            case 3: return 3; // TRUCK
            case 5: return 5; // BUS
            default: return 255; // UNKNOWN / unsupported class id
        }
    }

    std::string model_path_;
    std::string subscribed_topic_;
    double score_threshold_{0.25};
    double image_timeout_sec_{3.0};
    double warn_interval_sec_{5.0};

    bool has_received_image_{false};
    bool is_image_timed_out_{false};
    std::chrono::steady_clock::time_point start_time_;
    std::chrono::steady_clock::time_point last_image_time_;
    std::chrono::steady_clock::time_point last_no_image_warn_time_{};
    std::chrono::steady_clock::time_point last_invalid_image_warn_time_{};
    std::chrono::steady_clock::time_point last_infer_err_time_{};
    
    std::unique_ptr<nvinfer1::IRuntime> runtime_;
    std::shared_ptr<nvinfer1::ICudaEngine> engine_;
    std::unique_ptr<nvinfer1::IExecutionContext> context_;

    void* device_buffers_[2] = {nullptr, nullptr}; 
    std::vector<float> output_host_buffer_; 

    // 【对齐 YoloX 节点】修改订阅和发布者句柄
    image_transport::Subscriber image_sub_;
    rclcpp::Publisher<tier4_perception_msgs::msg::DetectedObjectsWithFeature>::SharedPtr objects_pub_;
    image_transport::Publisher image_pub_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<YOLO26DetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}