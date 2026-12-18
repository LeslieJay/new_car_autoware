// src/can_receiver.cpp

#include "can_driver/can_receiver.hpp"
#include "can_driver/can_node.hpp"
#include "can_driver/motor_speed_step_encoder.hpp"
#include "can_driver/trailer.hpp"

#include <algorithm>
#include <bitset>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <linux/can/raw.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace
{
inline int16_t to_int16(const uint8_t low, const uint8_t high)
{
    return static_cast<int16_t>((static_cast<uint16_t>(high) << 8) | low);
}

inline can_frame make_frame(const canid_t id)
{
    can_frame frame{};
    frame.can_id = id;
    frame.can_dlc = 8;
    return frame;
}

inline int64_t steady_now_ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

namespace can_driver
{

    CanReceiver::CanReceiver(std::shared_ptr<rclcpp::Node> node): node_(node), running_(false)
    {
        // 实例通过调用->publish方法发布数据
        steering_publisher_ = node_->create_publisher<autoware_vehicle_msgs::msg::SteeringReport>("/vehicle/status/steering_status", 10);
        velocity_publisher_ = node_->create_publisher<autoware_vehicle_msgs::msg::VelocityReport>("/vehicle/status/velocity_status", 10);
        control_mode_publisher_ = node_->create_publisher<autoware_vehicle_msgs::msg::ControlModeReport>("/vehicle/status/control_mode", 10);
        qaa_control_mode_publisher_ = node_->create_publisher<autoware_vehicle_msgs::msg::ControlModeReport>("/qaa/status/control_mode", 10);
        gear_report_publisher_ = node_->create_publisher<autoware_vehicle_msgs::msg::GearReport>(
          "/vehicle/status/gear_status", 10);
        //rtk_NavSatFix_publisher_ = node_->create_publisher<sensor_msgs::msg::NavSatFix>("/sensing/gnss/rtk/nav_sat_fix", 10);
        //rtk_GnssInsOrientationStamped_publisher_ = node_->create_publisher<autoware_sensing_msgs::msg::GnssInsOrientationStamped>("/autoware_orientation", 10);

        control_subscript_ = node_->create_subscription<autoware_control_msgs::msg::Control>(
            "/control/command/control_cmd", 1, std::bind(&CanReceiver::control_cmd_callback, this, _1));
        agv_state_subscript_ = node_->create_subscription<autoware_system_msgs::msg::AutowareState>(
            "/byd/autoware/state", 1, std::bind(&CanReceiver::agv_state_callback, this, _1));
        battery_publisher_ = node_->create_publisher<ref_slam_interface::msg::BatteryState>("/battery", 10);
        error_publisher_ = node_->create_publisher<vda5050_interfaces::msg::Error>("/error", 10);
        control_cmd_debug_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
            "/can_driver/debug/control_cmd_rx", 10);
        can_cmd_debug_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
            "/can_driver/debug/control_cmd_can", 10);

        gear_subscript_ = node_->create_subscription<autoware_vehicle_msgs::msg::GearCommand>("/control/command/gear_cmd", 1, std::bind(&CanReceiver::gear_cmd_callback, this, _1));
        predicted_objects_subscript_ = node_->create_subscription<autoware_perception_msgs::msg::PredictedObjects>(
            "/perception/object_recognition/objects", 1,
            std::bind(&CanReceiver::predicted_objects_callback, this, _1)); 
        // // 该话题用来汇报转向信息，但是在模拟时，左转时标志位不变，直接使用control_cmd播报转向信息
        // turn_cmd_subscript_ = node_->create_subscription<autoware_vehicle_msgs::msg::TurnIndicatorsCommand>(
        //     "/control/command/turn_indicators_cmd", 1, std::bind(&CanReceiver::turn_cmd_callback, this, _1));

        // 创建engage客户端
        engage_client_ = node_->create_client<tier4_external_api_msgs::srv::Engage>("/api/autoware/set/engage");

        if (!engage_client_->wait_for_service(std::chrono::milliseconds(100))) {
            RCLCPP_WARN(node_->get_logger(), "Engage服务暂时不可用");
        }

        // 键盘控制
        // keyboard_subscript_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        //     "cmd_vel", 1, std::bind(&CanReceiver::keyboard_cmd_callback, this, _1));


        node_->declare_parameter("speed_upper_bound", rclcpp::ParameterValue(2000));
        node_->get_parameter("speed_upper_bound", speed_upper_bound_);

        node_->declare_parameter("wheel_distance", 0.5);
        node_->get_parameter("wheel_distance", wheel_distance_);

        node_->declare_parameter("engage_service_wait_timeout", 2.0); // 等待服务可用的超时时间
        node_->declare_parameter("engage_service_call_timeout", 5.0); // 调用服务响应的超时时间
        node_->declare_parameter("voice_frame_period_ms", 3000); // 默认 3000
        node_->declare_parameter("voice_status_bit_mask", 0x01); // 0x381 Byte2 语音状态掩码，协议规定为bit0(0x01)
        node_->declare_parameter("min_voice_duration_ms", 2500); // 任何语音最短播报保护时长(ms)，期间严禁打断
        node_->declare_parameter("max_voice_duration_ms", 8000); // 语音超时保护时长(ms)
        node_->declare_parameter("voice_post_finish_gap_ms", 300); // 语音播报完成后的最小静音间隙(ms)
        node_->declare_parameter("engage_frame_period_ms", 500);
        node_->declare_parameter("control_frame_period_ms", 20);
        node_->declare_parameter("control_command_warn_timeout_ms", 60);
        node_->declare_parameter("control_command_stop_timeout_ms", 100);
        node_->declare_parameter("use_dynamic_acceleration_steps", false);
        node_->declare_parameter("control_cycle_sec", 0.02);
        node_->declare_parameter("default_acceleration_step_command", 10);
        node_->declare_parameter("default_deceleration_step_command", 10);
        node_->declare_parameter("acceleration_step_counts_per_mps2", 0.0);
        node_->declare_parameter("deceleration_step_counts_per_mps2", 0.0);
        node_->declare_parameter("speed_command_scale_forward", 1000.0);
        node_->declare_parameter("speed_command_scale_reverse", 1000.0);
        node_->declare_parameter("speed_command_offset_forward", 0.0);
        node_->declare_parameter("speed_command_offset_reverse", 0.0);
        node_->declare_parameter("steering_command_scale_left", 100.0 * 180.0 / kPi);
        node_->declare_parameter("steering_command_scale_right", 100.0 * 180.0 / kPi);
        node_->declare_parameter("steering_command_offset", 0.0);

        node_->get_parameter("engage_service_wait_timeout", engage_srv_wait_timeout_);
        node_->get_parameter("engage_service_call_timeout", engage_srv_call_timeout_);
        node_->get_parameter("voice_frame_period_ms", voice_frame_period_ms_);
        node_->get_parameter("voice_status_bit_mask", voice_status_bit_mask_);
        node_->get_parameter("min_voice_duration_ms", min_voice_duration_ms_);
        node_->get_parameter("max_voice_duration_ms", max_voice_duration_ms_);
        node_->get_parameter("voice_post_finish_gap_ms", voice_post_finish_gap_ms_);
        node_->get_parameter("engage_frame_period_ms", engage_frame_period_ms_);
        node_->get_parameter("control_frame_period_ms", control_frame_period_ms_);
        node_->get_parameter("control_command_warn_timeout_ms", control_command_warn_timeout_ms_);
        node_->get_parameter("control_command_stop_timeout_ms", control_command_stop_timeout_ms_);
        node_->get_parameter("use_dynamic_acceleration_steps", use_dynamic_acceleration_steps_);
        node_->get_parameter("control_cycle_sec", control_cycle_sec_);
        int acceleration_step_command = 10;
        int deceleration_step_command = 10;
        node_->get_parameter("default_acceleration_step_command", acceleration_step_command);
        node_->get_parameter("default_deceleration_step_command", deceleration_step_command);
        node_->get_parameter("acceleration_step_counts_per_mps2", acceleration_step_counts_per_mps2_);
        node_->get_parameter("deceleration_step_counts_per_mps2", deceleration_step_counts_per_mps2_);
        node_->get_parameter("speed_command_scale_forward", speed_command_scale_forward_);
        node_->get_parameter("speed_command_scale_reverse", speed_command_scale_reverse_);
        node_->get_parameter("speed_command_offset_forward", speed_command_offset_forward_);
        node_->get_parameter("speed_command_offset_reverse", speed_command_offset_reverse_);
        node_->get_parameter("steering_command_scale_left", steering_command_scale_left_);
        node_->get_parameter("steering_command_scale_right", steering_command_scale_right_);
        node_->get_parameter("steering_command_offset", steering_command_offset_);
        voice_frame_period_ms_ = std::max(voice_frame_period_ms_, 0);
        min_voice_duration_ms_ = std::max(min_voice_duration_ms_, 1000);
        max_voice_duration_ms_ = std::max(max_voice_duration_ms_, min_voice_duration_ms_);
        voice_post_finish_gap_ms_ = std::max(voice_post_finish_gap_ms_, 0);
        engage_frame_period_ms_ = std::max(engage_frame_period_ms_, 0);
        control_frame_period_ms_ = std::max(control_frame_period_ms_, 1);
        control_command_warn_timeout_ms_ = std::max(control_command_warn_timeout_ms_, 0);
        control_command_stop_timeout_ms_ =
          std::max(control_command_stop_timeout_ms_, control_command_warn_timeout_ms_ + 1);
        default_acceleration_step_command_.store(
          std::clamp(acceleration_step_command, 1, 255), std::memory_order_relaxed);
        default_deceleration_step_command_.store(
          std::clamp(deceleration_step_command, 1, 255), std::memory_order_relaxed);
        calibration_parameter_callback_ = node_->add_on_set_parameters_callback(
          std::bind(&CanReceiver::onCalibrationParameters, this, std::placeholders::_1));
        if (use_dynamic_acceleration_steps_ &&
            (acceleration_step_counts_per_mps2_ <= 0.0 ||
             deceleration_step_counts_per_mps2_ <= 0.0)) {
            RCLCPP_WARN(
              node_->get_logger(),
              "Dynamic acceleration steps requested without valid coefficients; fixed Byte5/Byte6 fallbacks will be used");
        }
        CreateSafetyFrame();
        send_queue_->setControlFramePeriodMs(control_frame_period_ms_);
        send_queue_->setLatestControlFrame(safe_frame);
        last_control_steady_ns_.store(steady_now_ns(), std::memory_order_relaxed);
        sendSafetyFrameCallback();
        // 创建安全定时器，之后无需任何调用即可定期执行sendSafetyFrameCallback
        safety_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(5000),
            std::bind(&CanReceiver::sendSafetyFrameCallback, this)
        );
        control_watchdog_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&CanReceiver::controlWatchdogCallback, this));
        publishGearStatus(current_gear_report_);
        last_control_time_ = node_->get_clock()->now();  // 新增
        last_voice_frame_time_ = last_control_time_;
        last_engage_frame_time_ = last_control_time_;
        openLogFile();
        initRecording();
    }

    CanReceiver::~CanReceiver()
    {
        // 停止写线程
        record_running_ = false;
        record_cv_.notify_one();
        if (record_write_thread_.joinable()) {
            record_write_thread_.join();
        }
        if (record_file_.is_open()) {
            record_file_.close();
        }
        // 确保剩余日志写入
        if (!log_buffer_.empty()) {
            flushLogBuffer();
        }
        if (log_file_.is_open()) {
            log_file_.close();
        }
        // stop(); // 确保线程停止
        // 注意：socket 的关闭由调用者负责！
        running_ = false;
    }

    bool CanReceiver::isRunning() const
    {
        return running_;
    }
    // 打开日志文件（仅一次），并统计已有行数
    void CanReceiver::openLogFile() {
        // 先以追加模式打开（若不存在则创建）
        log_file_.open(log_file_path_, std::ios::app);
        if (!log_file_.is_open()) {
            RCLCPP_ERROR(node_->get_logger(), "无法打开日志文件: %s", log_file_path_.c_str());
            return;
        }

        // 统计已存在行数（用临时 ifstream 单独计数）
        std::ifstream ifs(log_file_path_);
        if (ifs.is_open()) {
            log_line_count_ = std::count(std::istreambuf_iterator<char>(ifs),
                                        std::istreambuf_iterator<char>(), '\n');
            ifs.close();
        }
        // 若文件为空或只有一行，确保换行
        if (log_line_count_ == 0) {
            // 写入 CSV 头部（可选）
            log_file_ << "timestamp,velocity_cmd,steer_angle_cmd,speed_can_cmd,angle_can_cmd\n";
            log_file_.flush();
            log_line_count_ = 1; // 表头行也计入
        }
    }

    // 截断文件：保留后 MAX_LOG_LINES/2 行
    void CanReceiver::truncateLogFile() {
        log_file_.close(); // 先关闭当前流

        // 读取所有行
        std::ifstream ifs(log_file_path_);
        std::vector<std::string> lines;
        std::string line;
        while (std::getline(ifs, line)) {
            lines.push_back(line);
        }
        ifs.close();

        // 保留后一半
        size_t keep = MAX_LOG_LINES / 2;
        if (lines.size() > keep) {
            lines.erase(lines.begin(), lines.begin() + (lines.size() - keep));
        }

        // 覆盖写入
        std::ofstream ofs(log_file_path_, std::ios::trunc);
        for (const auto& l : lines) {
            ofs << l << '\n';
        }
        ofs.close();

        // 重新以追加模式打开，更新行计数
        log_file_.open(log_file_path_, std::ios::app);
        log_line_count_ = lines.size();
    }

    // 刷新缓冲区：写入文件，必要时截断
    void CanReceiver::flushLogBuffer() {
        if (log_buffer_.empty() || !log_file_.is_open()) return;

        // 预估写入后总行数，若超过上限则先截断
        if (log_line_count_ + static_cast<int>(log_buffer_.size()) > MAX_LOG_LINES) {
            truncateLogFile();
        }

        // 批量写入
        for (const auto& entry : log_buffer_) {
            log_file_ << entry << '\n';
        }
        log_file_.flush(); // 确保落盘
        log_line_count_ += log_buffer_.size();
        log_buffer_.clear();
    }
    // 计算拖拽挂车的最大转向角
    double calculateTrailerAngle(int trailer_num, double l, double a, double b, double l1) {
        // 参数校验
        if (l <= 0 || a <= 0 || b <= 0 || l1 <= 0) {
            throw std::invalid_argument("所有长度参数必须大于0");
        }
        
        // 计算根号内的值
        double inner_value = trailer_num * (l * l - a * a);
        
        if (inner_value < 0) {
            throw std::invalid_argument("计算错误：l² - a² 不能为负数");
        }
        
        // 计算分子：sqrt(trailer_num * (l² - a²)) + b/2
        double numerator = std::sqrt(inner_value) + b / 2.0;
        
        // 计算分母：l1
        double denominator = l1;
        
        if (denominator == 0) {
            throw std::invalid_argument("牵引车轴距l1不能为0");
        }
        
        // 计算y值
        double y = numerator / denominator;
        
        // 计算 arccot(y) = atan(1/y)
        if (y == 0) {
            throw std::invalid_argument("计算错误：y值为0，1/y无定义");
        }
        
        // 使用atan计算arccot
        double x_rad = std::atan(1.0 / y);
        
        return x_rad;
    }
    void CanReceiver::agv_state_callback(const autoware_system_msgs::msg::AutowareState::ConstSharedPtr msg){
        if (msg->state == 6){
            // 到达目标点语音仅单次触发播报，防止 state==6 持续上报时无限循环重播饿死倒车等其他语音
            if (!arrival_voice_played_.load(std::memory_order_relaxed)) {
                is_arrived_destination_.store(true, std::memory_order_relaxed);
                const auto now = node_->get_clock()->now();
                struct can_frame v_frame = assemble0x401(now);
                send_queue_->push({v_frame});
            }
        } else {
            is_arrived_destination_.store(false, std::memory_order_relaxed);
            arrival_voice_played_.store(false, std::memory_order_relaxed);
        }
    }
    
    /**
     * @brief 设置 CAN 过滤器，只接收指定 ID 的报文
     *
     * @param socket CAN raw socket 文件描述符
     * @param accept_ids 允许接收的 CAN ID 列表
     * @param is_extended 是否为扩展帧（29位 ID）
     * @return true 设置成功
     * @return false 设置失败
     */
    bool CanReceiver::setCanFilter(int socket, const std::vector<uint32_t> &accept_ids, bool is_extended)
    {
        RCLCPP_INFO(node_->get_logger(), " Attempting to set CAN filter on socket %d", socket);

        if (accept_ids.empty())
        {
            RCLCPP_INFO(node_->get_logger(), "CAN filter: no IDs specified → accept all frames");
            return true;
        }

        std::vector<struct can_filter> filters;
        uint32_t mask = is_extended ? CAN_EFF_MASK : CAN_SFF_MASK;
        canid_t flag = is_extended ? CAN_EFF_FLAG : 0;

        RCLCPP_INFO(node_->get_logger(), "Setting filter for %zu %s frame(s):",
                    accept_ids.size(), is_extended ? "extended" : "standard");

        for (uint32_t id : accept_ids)
        {
            struct can_filter filter;
            // id & mask按位与运算，清除ID中超出范围的位，标准帧保留11位，扩展帧保留29位（除了这些位，前面全是0）
            // & 按位与：对应位都是1，结果才是1；否则是0   | 按位或，只要有一个1就为1
            // 与flag做或运算，来保证作为标志位的第31位一定为1
            filter.can_id = (id & mask) | flag;
            filter.can_mask = mask | CAN_EFF_FLAG; // 匹配 ID 和 帧类型
            filters.push_back(filter);

            RCLCPP_INFO(node_->get_logger(), "  Filter: ID=0x%X, Mask=0x%X, Extended=%s",
                        filter.can_id, filter.can_mask, is_extended ? "yes" : "no");
        }

        // 设置过滤socket，只要运行了后面的setsockopt(，以后所有通过这个套接字的数据都会被该规则过滤
        int result = setsockopt(socket, SOL_CAN_RAW, CAN_RAW_FILTER,
                                filters.data(), filters.size() * sizeof(struct can_filter));

        if (result < 0)
        {
            // 🔥 关键：用 RCLCPP_ERROR + strerror(errno)
            RCLCPP_ERROR(node_->get_logger(), " setsockopt(CAN_RAW_FILTER) failed: %s (errno=%d)",
                         std::strerror(errno), errno);
            return false;
        }

        RCLCPP_INFO(node_->get_logger(), " CAN filter applied successfully for %zu IDs.", filters.size());
        return true;
    }

    void CanReceiver::predicted_objects_callback(
        const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr msg)
    {
        bool person_close = false;
        bool car_close = false;

        for (const auto & obj : msg->objects) {
            for (const auto & cls : obj.classification) {
                // 行人：PEDESTRIAN (7)
                if (cls.label == 7) {
                    person_close = true;
                    break;
                }
                // 车辆类：CAR (1), TRUCK (2), BUS (3), TRAILER (4), MOTORCYCLE (5), BICYCLE (6)
                const bool is_vehicle =
                    (cls.label == 1 ||
                     cls.label == 2 ||
                     cls.label == 3 ||
                     cls.label == 4 ||
                     cls.label == 5 ||
                     cls.label == 6);
                if (is_vehicle) {
                    car_close = true;
                }
            }
            if (person_close) {
                // 行人急停语音优先级最高，识别到即可提前结束
                break;
            }
        }

        uint8_t voice_id = 0;
        if (person_close) {
            voice_id = 10;  // 行人靠近语音编号（急停语音，优先级高）
        } else if (car_close) {
            voice_id = 10; // 车辆靠近报警
        }

        const auto now = node_->get_clock()->now();
        pending_obstacle_voice_.store(voice_id, std::memory_order_relaxed);
        last_obstacle_time_ns_.store(now.nanoseconds(), std::memory_order_relaxed);

        if (voice_id != 0) {
            struct can_frame v_frame = assemble0x401(now);
            send_queue_->push({v_frame});
        }
    }
    /**
     * @brief 接受报文
     *
     * @param handle socket返回的文件描述符
     * @param interface_name can接口名
     */

void CanReceiver::initRecording() {
    // 1. 检查文件并裁剪
    std::ifstream in_file(record_file_path_);
    std::vector<std::string> lines;
    if (in_file.is_open()) {
        std::string line;
        while (std::getline(in_file, line)) {
            lines.push_back(line);
        }
        in_file.close();

        if (lines.size() > MAX_LOG_LINES) {
            size_t keep_start = lines.size() / 2;
            lines.erase(lines.begin(), lines.begin() + keep_start);
            RCLCPP_WARN(node_->get_logger(),
                        "0x181 record file trimmed: %zu -> %zu lines",
                        lines.size() + keep_start, lines.size());
        }

        std::ofstream out_file(record_file_path_, std::ios::trunc);
        if (out_file.is_open()) {
            for (const auto &l : lines) {
                out_file << l << '\n';
            }
            out_file.close();
        } else {
            RCLCPP_ERROR(node_->get_logger(), "Failed to write trimmed 0x181 file");
        }
    }

    // 2. 以追加模式打开
    record_file_.open(record_file_path_, std::ios::app);
    if (!record_file_.is_open()) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to open 0x181 record file: %s",
                     record_file_path_.c_str());
    }

    // 3. 启动写线程
    record_running_ = true;
    record_write_thread_ = std::thread(&CanReceiver::writeRecordToFile, this);
}

void CanReceiver::writeRecordToFile() {
    while (record_running_) {
        std::unique_lock<std::mutex> lock(record_queue_mutex_);
        record_cv_.wait(lock, [this]() {
            return !record_queue_.empty() || !record_running_;
        });

        std::queue<std::string> batch;
        batch.swap(record_queue_);
        lock.unlock();

        if (record_file_.is_open()) {
            while (!batch.empty()) {
                record_file_ << batch.front() << std::endl;
                batch.pop();
            }
            record_file_.flush();
        }
    }
}
void CanReceiver::pushRecord(const can_frame &frame, double angle, double speed) {
    auto now = std::chrono::system_clock::now();
    auto now_c = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  now.time_since_epoch()) % 1000;

    std::stringstream ss;
    ss << std::put_time(std::localtime(&now_c), "%F %T")
       << '.' << std::setfill('0') << std::setw(3) << ms.count() << ','
       << std::hex << "0x" << frame.can_id << ','
       << std::dec << (int)frame.can_dlc << ',';
    for (int i = 0; i < frame.can_dlc; ++i) {
        ss << std::hex << (int)frame.data[i];
        if (i < frame.can_dlc - 1) ss << ' ';
    }
    ss << std::dec << ','
       << std::fixed << std::setprecision(3) << angle << ','
       << std::fixed << std::setprecision(3) << speed;

    {
        std::lock_guard<std::mutex> lock(record_queue_mutex_);
        record_queue_.push(ss.str());
    }
    record_cv_.notify_one();
}
    void CanReceiver::receiveTask(int handle, const std::string &interface_name)
    {
        // 线程运行标志，用于安全停止线程，该监听在独立的线程中无限循环，直到程序停止
        running_ = true;

        RCLCPP_INFO(node_->get_logger(),
                    "Starting receive thread for %s", interface_name.c_str());

        /* 让 socket 支持被信号唤醒（可选，但无害）*/
        int flags = fcntl(handle, F_GETFL, 0);
        fcntl(handle, F_SETFL, flags | O_NONBLOCK);
        // poll()会等待50ms，期间可以被信号中断，如果没有数据，poll()超时返回，继续检查running_标志
        struct pollfd pfd;
        pfd.fd     = handle;
        pfd.events = POLLIN;
        auto power = -1;
        auto total_current = -1;

        struct can_frame frame;
        bool operate_mode_initialized = false;
        // 这里需要在canfd和can之间切换，数据结构不同
        // struct canfd_frame frame;
        RCLCPP_INFO(node_->get_logger(),
            "Starting receive thread for %s", interface_name.c_str());
        while (running_ && rclcpp::ok())
        {
            int ret = poll(&pfd, 1, 50); // 50ms 超时
            if (ret <= 0) continue;
    
            int nbytes = read(handle, &frame, sizeof(struct can_frame));
            if (nbytes < 0) {
                if (errno == EINTR || errno == EAGAIN) continue;
                RCLCPP_ERROR(node_->get_logger(), "[%s] read error: %s",
                             interface_name.c_str(), strerror(errno));
                break;
            }
            if (nbytes == 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            if (frame.can_id == 0x4A1){
                // 小端序，byte1在0前作为高位
                int rawPower = CanReceiver::toDecimal(frame.data[1], frame.data[0]);   // 功率原始值
                // 转换为物理值
                power = rawPower * 0.1 * 1000;       // 充电功率，单位 kW
                double voltage_V = 56;
                total_current = power / 56;
            }
            // 0x381 状态反馈：根据通信协议，BYTE2 的 bit0 为当前语音播放完成状态 (0: 完成/空闲, 1: 播报中)
            if ((frame.can_id & CAN_SFF_MASK) == 0x381 || frame.can_id == 0x381) {
                const uint8_t byte2 = frame.data[2];
                // 协议规定 BYTE2 bit0 为当前语音播放完成 (0: 完成/空闲, 1: 播报中)
                // 兼容配置掩码与bit2，确保任何底盘固件版本均能准确识别
                const bool is_playing = ((byte2 & 0x01) != 0) || ((byte2 & static_cast<uint8_t>(voice_status_bit_mask_)) != 0);
                is_voice_playing_.store(is_playing, std::memory_order_relaxed);
                if (is_playing) {
                    voice_started_playing_.store(true, std::memory_order_relaxed);
                }
                const uint8_t prev_b2 = last_0x381_byte2_.exchange(byte2, std::memory_order_relaxed);
                if (prev_b2 != byte2) {
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "[0x381 语音反馈] 收到 0x381 Byte2 变更为 0x%02X (bit0=%d[播报中/完成], mask=0x%02X) -> is_voice_playing=%s",
                        byte2,
                        (byte2 & 0x01) ? 1 : 0,
                        static_cast<uint8_t>(voice_status_bit_mask_),
                        is_playing ? "true【播报中】" : "false【空闲】");
                }
            }
            std::vector<struct can_frame> send_frames;
            // // 电池帧，用来汇报电池电量，充电放电等。
            if ((frame.can_id & CAN_SFF_MASK) == 0x2A1 || frame.can_id == 0x2A1){
                uint8_t battery = frame.data[4];
                // 1故障，2放电，3充电
                uint8_t battery_state = frame.data[5];

                // 充满监测: SOC >= 100%
                const bool is_full = (battery >= 100);
                is_battery_full_.store(is_full, std::memory_order_relaxed);

                // 充电模式监测: 3为充电
                const bool in_charge = (battery_state == 3);
                is_charging_mode_.store(in_charge, std::memory_order_relaxed);

                // 0x2A1 故障监测: 1为故障 (协议标准定义)
                const bool has_fault = (battery_state == 1);
                battery_fault_0x2a1_.store(has_fault, std::memory_order_relaxed);
                is_charge_fault_.store(has_fault, std::memory_order_relaxed);

                // 如果充满或者出现充电故障，立即终止充电
                if (is_full || has_fault) {
                    if (charging_requested_.load(std::memory_order_relaxed) ||
                        is_charging_mode_.load(std::memory_order_relaxed)) {
                        charging_requested_.store(false, std::memory_order_relaxed);
                        struct can_frame stop_frame{};
                        stop_frame.can_id = 0x201;
                        stop_frame.can_dlc = 8;
                        stop_frame.data[0] = 0;
                        stop_frame.data[1] = 0;
                        stop_frame.data[2] = 0;
                        stop_frame.data[3] = 0;
                        stop_frame.data[4] = 0b00000001; // 停止充电使能(bit5=0)，保持使能全断与抱闸
                        stop_frame.data[5] = 0;
                        stop_frame.data[6] = 0;
                        stop_frame.data[7] = 0;
                        send_queue_->setLatestControlFrame(stop_frame);
                        send_queue_->push({stop_frame});
                        RCLCPP_WARN(node_->get_logger(), "检测到电池充满或0x2A1故障，立即下发停止充电帧 (0x201 data[4]=0x01)");
                    }
                }

                // 1. 创建消息对象
                auto message = ref_slam_interface::msg::BatteryState();

                // 2. 填充数据
                message.battery_level     = battery;
                message.battery_status    = battery_state;
                message.total_voltage     = 56;
                message.total_current     = total_current;
                // RCLCPP_INFO_STREAM(node_->get_logger(), "Publishing battery msg, power=" << frame[i].ID);

                if (power != -1){
                    // 3. 发布消息
                    battery_publisher_->publish(message);
                }
                // 低电量报警
                is_low_battery_.store(battery < 30, std::memory_order_relaxed);
                if (battery < 30){
                    const auto now = node_->get_clock()->now();
                    struct can_frame v_frame = assemble0x401(now);
                    send_frames.push_back(v_frame);
                }
            }

            // 0x1A1 充电机故障与状态监测 (若整车有1A1报文)
            if ((frame.can_id & CAN_SFF_MASK) == 0x1A1 || frame.can_id == 0x1A1) {
                // Byte 4: BIT0 充电时间过长, BIT1 充电机异常; Byte 6: 充电机发送的具体故障
                const bool charger_err = ((frame.data[4] & 0x03) != 0) || (frame.data[6] != 0);
                charger_fault_0x1a1_.store(charger_err, std::memory_order_relaxed);
            }
            // 0x181 检测上报小车实际速度和转向
            const bool is_std_0x181 =
              !(frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) &&
              ((frame.can_id & CAN_SFF_MASK) == 0x181) &&
              (frame.can_dlc >= 5);
            if (is_std_0x181)
            {
                // 记录插销/挂钩当前状态
                // 0x181 的 byte4 的 bit6=1 为起升到位，bit7=1 为下降到位
                const bool hook_up_reached = (frame.data[4] & (1 << 6)) != 0;
                const bool hook_down_reached = (frame.data[4] & (1 << 7)) != 0;

                if (hook_up_reached) {
                    hook.store(2, std::memory_order_relaxed);
                    if (hook_target_cmd_.load(std::memory_order_relaxed) == 1) {
                        hook_target_cmd_.store(0, std::memory_order_relaxed);
                    }
                } else if (hook_down_reached) {
                    hook.store(-2, std::memory_order_relaxed);
                    if (hook_target_cmd_.load(std::memory_order_relaxed) == 2) {
                        hook_target_cmd_.store(0, std::memory_order_relaxed);
                    }
                } else if ((frame.data[4] & (1 << 5)) != 0) {
                    hook.store(1, std::memory_order_relaxed);
                } else {
                    hook.store(0, std::memory_order_relaxed);
                }
                // 将两个字节的数据合并在一起，来表示一项数据，一个字节8位，16位能表示更大的数字，这种使用方式完全由用户协定
                // 读取can构建数据
                double current_angle = toDecimal(frame.data[1], frame.data[0])*0.01; // 原始单位： 0.01 ° 角度
                double current_speed = toDecimal(frame.data[3], frame.data[2])*0.001; // 原始单位： mm/s
                double heading_rate = (current_speed * tan(current_angle * M_PI / 180.0)) / kWheelbase;
                this->pushRecord(frame, current_angle, current_speed);
                // 一个字节有8个标志位，与操作只保留一个，具体含义完全由用户协定
                const int operate_mode = frame.data[4] & 0x01; // 1：自动  0：人工(手动)
                const int prev_operate_mode =
                  agv_info_.operate_mode.exchange(operate_mode, std::memory_order_relaxed);
                if (!operate_mode_initialized || prev_operate_mode != operate_mode) {
                    operate_mode_initialized = true;
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "[0x181 操作模式] 当前车辆模式: %s (BYTE4.bit0=%d)",
                        operate_mode == 1 ? "自动(AUTONOMOUS)" : "手动(MANUAL)",
                        operate_mode);
                    // 切换模式时， 都要调用服务
                    // this->call_engage_service_async(operate_mode == 1);
                }

                // 自动模式下，时刻播报语音
                // 不需要一个语音帧，就包含全部的语音功能，可以只包含一部分帧，其余部分为空，由其他语音帧包含值，或者把语音帧作为类变量，但是在哪push是个问题，必须是一直在调用的那个函数里，时刻push，其他函数只负责在调用的时候改写这个帧
                // 把构造语音控制帧的push放在receiveTask里没问题，因为时刻都能收到总线的帧，语音帧也可以一直往总线发
                if (operate_mode == 1){
                    voice_frame.can_id = 0x401;
                    // 标识数据帧的长度为8个字节
                    voice_frame.can_dlc = 8;
                    voice_frame.data[0] = 0x00;
                    voice_frame.data[1] = 0x00;
                    voice_frame.data[2] = 1;
                    voice_frame.data[3] = 0x00;
                    voice_frame.data[4] = 0x00;
                    voice_frame.data[5] = 0x00;
                    voice_frame.data[6] = 0x00;
                    voice_frame.data[7] = 0x00;
                    // 添加到队列的功能放在所有帧处理的最后
                }

                
                agv_info_.enable = (frame.data[4] >> 1) & 0x01; // 抱闸状态
                agv_info_.steer_enable = (frame.data[4] >> 2) & 0x01;  // 转向使能
                agv_info_.drive_enable  = (frame.data[4] >> 3) & 0x01;  // 驱动使能

                current_angle_ = current_angle * kPi / 180.0;
                autoware_vehicle_msgs::msg::SteeringReport steering_info;
                steering_info.steering_tire_angle = current_angle_;
                steering_info.stamp = node_->get_clock()->now();
                this->getSteeringPub()->publish(steering_info);

                // 构建velocity话题信息
                autoware_vehicle_msgs::msg::VelocityReport velocity_info;
                velocity_info.header.frame_id = "base_link";
                velocity_info.header.stamp = node_->get_clock()->now();
                velocity_info.longitudinal_velocity = current_speed;
                velocity_info.lateral_velocity = 0;
                velocity_info.heading_rate = heading_rate;
                this->getVelocityPub()->publish(velocity_info);
                
                // 构建control_mode话题信息
                autoware_vehicle_msgs::msg::ControlModeReport control_mode_info;
                control_mode_info.stamp = node_->get_clock()->now();
                control_mode_info.mode = (operate_mode == 1)
                  ? autoware_vehicle_msgs::msg::ControlModeReport::AUTONOMOUS
                  : autoware_vehicle_msgs::msg::ControlModeReport::MANUAL;
                this->getControlModePub()->publish(control_mode_info);
                this->getQaaControlModePub()->publish(control_mode_info);
                
                // RCLCPP_INFO(
                //     node_->get_logger(),
                //     "CAN 0x181 raw: [%02X %02X %02X %02X %02X %02X %02X %02X], angle=%.2f deg, rad=%.4f",
                //     frame.data[0], frame.data[1], frame.data[2], frame.data[3],
                //     frame.data[4], frame.data[5], frame.data[6], frame.data[7],
                //     current_angle,
                //     current_angle_
                //     );
                // // 添加到队列的功能放在所有帧处理的最后
                // send_frames.push_back(voice_frame);
                // send_queue_->push(send_frames);
            }
        }


        RCLCPP_INFO(node_->get_logger(), "Receive thread for %s exited.", interface_name.c_str());
    }


    // 监听前进后退档位
    void CanReceiver::publishGearStatus(uint8_t report)
    {
        current_gear_report_ = report;
        autoware_vehicle_msgs::msg::GearReport gear_report;
        gear_report.stamp = node_->get_clock()->now();
        gear_report.report = report;
        gear_report_publisher_->publish(gear_report);
    }

    void CanReceiver::gear_cmd_callback(
      const autoware_vehicle_msgs::msg::GearCommand::ConstSharedPtr msg)
    {
        if (msg->command == autoware_vehicle_msgs::msg::GearCommand::REVERSE) {
            gear = -1;
        } else {
            gear = 1;
        }
        publishGearStatus(msg->command);
    }
    // 这是监听autoware发来的控制命令的回调函数，但是进入自动模式时，autoware也不一定就有控制指令发来，所以驾驶模式的语音播报在receiveTask中额外构造帧
    void CanReceiver::control_cmd_callback(const autoware_control_msgs::msg::Control::ConstSharedPtr msg){

        const auto now = node_->get_clock()->now();
        if ((now - last_control_cmd_log_time_).seconds() >= 1.0) {
            RCLCPP_INFO_STREAM(node_->get_logger(),
                "接收到control_cmd话题\t angle: " << msg->lateral.steering_tire_angle << "\t" <<
                                    "velocity: " << msg->longitudinal.velocity);
            last_control_cmd_log_time_ = now;
        }
        {
            geometry_msgs::msg::Twist rx_msg;
            rx_msg.linear.x = msg->longitudinal.velocity;
            rx_msg.linear.y = msg->longitudinal.acceleration;
            rx_msg.linear.z = msg->longitudinal.jerk;
            rx_msg.angular.y = msg->lateral.steering_tire_rotation_rate;
            rx_msg.angular.z = msg->lateral.steering_tire_angle;
            control_cmd_debug_pub_->publish(rx_msg);
        }
        last_control_time_ = now;   // 新增：记录时间
        last_control_steady_ns_.store(steady_now_ns(), std::memory_order_relaxed);
        control_timeout_active_.store(false, std::memory_order_relaxed);
        // 计算挂车后的最大转向角度
        const int trailer_num = trailer_config["trailer_num"];
        const int l = trailer_config["l"];
        const int a = trailer_config["a"];
        const int b = trailer_config["b"];
        const int l1 = trailer_config["l1"];
        // 结果为弧度
        double max_trailer_angle = trailer_config["max_trailer_angle"];
        if ( trailer_num > 0 ){
            max_trailer_angle = calculateTrailerAngle(trailer_num, l, a, b, l1);
        }
        // RCLCPP_INFO_STREAM(node_->get_logger(), "111111111111max_trailer_angle: " << max_trailer_angle);
        // RCLCPP_INFO_STREAM(node_->get_logger(),
        //     "max_trailer_angle: " << max_trailer_angle);
        if(1.0471975803375244 < max_trailer_angle){
            max_trailer_angle = 1.0471975803375244;
        }
        std::vector<struct can_frame> send_frames;
        struct can_frame frame{};
        
        double raw_velocity = msg->longitudinal.velocity;  // 这里单位为: m/s
        double velocity = raw_velocity;

        // 如果处于倒挡 (gear == -1)，确保速度为负值；如果 raw_velocity 已经是负值，保留负值
        if (gear == -1) {
            if (velocity > 0.0) {
                velocity = -velocity;
            }
        }

        // 倒车状态判断：不管是负速度、倒挡命令还是原话题速度为负，都判定为倒车
        const bool is_reversing = (velocity < -0.001) || (raw_velocity < -0.001) || (gear == -1);

        // 如果车辆开始移动（不管是前进还是倒车），均说明已脱离到达目标点状态
        if (std::abs(velocity) > 0.001 || std::abs(raw_velocity) > 0.001 || is_reversing) {
            is_arrived_destination_.store(false, std::memory_order_relaxed);
            arrival_voice_played_.store(true, std::memory_order_relaxed);
        }

        double angle = msg->lateral.steering_tire_angle; // 这里单位为: 弧度
        
        if (std::fabs(angle) > max_trailer_angle){
            if (angle > 0){
                angle = max_trailer_angle;
            }
            else{
                angle = -max_trailer_angle;
            }
        }

        // 转化为VCU转角指令，默认单位为0.01度。
        const int16_t angle_command = encodeSignedCommand(
          angle, steering_command_scale_left_, steering_command_scale_right_,
          steering_command_offset_, steering_command_offset_, 6000);

        // 设置灯光与控制语音状态
        if (is_reversing) {
            reverse_light_.store(true, std::memory_order_relaxed);
            left_turn_signal_.store(false, std::memory_order_relaxed);
            right_turn_signal_.store(false, std::memory_order_relaxed);
            pending_control_voice_.store(4, std::memory_order_relaxed); // 004 倒车请注意
            last_control_voice_time_ns_.store(now.nanoseconds(), std::memory_order_relaxed);
        } else {
            reverse_light_.store(false, std::memory_order_relaxed);
            if (angle_command < 6001 && angle_command > 500) {
                left_turn_signal_.store(true, std::memory_order_relaxed);
                right_turn_signal_.store(false, std::memory_order_relaxed);
                pending_control_voice_.store(2, std::memory_order_relaxed); // 002 左转弯
                last_control_voice_time_ns_.store(now.nanoseconds(), std::memory_order_relaxed);
            } else if (angle_command > -6001 && angle_command < -500) {
                left_turn_signal_.store(false, std::memory_order_relaxed);
                right_turn_signal_.store(true, std::memory_order_relaxed);
                pending_control_voice_.store(3, std::memory_order_relaxed); // 003 右转弯
                last_control_voice_time_ns_.store(now.nanoseconds(), std::memory_order_relaxed);
            } else {
                left_turn_signal_.store(false, std::memory_order_relaxed);
                right_turn_signal_.store(false, std::memory_order_relaxed);
                pending_control_voice_.store(0, std::memory_order_relaxed);
            }
        }

        // 统一组装 0x401 报文并放入发送队列
        struct can_frame v_frame = assemble0x401(now);
        send_frames.push_back(v_frame);

        // 默认1 count = 0.001 m/s；正反向比例和零点可独立标定。
        const int16_t speed_limit = static_cast<int16_t>(
          std::clamp(speed_upper_bound_, 1, static_cast<int>(INT16_MAX)));
        const int16_t speed_command = encodeSignedCommand(
          velocity, speed_command_scale_forward_, speed_command_scale_reverse_,
          speed_command_offset_forward_, speed_command_offset_reverse_, speed_limit);

        const uint8_t acceleration_step_command = encodeDirectionalMotorSpeedStep(
          msg->longitudinal.acceleration, acceleration_step_counts_per_mps2_,
          static_cast<uint8_t>(default_acceleration_step_command_.load(std::memory_order_relaxed)),
          use_dynamic_acceleration_steps_ && msg->longitudinal.is_defined_acceleration, true);
        const uint8_t deceleration_step_command = encodeDirectionalMotorSpeedStep(
          msg->longitudinal.acceleration, deceleration_step_counts_per_mps2_,
          static_cast<uint8_t>(default_deceleration_step_command_.load(std::memory_order_relaxed)),
          use_dynamic_acceleration_steps_ && msg->longitudinal.is_defined_acceleration, false);

        // // 舵轮转角超过阈值时, 再次降低车速
        // // TODO: 分阶段降低; 参数化
        // if(std::fabs(angle_command) >= 1000 && std::fabs(speed_command) > 300){
        //     speed_command = speed_command<0?-300:300;
        // }
        if ((now - last_can_cmd_log_time_).seconds() >= 1.0) {
            RCLCPP_INFO_STREAM(node_->get_logger(),
                "实际控制can输出\t angle: " << angle_command << "\t" <<
                                    "velocity: " << speed_command << "\t" <<
                                    "Byte5: " << static_cast<int>(acceleration_step_command) << "\t" <<
                                    "Byte6: " << static_cast<int>(deceleration_step_command));
            last_can_cmd_log_time_ = now;
        }
        {
            geometry_msgs::msg::Twist can_msg;
            can_msg.linear.x = static_cast<double>(speed_command);
            can_msg.linear.y = static_cast<double>(acceleration_step_command);
            can_msg.linear.z = static_cast<double>(deceleration_step_command);
            can_msg.angular.z = static_cast<double>(angle_command);
            can_cmd_debug_pub_->publish(can_msg);
        }
        agv_info_.speed_command = speed_command;
        agv_info_.steer_command = angle_command;
        // 发送控制can指令
        frame.can_id = 0x201;
        frame.can_dlc = 8;
        if (charging_requested_.load(std::memory_order_relaxed) ||
            is_charging_mode_.load(std::memory_order_relaxed)) {
            // 收到充电请求或处于充电模式中，强制拦截所有控制指令，确保速度转向为0、全部使能断掉、抱闸锁定！
            frame.data[0] = 0;
            frame.data[1] = 0;
            frame.data[2] = 0;
            frame.data[3] = 0;
            if (charging_requested_.load(std::memory_order_relaxed) &&
                !is_battery_full_.load(std::memory_order_relaxed) &&
                !is_charge_fault_.load(std::memory_order_relaxed)) {
                frame.data[4] = 0b00100001; // 处于充电请求/充电维系状态，持续保持 Bit5=1
            } else {
                frame.data[4] = 0b00000001; // 停止充电、充满或故障，Bit5=0，使能断开保持抱闸
            }
            frame.data[5] = 0;
            frame.data[6] = 0;
            frame.data[7] = 0;
            send_queue_->setLatestControlFrame(frame);
            return;
        }

        frame.data[0] = agv_info_.speed_command & 0xff;
        frame.data[1] = agv_info_.speed_command >> 8;
        frame.data[2] = agv_info_.steer_command & 0xff;
        frame.data[3] = agv_info_.steer_command >> 8;
        frame.data[4] = 0b00011011;
        frame.data[5] = acceleration_step_command;
        frame.data[6] = deceleration_step_command;
        frame.data[7] = 0x00;


        // if (agv_info_.steer_enable == 0 || agv_info_.drive_enable == 0){
        //     RCLCPP_INFO_STREAM(node_->get_logger(),
        //     "转向和驱动使能" << agv_info_.enable);
        //     frame.data[4] = 0b00001011;
        //     frame.data[0] = 0;
        //     frame.data[1] = 0;
        //     frame.data[2] = 0;
        //     frame.data[3] = 0;
        // }
        // if (agv_info_.drive_enable == 1 && agv_info_.speed_command < 1 && agv_info_.enable == 1){
        //     RCLCPP_INFO_STREAM(node_->get_logger(),
        //     "抱闸");
        //     frame.data[4] = 0b00001011;
        // }
        // else if (agv_info_.steer_enable == 1 && agv_info_.drive_enable == 1 && agv_info_.speed_command != 0){
        //     RCLCPP_INFO_STREAM(node_->get_logger(),
        //     "释放抱闸");
        //     frame.data[4] = 0b00011011;
        // }
        
        // 0x201 is stateful. Replace the latest frame instead of appending stale controls to FIFO.
        send_queue_->setLatestControlFrame(frame);

        // 用于手动切换自动模式后完成切换，这个帧有必要一直发吗？
        // 怀疑是想加语音帧加错了，待验证
        const bool should_send_engage =
          (now - last_engage_frame_time_).nanoseconds() >=
          static_cast<int64_t>(engage_frame_period_ms_) * 1000000LL;
        if (should_send_engage) {
            struct can_frame engage_frame = make_frame(0x301);
            engage_frame.data[2] = 0x02;
            send_frames.push_back(engage_frame);
            last_engage_frame_time_ = now;
        }

        // 添加到队列
        if (!send_frames.empty()) {
            send_queue_->push(send_frames);
        }
        // ULONG result = VCI_Transmit(
        //     gDevType, 
        //     gDevIdx, 
        //     0,                      // 0=CAN0
        //     &send_frames[0],     // 【关键】直接传入 vector 的数据指针，等价于 
        //     static_cast<UINT>(send_frames.size()) // 发送帧的数量
        // );
        
        // // 3. 检查返回值
        // if (result == 1) {
        //     RCLCPP_INFO(node_->get_logger(), "Publishing控制指令...  ");
        // } else {
        //     RCLCPP_INFO(node_->get_logger(), "Publishing控制指令失败...  ");
        // }
        // 日志：时间戳, 原始速度指令, 转向指令, CAN速度指令, CAN转向指令
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(6)
            << now.seconds() << ","          // Unix 时间戳（秒.纳秒）
            << velocity << ","
            << msg->lateral.steering_tire_angle << ","
            << speed_command << ","
            << angle_command;
        log_buffer_.push_back(oss.str());

        // 缓冲区满 1000 条时批量写入
        if (log_buffer_.size() >= BUFFER_FLUSH_SIZE) {
            flushLogBuffer();
        }
    }

      void CanReceiver::call_engage_service_async(bool engage){
        RCLCPP_INFO_STREAM(node_->get_logger(),
            "开始调用engage服务...");
        
        // 检查服务是否可用（快速检查）
        if (!engage_client_->wait_for_service(std::chrono::milliseconds(100))) {
            RCLCPP_WARN(node_->get_logger(), "Engage服务暂时不可用");
            agv_info_.operate_mode.store(engage ? 0 : 1, std::memory_order_relaxed);
            return;
        }
        
        // 创建请求
        auto request = std::make_shared<tier4_external_api_msgs::srv::Engage::Request>();
        request->engage = engage;

        RCLCPP_INFO_STREAM(node_->get_logger(),
            "Calling engage service with: " << (engage ? "true" : "false"));  // 修复运算符优先级问题

        // 异步发送请求，使用回调处理响应（不会阻塞CAN解析线程）
        engage_client_->async_send_request(
            request,
            [this, engage](rclcpp::Client<tier4_external_api_msgs::srv::Engage>::SharedFuture future) {
                this->handle_engage_response(future, engage);
            }
        );
    }
    
    void CanReceiver::handle_engage_response(rclcpp::Client<tier4_external_api_msgs::srv::Engage>::SharedFuture future, bool expected_engage) {
        try {
            auto response = future.get();
            if(response->status.code == tier4_external_api_msgs::msg::ResponseStatus::SUCCESS){
                RCLCPP_INFO_STREAM(node_->get_logger(),
                    "Service /api/autoware/set/engage call successed!");
            } else {
                RCLCPP_INFO_STREAM(node_->get_logger(),
                    "Service /api/autoware/set/engage call failed with code: " << 
                    response->status.code << " message: " << response->status.message.c_str());
                agv_info_.operate_mode.store(expected_engage ? 0 : 1, std::memory_order_relaxed);
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR_STREAM(node_->get_logger(),
                "Service /api/autoware/set/engage call exception: " << e.what());
            agv_info_.operate_mode.store(expected_engage ? 0 : 1, std::memory_order_relaxed);
        }
    }

    void CanReceiver::call_engage_service(bool engage){
        RCLCPP_INFO_STREAM(node_->get_logger(),
            "开始调用engage服务...");
        // 等待服务可用
        if (!engage_client_->wait_for_service(std::chrono::duration<double>(engage_srv_wait_timeout_))){
            RCLCPP_INFO_STREAM(node_->get_logger(),
            "Service /api/autoware/set/engage not available after " << engage_srv_wait_timeout_ <<  "seconds");
            return;
        }

        // 创建请求
        auto request = std::make_shared<tier4_external_api_msgs::srv::Engage::Request>();
        request->engage = engage;

        RCLCPP_INFO_STREAM(node_->get_logger(),
            "Calling engage service with: " << (engage ? "true" : "false"));

        // 发送异步请求并处理响应
        auto future = engage_client_->async_send_request(request);

        // 处理响应
        auto response = future.get();
        if(response->status.code == tier4_external_api_msgs::msg::ResponseStatus::SUCCESS){
            RCLCPP_INFO_STREAM(node_->get_logger(),
            "Service /api/autoware/set/engage call successed!");
        }else{
            RCLCPP_INFO_STREAM(node_->get_logger(),
            "Service /api/autoware/set/engage call failed with code: " << response->status.code << "message: " << response->status.message.c_str());
        }


        

    }



    // 将 int32_t 转换为 4 字节的大端序十六进制数组
    void CanReceiver::decimalToHexBytes(int32_t value, uint8_t bytes[4])
    {
        bytes[0] = (value >> 24) & 0xFF;
        bytes[1] = (value >> 16) & 0xFF;
        bytes[2] = (value >> 8) & 0xFF;
        bytes[3] = value & 0xFF;
    }

    // 十进制转十六进制字符串（带前缀 0x）
    std::string CanReceiver::decimalToHexString(int32_t value)
    {
        std::stringstream ss;
        ss << "0x" << std::setfill('0') << std::setw(8) << std::hex << (static_cast<uint32_t>(value));
        return ss.str();
    }
    /// @brief 将两个字节转换为一个16位的十进制数。输入:十进制数,表示高八位和低八位
    /// @param high 高8位的整数
    /// @param low 低8位的整数
    /// @return 返回转换后的16位十进制数
    int CanReceiver::toDecimal(int high, int low)
    {
        std::string hi, lo;
        int result;

        // 十进制转化为二进制
        for (int i = 7; i >= 0; i--)
        {
            hi += std::to_string(((high >> i) & 1));
        }

        for (int j = 7; j >= 0; j--)
        {
            lo += std::to_string(((low >> j) & 1));
        }

        std::bitset<16> binaryData(hi + lo);

        if (binaryData[15] == 1)
        {
            binaryData.flip();
            result = std::stoi(binaryData.to_string(), nullptr, 2);
            result = -(result + 1);
        }
        else
        {
            result = std::stoi(binaryData.to_string(), nullptr, 2);
        }

        return result;
    }

    void CanReceiver::CreateSafetyFrame() {
        std::lock_guard<std::mutex> lock(safe_frame_mutex_);
        // 构造安全报文 - 速度为0，转角为0，抱闸
        safe_frame.can_id = 0x201;
        safe_frame.can_dlc = 8;

        safe_frame.data[0] = 0;
        safe_frame.data[1] = 0;
        safe_frame.data[2] = 0;
        safe_frame.data[3] = 0;
        safe_frame.data[4] = 0b10000000; // 抱闸状态
        safe_frame.data[5] = static_cast<uint8_t>(
          default_acceleration_step_command_.load(std::memory_order_relaxed));
        safe_frame.data[6] = static_cast<uint8_t>(
          default_deceleration_step_command_.load(std::memory_order_relaxed));
        safe_frame.data[7] = 0;
    }

    rcl_interfaces::msg::SetParametersResult CanReceiver::onCalibrationParameters(
      const std::vector<rclcpp::Parameter> & parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        for (const auto & parameter : parameters) {
            const auto & name = parameter.get_name();
            if (name != "default_acceleration_step_command" &&
                name != "default_deceleration_step_command") {
                continue;
            }
            if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
                result.successful = false;
                result.reason = name + " must be an integer";
                return result;
            }
            const int64_t value = parameter.as_int();
            if (value < 1 || value > 255) {
                result.successful = false;
                result.reason = name + " must be in [1, 255]";
                return result;
            }
        }

        for (const auto & parameter : parameters) {
            if (parameter.get_name() == "default_acceleration_step_command") {
                default_acceleration_step_command_.store(
                  static_cast<int>(parameter.as_int()), std::memory_order_relaxed);
            } else if (parameter.get_name() == "default_deceleration_step_command") {
                default_deceleration_step_command_.store(
                  static_cast<int>(parameter.as_int()), std::memory_order_relaxed);
            }
        }
        CreateSafetyFrame();
        return result;
    }

    void CanReceiver::controlWatchdogCallback()
    {
        const int64_t age_ns =
          steady_now_ns() - last_control_steady_ns_.load(std::memory_order_relaxed);
        const int64_t age_ms = age_ns / 1000000LL;

        if (age_ms >= control_command_stop_timeout_ms_ &&
            !control_timeout_active_.exchange(true, std::memory_order_relaxed)) {
            can_frame safety_frame{};
            const bool is_full = is_battery_full_.load(std::memory_order_relaxed);
            const bool is_fault = is_charge_fault_.load(std::memory_order_relaxed);
            const bool req = charging_requested_.load(std::memory_order_relaxed);
            const bool in_charge = is_charging_mode_.load(std::memory_order_relaxed);

            safety_frame.can_id = 0x201;
            safety_frame.can_dlc = 8;
            safety_frame.data[0] = 0;
            safety_frame.data[1] = 0;
            safety_frame.data[2] = 0;
            safety_frame.data[3] = 0;
            safety_frame.data[5] = 0;
            safety_frame.data[6] = 0;
            safety_frame.data[7] = 0;

            if (req && !is_full && !is_fault) {
                // 处于充电请求/充电维系状态，持续保持 Bit5=1，使能全断，抱闸锁定
                safety_frame.data[4] = 0b00100001;
            } else if (req || in_charge) {
                // 停止充电、充满或故障时，Bit5=0，使能全断，抱闸锁定
                safety_frame.data[4] = 0b00000001;
            } else {
                std::lock_guard<std::mutex> lock(safe_frame_mutex_);
                safety_frame = safe_frame;
                if (is_full || is_fault) {
                    safety_frame.data[4] &= ~(1 << 5);
                }
            }
            send_queue_->setLatestControlFrame(safety_frame);
        }
    }

    const char* CanReceiver::getVoiceName(uint8_t voice_id)
    {
        switch (voice_id) {
            case 1:  return "无人驾驶请注意";
            case 2:  return "左转弯";
            case 3:  return "右转弯";
            case 4:  return "倒车请注意";
            case 5:  return "到达目标点";
            case 6:  return "开始充电";
            case 7:  return "结束充电";
            case 8:  return "车辆发生碰撞";
            case 9:  return "车辆急停";
            case 10: return "车辆通行请注意避让";
            case 13: return "挂钩";
            case 14: return "脱钩";
            case 17: return "电量低";
            case 18: return "交通管制中等待前车通过";
            case 19: return "启动无人驾驶";
            case 21: return "启动人工驾驶";
            case 23: return "车辆启动中请注意";
            case 24: return "需要满充校准电池电量";
            case 25: return "车辆已偏离行驶轨迹";
            case 26: return "车辆丢失导航";
            case 27: return "车辆已断网";
            case 29: return "滴滴喇叭声";
            default: return "自定义语音";
        }
    }

    bool CanReceiver::isVoiceActive(const rclcpp::Time & now)
    {
        if (current_playing_voice_id_ == 0) {
            return false;
        }
        const auto elapsed_ms = (now - voice_play_start_time_).nanoseconds() / 1000000LL;
        // 1. 最短播报保护时长内，绝对禁止打断，确保语音完整播报
        if (elapsed_ms < min_voice_duration_ms_) {
            return true;
        }
        // 2. 超时保护时长到期，强制恢复空闲，防止底盘状态异常锁死
        if (elapsed_ms >= max_voice_duration_ms_) {
            return false;
        }
        // 3. 超出最短保护时长后，依据 0x381 底盘反馈是否仍在播报中
        if (is_voice_playing_.load(std::memory_order_relaxed)) {
            return true;
        }
        // 4. 底盘反馈已播报完成且已满足最短播放时长
        return false;
    }

    uint8_t CanReceiver::selectNextVoiceId(const rclcpp::Time & now)
    {
        const int64_t now_ns = now.nanoseconds();

        // 优先级 1: 障碍物（最高优先级：10 车辆靠近避让, 9 行人急停）
        const uint8_t obs_voice = pending_obstacle_voice_.load(std::memory_order_relaxed);
        if (obs_voice != 0 && (now_ns - last_obstacle_time_ns_.load(std::memory_order_relaxed)) < 1000000000LL) {
            return obs_voice;
        }

        // 优先级 2: 控制语音中的倒车语音（4 倒车请注意）
        // 倒车属于车辆主动运动安全警示，倒车状态下倒车语音优先于到达目标点
        const uint8_t ctrl_voice = pending_control_voice_.load(std::memory_order_relaxed);
        const bool is_ctrl_voice_valid = (ctrl_voice != 0 &&
            (now_ns - last_control_voice_time_ns_.load(std::memory_order_relaxed)) < 1000000000LL);
        if (is_ctrl_voice_valid && ctrl_voice == 4) {
            return 4;
        }

        // 优先级 3: 到达目标点 (5) - 单次事件播报
        if (is_arrived_destination_.load(std::memory_order_relaxed) &&
            !arrival_voice_played_.load(std::memory_order_relaxed)) {
            return 5;
        }

        // 优先级 4: 控制语音中的转向语音（2 左转, 3 右转）
        if (is_ctrl_voice_valid) {
            return ctrl_voice;
        }

        // 优先级 5: 低电量报警 (17)
        if (is_low_battery_.load(std::memory_order_relaxed)) {
            return 17;
        }

        // 优先级 6: 空闲巡检（1 无人驾驶请注意）
        if (agv_info_.operate_mode.load(std::memory_order_relaxed) == 1) {
            const double patrol_elapsed = (now - last_patrol_voice_time_).seconds();
            if (patrol_elapsed >= 5.0) {
                return 1;
            }
        }

        return 0;
    }

    struct can_frame CanReceiver::assemble0x401(const rclcpp::Time & now)
    {
        struct can_frame frame = make_frame(0x401);

        // 1. 灯光信号
        if (left_turn_signal_.load(std::memory_order_relaxed)) {
            frame.data[0] |= (1 << 0);
        }
        if (right_turn_signal_.load(std::memory_order_relaxed)) {
            frame.data[0] |= (1 << 1);
        }
        if (reverse_light_.load(std::memory_order_relaxed)) {
            frame.data[3] |= (1 << 1); // 倒车灯
        }

        // 2. 牵引销电机起升/下降状态
        frame.data[4] = hook_target_cmd_.load(std::memory_order_relaxed);

        // 3. 语音状态机守护：任何语音在播放中严禁打断
        {
            std::lock_guard<std::mutex> lock(voice_mutex_);
            const bool active = isVoiceActive(now);

            if (active) {
                // 当前语音正在播放：保持语音模块开启，保持当前语音编号，严禁被打断
                frame.data[0] |= (1 << 4);
                frame.data[2] = current_playing_voice_id_;
                is_voice_active_.store(true, std::memory_order_relaxed);
                active_voice_id_.store(current_playing_voice_id_, std::memory_order_relaxed);
            } else {
                // 当前语音已播放完毕或原本空闲
                if (current_playing_voice_id_ != 0) {
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "[0x401 语音完成] 语音编号 voice_id=%d (%s) 播报已顺利完成，恢复空闲状态",
                        current_playing_voice_id_, getVoiceName(current_playing_voice_id_));
                    current_playing_voice_id_ = 0;
                    last_voice_finish_time_ = now;
                    voice_started_playing_.store(false, std::memory_order_relaxed);
                    is_voice_active_.store(false, std::memory_order_relaxed);
                    active_voice_id_.store(0, std::memory_order_relaxed);
                }

                // 空闲状态：检查静音缓冲间隔后按优先级选出下一条要播放的语音
                const int64_t gap_ms = (now - last_voice_finish_time_).nanoseconds() / 1000000LL;
                if (gap_ms >= voice_post_finish_gap_ms_) {
                    const uint8_t next_voice = selectNextVoiceId(now);
                    if (next_voice != 0) {
                        current_playing_voice_id_ = next_voice;
                        voice_play_start_time_ = now;
                        voice_started_playing_.store(false, std::memory_order_relaxed);
                        if (next_voice == 1) {
                            last_patrol_voice_time_ = now;
                        } else if (next_voice == 5) {
                            // 到达目标点属于单次触发事件语音，一旦触发立即消费并标记已播放
                            is_arrived_destination_.store(false, std::memory_order_relaxed);
                            arrival_voice_played_.store(true, std::memory_order_relaxed);
                        }
                        frame.data[0] |= (1 << 4);
                        frame.data[2] = next_voice;
                        is_voice_active_.store(true, std::memory_order_relaxed);
                        active_voice_id_.store(next_voice, std::memory_order_relaxed);
                        RCLCPP_INFO(
                            node_->get_logger(),
                            "[0x401 语音触发] 开始播报语音 voice_id=%d (%s)，播放期间任何语音均不能被打断",
                            next_voice, getVoiceName(next_voice));
                    } else {
                        frame.data[0] &= ~(1 << 4);
                        frame.data[2] = 0;
                        is_voice_active_.store(false, std::memory_order_relaxed);
                        active_voice_id_.store(0, std::memory_order_relaxed);
                    }
                } else {
                    frame.data[0] &= ~(1 << 4);
                    frame.data[2] = 0;
                    is_voice_active_.store(false, std::memory_order_relaxed);
                    active_voice_id_.store(0, std::memory_order_relaxed);
                }
            }
        }

        return frame;
    }

    uint8_t CanReceiver::getCurrentDesiredVoiceId() const {
        const auto now = node_->get_clock()->now();
        const int64_t now_ns = now.nanoseconds();

        const uint8_t obs_voice = pending_obstacle_voice_.load(std::memory_order_relaxed);
        if (obs_voice != 0 && (now_ns - last_obstacle_time_ns_.load(std::memory_order_relaxed)) < 1000000000LL) {
            return obs_voice;
        }

        const uint8_t ctrl_voice = pending_control_voice_.load(std::memory_order_relaxed);
        const bool is_ctrl_voice_valid = (ctrl_voice != 0 &&
            (now_ns - last_control_voice_time_ns_.load(std::memory_order_relaxed)) < 1000000000LL);
        if (is_ctrl_voice_valid && ctrl_voice == 4) {
            return 4;
        }

        if (is_arrived_destination_.load(std::memory_order_relaxed) &&
            !arrival_voice_played_.load(std::memory_order_relaxed)) {
            return 5;
        }

        if (is_ctrl_voice_valid) {
            return ctrl_voice;
        }

        if (is_low_battery_.load(std::memory_order_relaxed)) {
            return 17;
        }

        return 0;
    }

    bool CanReceiver::hasOtherVoiceToBroadcast() const {
        return getCurrentDesiredVoiceId() != 0;
    }

    void CanReceiver::sendSafetyFrameCallback() {
        const auto now = node_->get_clock()->now();
        struct can_frame voice_frame = assemble0x401(now);
        send_queue_->push({voice_frame});
    }


} // namespace can_driver
// ros2 bag record /autoware_orientation /sensing/gnss/rtk/nav_sat_fix /rtk_imu/data_raw
// ros2 run can_driver can_rtk_node
// candump can1 -t a > can_data.log 2>&1 &
// awk 'BEGIN{FS=":"} /can1  601/{a++} /can1  602/{b++} END{printf "601: %.1f Hz, 602: %.1f Hz\n", a/10, b/10}' <(timeout 10 candump can1)
// ros2 topic pub -r 1 /control/command/control_cmd autoware_control_msgs/msg/Control "
// stamp:
//   sec: 0
//   nanosec: 0
// lateral:
//   steering_tire_angle: 0
//   steering_tire_rotation_rate: 0.0
// longitudinal:
//   velocity: 0.1
//   acceleration: 0.5
//   jerk: 0.0
// "

// ros2 topic pub -1 /control/command/gear_cmd autoware_vehicle_msgs/msg/GearCommand "{stamp: {sec: 0, nanosec: 0}, command: 20}"
