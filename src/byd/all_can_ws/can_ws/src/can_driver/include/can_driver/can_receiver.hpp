/*
 * @Author: du.xiaoying1
 * @Date: 2025-08-12 17:22:59
 * @LastEditors: dxy
 * @LastEditTime: 2025-08-19 15:58:12
 * @FilePath: /qr_agv_0627_r/src/can_driver/include/can_driver/can_receiver.hpp
 * @Description:
 *
 * Copyright (c) 2025 by du.xiaoying1 , All Rights Reserved.
 */
// include/can_driver/can_receiver.hpp
#ifndef CAN_DRIVER__CAN_RECEIVER_HPP_
#define CAN_DRIVER__CAN_RECEIVER_HPP_
#include <condition_variable>
#include <cstdint>
#include <atomic>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>

#include <linux/can.h>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "ref_slam_interface/msg/battery_state.hpp"
#include "can_driver/can_send.hpp"
#include "autoware_control_msgs/msg/control.hpp"
#include "autoware_control_msgs/msg/safety_state.hpp"
#include "autoware_vehicle_msgs/msg/control_mode_report.hpp"
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#include "autoware_vehicle_msgs/msg/steering_report.hpp"
#include "autoware_vehicle_msgs/msg/velocity_report.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include "tier4_external_api_msgs/srv/engage.hpp"
#include "vda5050_interfaces/msg/agv_state.hpp"
#include "vda5050_interfaces/msg/error.hpp"
#include "autoware_system_msgs/msg/autoware_state.hpp"   // 实际消息头文件
#include "autoware_perception_msgs/msg/predicted_objects.hpp"

constexpr double kWheelbase = 1.1;
constexpr double kPi = 3.14159265358979323846;

using ref_slam_interface::msg::BatteryState;
using std::placeholders::_1;
using std::placeholders::_2;

struct AGVInfo
{
    int enable{0};
    int steer_enable{0};
    int drive_enable{0};
    int16_t speed_command{0};
    int16_t steer_command{0};
    std::atomic<int> operate_mode{0}; // 手动0/自动1
};

struct BatteryInfo
{
    int charge_status{0};
    int charge_allowed{0};
    int discharge_allowed{0};
    double battery_level{0.0};
    double total_voltage{0.0};
    double total_current{0.0};
};

// 双轮差速
namespace can_driver
{
    extern std::shared_ptr<CanSend> send_queue_;
    extern std::atomic<uint8_t> hook_target_cmd_;
   
    class CanReceiver 
    {

    public:
        CanReceiver(std::shared_ptr<rclcpp::Node> node);
        ~CanReceiver();

        rclcpp::Publisher<autoware_vehicle_msgs::msg::SteeringReport>::SharedPtr
        getSteeringPub() const
        {
            return steering_publisher_;
        }
        rclcpp::Publisher<autoware_vehicle_msgs::msg::VelocityReport>::SharedPtr
        getVelocityPub() const
        {
            return velocity_publisher_;
        }

        rclcpp::Publisher<autoware_vehicle_msgs::msg::ControlModeReport>::SharedPtr
        getControlModePub() const
        {
            return control_mode_publisher_;
        }
        rclcpp::Publisher<autoware_vehicle_msgs::msg::ControlModeReport>::SharedPtr
        getQaaControlModePub() const
        {
            return qaa_control_mode_publisher_;
        }
      
        /**
         * @brief 初始化 CAN 接收器，创建并绑定 socket。
         *
         * @param interface_name 要监听的 CAN 接口名称 (如 "can0", "can1")
         * @param[out] socket_handle 初始化成功的 socket 文件描述符。如果失败，其值未定义。
         * @return true 初始化成功
         * @return false 初始化失败
         */
        // bool initialize(const std::string &interface_name, int &socket_handle);
        // void stop();
        bool isRunning() const;
        void receiveTask(int handle, const std::string &interface_name);
        bool setCanFilter(int socket, const std::vector<uint32_t> &accept_ids, bool is_extended = false);

        std::string decimalToHexString(int32_t value);
        void decimalToHexBytes(int32_t value, uint8_t bytes[4]);
        int toDecimal(int high, int low);
        // 速度和距离系数默认值都是1.0
        double speed_Scale_para = 1.0008;
        double distance_Scale_para = 1.0;

        int speed_upper_bound_; // 舵轮转动线速度上限
        double wheel_distance_;
        double engage_srv_wait_timeout_; 
        double engage_srv_call_timeout_;

    private:
            // 记录 0x181 报文相关
std::string record_file_path_ = "/home/nvidia/autoware/log/can_data/0x181_records.csv"; // 可配置
std::ofstream record_file_;
std::queue<std::string> record_queue_;
std::mutex record_queue_mutex_;
std::condition_variable record_cv_;
std::thread record_write_thread_;
std::atomic<bool> record_running_{false};

void initRecording();          // 启动时检查裁剪，启动写线程
void writeRecordToFile();      // 写线程函数
void pushRecord(const can_frame &frame, double angle, double speed);
        // --- 速度日志记录相关 ---
        std::string log_file_path_ = "/home/nvidia/autoware/log/can_data/velocity_command_log.csv";
        std::ofstream log_file_;
        std::vector<std::string> log_buffer_;
        int log_line_count_ = 0;
        static constexpr size_t BUFFER_FLUSH_SIZE = 5000000;
        static constexpr int MAX_LOG_LINES = 10000000;

        void flushLogBuffer();
        void truncateLogFile();
        void openLogFile();   // 仅在构造时调用一次
        rclcpp::Time last_control_time_;
        std::atomic<bool> running_{false};

        rclcpp::Publisher<autoware_vehicle_msgs::msg::SteeringReport>::SharedPtr steering_publisher_;
        rclcpp::Publisher<autoware_vehicle_msgs::msg::VelocityReport>::SharedPtr velocity_publisher_;
        rclcpp::Publisher<autoware_vehicle_msgs::msg::ControlModeReport>::SharedPtr control_mode_publisher_;
        rclcpp::Publisher<autoware_vehicle_msgs::msg::ControlModeReport>::SharedPtr qaa_control_mode_publisher_;
        rclcpp::Publisher<autoware_vehicle_msgs::msg::GearReport>::SharedPtr gear_report_publisher_;
        rclcpp::Publisher<ref_slam_interface::msg::BatteryState>::SharedPtr battery_publisher_;
        rclcpp::Publisher<vda5050_interfaces::msg::Error>::SharedPtr error_publisher_;
        // linear: velocity(m/s), acceleration(m/s^2), jerk(m/s^3)
        // angular.y=steering_rotation_rate(rad/s), angular.z=steering_angle(rad)
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr control_cmd_debug_pub_;
        // linear.x=speed_command(mm/s), angular.z=angle_command(0.01deg)
        // linear.y=Byte5 acceleration step, linear.z=Byte6 deceleration step
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr can_cmd_debug_pub_;


        rclcpp::Subscription<autoware_system_msgs::msg::AutowareState>::SharedPtr agv_state_subscript_;
        rclcpp::Subscription<autoware_control_msgs::msg::Control>::SharedPtr control_subscript_;
        rclcpp::Subscription<autoware_vehicle_msgs::msg::GearCommand>::SharedPtr gear_subscript_;
        rclcpp::Subscription<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr predicted_objects_subscript_;
        // engage 客户端
        rclcpp::Client<tier4_external_api_msgs::srv::Engage>::SharedPtr engage_client_;
        void agv_state_callback(const autoware_system_msgs::msg::AutowareState::ConstSharedPtr msg);
        void control_cmd_callback(const autoware_control_msgs::msg::Control::ConstSharedPtr msg);
        void gear_cmd_callback(const autoware_vehicle_msgs::msg::GearCommand::ConstSharedPtr msg);
        void publishGearStatus(uint8_t report);
        // can_receiver.hpp
        void predicted_objects_callback(const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr msg);
        void sendSafetyFrameCallback();
        uint8_t getCurrentDesiredVoiceId() const;
        bool hasOtherVoiceToBroadcast() const;
        void CreateSafetyFrame();
        void controlWatchdogCallback();
        rcl_interfaces::msg::SetParametersResult onCalibrationParameters(
          const std::vector<rclcpp::Parameter> & parameters);

        // 0x401 报文组装与语音状态机管理
        struct can_frame assemble0x401(const rclcpp::Time & now);
        bool isVoiceActive(const rclcpp::Time & now);
        uint8_t selectNextVoiceId(const rclcpp::Time & now);
        static const char* getVoiceName(uint8_t voice_id);

        // engage_调用服务
        void call_engage_service(bool engage);
        void call_engage_service_async(bool engage);

        void handle_engage_response(rclcpp::Client<tier4_external_api_msgs::srv::Engage>::SharedFuture future, bool expected_engage);
        
        

        AGVInfo agv_info_;

        BatteryInfo battery_info_;


        double current_angle_ = 0;
        std::shared_ptr<rclcpp::Node> node_;
        // 每1分钟只向cu发送一次前进和自动驾驶的语音播报，防止其他语音被淹没
        struct can_frame voice_frame{}; 
        struct can_frame safe_frame{};
        std::mutex safe_frame_mutex_;
        rclcpp::TimerBase::SharedPtr safety_timer_;
        rclcpp::TimerBase::SharedPtr control_watchdog_timer_;
        int gear = 1;
        uint8_t current_gear_report_ =
          autoware_vehicle_msgs::msg::GearReport::DRIVE;
        rclcpp::Time last_control_cmd_log_time_{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_can_cmd_log_time_{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_voice_frame_time_{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_engage_frame_time_{0, 0, RCL_ROS_TIME};
        rclcpp::Time voice_play_start_time_{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_voice_finish_time_{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_patrol_voice_time_{0, 0, RCL_ROS_TIME};
        int voice_frame_period_ms_{3000};  // 默认由 200 改为 3000
        int min_voice_duration_ms_{2500};  // 任何语音播报最短保护时长，期间绝对不打断
        int max_voice_duration_ms_{8000};  // 语音播报最大超时保护
        int voice_post_finish_gap_ms_{300}; // 语音播报完成后的最小静音间隙
        uint8_t last_voice_id_{0};         // 记录上一次下发的语音编号
        uint8_t current_playing_voice_id_{0}; // 当前处于有效播放状态的语音编号
        std::mutex voice_mutex_;           // 保证多线程回调下语音状态机线程安全
        std::atomic<bool> is_voice_playing_{false};          // 0x381 BYTE2: 1为语音播报中
        std::atomic<bool> voice_started_playing_{false};     // 0x381 监测：记录当前语音是否已收到开始播报反馈
        std::atomic<uint8_t> last_0x381_byte2_{0xFF};        // 记录上一次0x381 Byte2，用于变化检测日志
        int voice_status_bit_mask_{0x01};                    // 0x381 Byte2 语音状态掩码，协议规定为bit0(0x01)为播报中
        std::atomic<uint8_t> pending_obstacle_voice_{0};     // 障碍物语音编号 (9: 行人, 10: 车辆)
        std::atomic<int64_t> last_obstacle_time_ns_{0};       // 障碍物语音时间戳
        std::atomic<uint8_t> pending_control_voice_{0};      // 控制语音编号 (2: 左转, 3: 右转, 4: 倒车)
        std::atomic<int64_t> last_control_voice_time_ns_{0};  // 控制语音时间戳
        std::atomic<bool> is_arrived_destination_{false};     // 到达目标点待播报标志 (5)
        std::atomic<bool> arrival_voice_played_{false};        // 到达目标点语音已播报标志（单次触发保护）
        std::atomic<bool> is_low_battery_{false};             // 低电量报警 (17)
        std::atomic<bool> left_turn_signal_{false};          // 左转向灯
        std::atomic<bool> right_turn_signal_{false};         // 右转向灯
        std::atomic<bool> reverse_light_{false};             // 倒车灯
        int engage_frame_period_ms_{500};
        int control_frame_period_ms_{20};
        int control_command_warn_timeout_ms_{60};
        int control_command_stop_timeout_ms_{100};
        std::atomic<int64_t> last_control_steady_ns_{0};
        std::atomic<bool> control_timeout_active_{false};
        bool use_dynamic_acceleration_steps_{false};
        double control_cycle_sec_{0.02};
        std::atomic<int> default_acceleration_step_command_{10};
        std::atomic<int> default_deceleration_step_command_{10};
        double acceleration_step_counts_per_mps2_{0.0};
        double deceleration_step_counts_per_mps2_{0.0};
        double speed_command_scale_forward_{1000.0};
        double speed_command_scale_reverse_{1000.0};
        double speed_command_offset_forward_{0.0};
        double speed_command_offset_reverse_{0.0};
        double steering_command_scale_left_{5729.5779513082325};
        double steering_command_scale_right_{5729.5779513082325};
        double steering_command_offset_{0.0};
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
          calibration_parameter_callback_;
    };

} // namespace can_driver
extern std::atomic<int> hook;

#endif // CAN_DRIVER__CAN_RECEIVER_HPP_
