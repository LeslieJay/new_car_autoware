/************************************** File Info ****************************************
* @file:       control_agv_battery.cpp                                                                     
* @author:     刘鸿彬                                                              
* @date:       2024-11-12                                         
* @version:    V0.0                                                                              
* @brief:      AGV电池控制类
******************************************************************************************/
# include "control_agv_battery.h"


/*****************************************************************************************
* @brief:      类的构造函数，用于实例化电池控制客户端以及初始化部分参数
* @param:      &battery_messages : 电池数据结构体地址
* @author:     刘鸿彬
* @date:       2024-11-12
* @version:    V0.0
******************************************************************************************/
AGVBatteryControl::AGVBatteryControl(AGVBone agv_bone):
    battery_listener_(agv_bone.agv_battery_listener),
    instant_action_listener(agv_bone.agv_instant_action_listener),
    agv_data_publish_(agv_bone.agv_data_publish),
    node_(agv_bone.agv_all_nodes),
    flag_finish_(false),
    flag_cancelled_(false)
    {
    // 实例化充电相关请求（包含充电和放电）的客户端
    request_charging_client_ = std::make_shared<RequestChargingClient>(agv_bone.agv_all_nodes);

    bool flag = request_charging_client_->connect_server(1, 1s);

    if(flag == false)
        RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "Initial connection to charging_client not ready (will connect during control)");

    // 初始化，客户端发送的控制数据，增加可读性
    start_charge = 1;
    stop_charge = 0;
}

bool AGVBatteryControl::get_flag_finish(){
    return flag_finish_;
}

bool AGVBatteryControl::get_flag_cancelled() const {
    return flag_cancelled_;
}

void AGVBatteryControl::set_flag_finish(bool flag){
    flag_finish_ = flag;
}
/*****************************************************************************************
* @brief:      该函数用于进行充电任务,启动充电任务之后等待RCS发布取消充电的命令，或者充满之后自动跳转
* @param:      无
* @return:     充满或RCS下发任务断开返回true，其他情况断开返回false
* @author:     刘鸿彬
* @date:       2024-11-12
* @version:    V0.0
******************************************************************************************/
bool AGVBatteryControl::isCancelRequested() const {
    if (!instant_action_listener) {
        return false;
    }
    auto interrupt_msg = instant_action_listener->get_interrupt_order_message();
    return (interrupt_msg.action_type == "cancelOrder" && interrupt_msg.action_status == "WAITING");
}

bool AGVBatteryControl::isStopChargeRequested() const {
    return (instant_action_listener && instant_action_listener->has_stop_charge_latched());
}

bool AGVBatteryControl::waitForServiceInterruptible(int max_wait_ms) {
    if (!request_charging_client_) {
        return false;
    }
    if (request_charging_client_->is_service_ready()) {
        return true;
    }
    const int step_ms = 100;
    for (int elapsed = 0; elapsed < max_wait_ms && rclcpp::ok(); elapsed += step_ms) {
        if (isCancelRequested() || isStopChargeRequested()) {
            return false;
        }
        if (request_charging_client_->wait_for_service_ready(std::chrono::milliseconds(step_ms))) {
            return true;
        }
    }
    return request_charging_client_->is_service_ready();
}

bool AGVBatteryControl::performStopCharge(bool allow_cancel_abort) {
    if (!request_charging_client_ ||
        (!request_charging_client_->is_service_ready() &&
         !request_charging_client_->wait_for_service_ready(std::chrono::milliseconds(1000)))) {
        RCLCPP_WARN(rclcpp::get_logger("rclcpp"),
                    "停止充电时 /battery_control 服务未在线，按无硬件模式直接完成停止充电切换");
        if (agv_data_publish_) {
            agv_data_publish_->set_force_charging_false(true);
        }
        return true;
    }

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "向 can_ws 充电服务端发送 stop_charge 请求 (charging=0)...");
    auto cancel_future = request_charging_client_->send_request(stop_charge);
    bool ready = false;
    for (int i = 0; i < 400 && rclcpp::ok(); ++i) {
        if (cancel_future.future.wait_for(std::chrono::milliseconds(100)) == std::future_status::ready) {
            ready = true;
            break;
        }
        if (allow_cancel_abort && isCancelRequested()) {
            flag_cancelled_ = true;
            return false;
        }
    }

    if (!ready) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "等待充电服务端停止充电响应超时(40s)!");
        return false;
    }

    auto res = cancel_future.future.get();
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"),
                "充电服务端返回停止充电响应: battery_status=%d, charging_status=%d",
                res->battery_status, res->charging_status);
    if (res->battery_status != 0 || res->charging_status != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "充电服务端反馈未能退出充电模式!");
        return false;
    }

    // 确认 /battery 话题反馈已退出充电状态 (0x2A1 中 3 为充电；仅在 /battery 话题活跃时校验)
    if (battery_listener_ && battery_listener_->get_battery) {
        for (int i = 0; i < 30; ++i) {
            battery_messages_ = battery_listener_->get_battery_messages();
            if (battery_messages_.battery_status != 3) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        if (battery_messages_.battery_status == 3) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
                         "电池状态依然反馈充电中 (battery_status=3)，未能确认退出充电!");
            return false;
        }
    }

    if (agv_data_publish_) {
        agv_data_publish_->set_force_charging_false(true);
    }
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"),
                "底盘已确认退出充电模式 (battery_status=%d)!",
                static_cast<int>(battery_messages_.battery_status));
    return true;
}

bool AGVBatteryControl::control(){
    flag_finish_ = false;
    flag_cancelled_ = false;
    const auto enter_time = std::chrono::steady_clock::now();

    if (!instant_action_listener) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "instant_action_listener 为空，无法执行充电控制!");
        flag_finish_ = true;
        return false;
    }

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "已经进入充电模块，等待调度系统下发 start_charge 指令...");

    // 1、等待调度系统发来 instant_action = "start_charge"，同时保持对 stop_charge 与 cancelOrder 的即时响应
    int wait_time = 0;
    while (rclcpp::ok()) {
        if (instant_action_listener->has_start_charge_latched()) {
            instant_action_listener->clear_start_charge_latched();
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "成功捕获并消费 start_charge 动作指令!");
            if (agv_data_publish_) {
                agv_data_publish_->set_force_charging_false(false);
            }
            break;
        }

        if (isStopChargeRequested()) {
            instant_action_listener->clear_stop_charge_latched();
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "等待 start_charge 期间收到 stop_charge 指令，结束充电任务!");
            const bool stopped = performStopCharge(true);
            instant_action_listener->clear_charge_latches();
            if (agv_data_publish_) {
                agv_data_publish_->set_force_charging_false(true);
            }
            flag_finish_ = true;
            return stopped;
        }

        if (isCancelRequested()) {
            RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "等待 start_charge 期间收到 cancelOrder 指令，退出充电模块!");
            instant_action_listener->clear_charge_latches();
            if (agv_data_publish_) {
                agv_data_publish_->set_force_charging_false(true);
            }
            flag_cancelled_ = true;
            flag_finish_ = true;
            return false;
        }

        if (wait_time > 0 && wait_time % 5000 == 0) {
            RCLCPP_WARN(rclcpp::get_logger("rclcpp"),
                        "正在等待调度系统下发 start_charge 即时指令 (已等待 %d 秒)...", wait_time / 1000);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        wait_time += 100;
    }

    if (!rclcpp::ok()) {
        flag_finish_ = true;
        return false;
    }

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Instant action (start_charge) received in %d ms", wait_time);

    // 2、检测 /battery_control 充电服务是否在线（短超时且可被 stop_charge / cancelOrder 即时打断）
    const bool service_ready = waitForServiceInterruptible(1000);
    if (isCancelRequested()) {
        RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "检测充电服务期间收到 cancelOrder 指令，退出充电模块!");
        instant_action_listener->clear_charge_latches();
        if (agv_data_publish_) {
            agv_data_publish_->set_force_charging_false(true);
        }
        flag_cancelled_ = true;
        flag_finish_ = true;
        return false;
    }
    if (isStopChargeRequested()) {
        instant_action_listener->clear_stop_charge_latched();
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "检测充电服务期间收到 stop_charge 指令，结束充电任务!");
        const bool stopped = performStopCharge(true);
        instant_action_listener->clear_charge_latches();
        if (agv_data_publish_) {
            agv_data_publish_->set_force_charging_false(true);
        }
        flag_finish_ = true;
        return stopped;
    }

    // 2A、服务端未启动（如纯话题测试场景）：不报错不卡死，保持 CHARGE(RUNNING) 并等待 stop_charge / cancelOrder
    if (!service_ready) {
        RCLCPP_WARN(rclcpp::get_logger("rclcpp"),
                    "未检测到 /battery_control 充电服务端，按无硬件纯话题模式保持 CHARGE(RUNNING)，等待 stop_charge 或 cancelOrder...");
        while (rclcpp::ok()) {
            if (isCancelRequested()) {
                RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "无硬件充电模式期间收到 cancelOrder 指令，退出充电模块!");
                instant_action_listener->clear_charge_latches();
                if (agv_data_publish_) {
                    agv_data_publish_->set_force_charging_false(true);
                }
                flag_cancelled_ = true;
                flag_finish_ = true;
                return false;
            }
            if (isStopChargeRequested()) {
                instant_action_listener->clear_stop_charge_latched();
                RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "无硬件充电模式期间收到 stop_charge 指令，完成充电任务!");
                if (request_charging_client_ && request_charging_client_->is_service_ready()) {
                    const bool stopped = performStopCharge(true);
                    instant_action_listener->clear_charge_latches();
                    flag_finish_ = true;
                    return stopped;
                }
                instant_action_listener->clear_charge_latches();
                if (agv_data_publish_) {
                    agv_data_publish_->set_force_charging_false(true);
                }
                flag_finish_ = true;
                return true;
            }
            if (battery_listener_ && battery_listener_->get_battery) {
                battery_messages_ = battery_listener_->get_battery_messages();
                if (battery_messages_.battery_level >= 100.0 &&
                    battery_messages_.battery_status != 3 &&
                    battery_messages_.battery_status != 1) {
                    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Battery fully charged and exited charging mode!");
                    instant_action_listener->clear_charge_latches();
                    if (agv_data_publish_) {
                        agv_data_publish_->set_force_charging_false(true);
                    }
                    flag_finish_ = true;
                    return true;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        flag_finish_ = true;
        return false;
    }

    // 2B、服务端在线（实车 / CAN 服务模式）：确保自进入充电起已等待满 10 秒以避开导航尾帧 0x404 冲突
    const auto elapsed_since_enter = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - enter_time).count();
    if (elapsed_since_enter < 10000) {
        const long remaining_ms = 10000 - elapsed_since_enter;
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"),
                    "等待剩余 %ld ms 以确保底层导航驱动使能完全释放...", remaining_ms);
        for (long slept = 0; slept < remaining_ms && rclcpp::ok(); slept += 100) {
            if (isStopChargeRequested()) {
                instant_action_listener->clear_stop_charge_latched();
                RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "等待驱动释放期间收到 stop_charge 指令，执行停止充电!");
                const bool stopped = performStopCharge(true);
                instant_action_listener->clear_charge_latches();
                flag_finish_ = true;
                return stopped;
            }
            if (isCancelRequested()) {
                RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "等待驱动释放期间收到 cancelOrder 指令，退出充电模块!");
                instant_action_listener->clear_charge_latches();
                if (agv_data_publish_) {
                    agv_data_publish_->set_force_charging_false(true);
                }
                flag_cancelled_ = true;
                flag_finish_ = true;
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // 3、发送开始充电请求并等待底盘切换至充电状态（服务端内部最多重试 10 次 * 3s = 30s）
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "发送充电请求(start_charge=1)，等待底盘进入充电状态...");
    auto future_and_requestid = request_charging_client_->send_request(start_charge);
    bool start_ready = false;
    for (int i = 0; i < 400 && rclcpp::ok(); ++i) {
        if (future_and_requestid.future.wait_for(std::chrono::milliseconds(100)) == std::future_status::ready) {
            start_ready = true;
            break;
        }
        if (isCancelRequested()) {
            RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "等待进入充电模式期间收到 cancelOrder，停止充电并退出!");
            auto stop_future = request_charging_client_->send_request(stop_charge);
            stop_future.future.wait_for(std::chrono::seconds(5));
            instant_action_listener->clear_charge_latches();
            if (agv_data_publish_) {
                agv_data_publish_->set_force_charging_false(true);
            }
            flag_cancelled_ = true;
            flag_finish_ = true;
            return false;
        }
        if (isStopChargeRequested()) {
            instant_action_listener->clear_stop_charge_latched();
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "等待进入充电模式期间收到 stop_charge，执行停止充电!");
            const bool stopped = performStopCharge(false);
            instant_action_listener->clear_charge_latches();
            flag_finish_ = true;
            return stopped;
        }
    }

    if (!start_ready) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "等待充电服务端 start_charge 响应超时(40s)!");
        instant_action_listener->clear_charge_latches();
        flag_finish_ = true;
        return false;
    }

    auto result = future_and_requestid.future.get();
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "收到服务端响应: battery_status = %d, charging_status = %d",
                result->battery_status, result->charging_status);
    if (result->battery_status != 1 || result->charging_status != 1) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "底盘未能进入充电模式 (service 返回失败)!");
        instant_action_listener->clear_charge_latches();
        flag_finish_ = true;
        return false;
    }

    // 若 /battery 话题活跃，确认 /battery 状态也进入充电 (0x2A1: 3=充电；兼容旧接口 1)
    bool battery_entered = true;
    if (battery_listener_ && battery_listener_->get_battery) {
        battery_entered = false;
        for (int i = 0; i < 50 && rclcpp::ok(); ++i) {
            if (isCancelRequested()) {
                performStopCharge(false);
                instant_action_listener->clear_charge_latches();
                flag_cancelled_ = true;
                flag_finish_ = true;
                return false;
            }
            if (isStopChargeRequested()) {
                instant_action_listener->clear_stop_charge_latched();
                const bool stopped = performStopCharge(false);
                instant_action_listener->clear_charge_latches();
                flag_finish_ = true;
                return stopped;
            }
            battery_messages_ = battery_listener_->get_battery_messages();
            if (battery_messages_.battery_status == 3 || battery_messages_.battery_status == 1) {
                battery_entered = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    if (!battery_entered) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
                     "服务返回成功但 /battery 状态未进入充电 (battery_status=%d)，判定启动充电失败!",
                     static_cast<int>(battery_messages_.battery_status));
        instant_action_listener->clear_charge_latches();
        flag_finish_ = true;
        return false;
    }

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "底盘已成功进入充电状态 (battery_status=%d)!",
                static_cast<int>(battery_messages_.battery_status));
    if (agv_data_publish_) {
        agv_data_publish_->state_timer_callback();
    }

    // 4、持续监测充电状态：等待充满自动断开、RCS 下发 stop_charge 或 cancelOrder
    int log_counter = 0;
    while (rclcpp::ok()) {
        if (battery_listener_) {
            battery_messages_ = battery_listener_->get_battery_messages();
        }
        if (log_counter % 25 == 0) {
            std::cout << "充电状态中获取的电池电量 ：" << battery_messages_.battery_level
                      << "       电池状态：" << battery_messages_.battery_status << std::endl;
        }
        log_counter++;

        if (isCancelRequested()) {
            RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "充电期间收到 cancelOrder 指令，停止充电并退出...");
            performStopCharge(false);
            instant_action_listener->clear_charge_latches();
            flag_cancelled_ = true;
            flag_finish_ = true;
            return false;
        }

        if (battery_listener_ && battery_listener_->get_battery &&
            battery_messages_.battery_level >= 100.0 &&
            battery_messages_.battery_status != 3 &&
            battery_messages_.battery_status != 1) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Battery fully charged and exited charging mode!");
            instant_action_listener->clear_charge_latches();
            if (agv_data_publish_) {
                agv_data_publish_->set_force_charging_false(true);
            }
            flag_finish_ = true;
            return true;
        }

        if (isStopChargeRequested()) {
            instant_action_listener->clear_stop_charge_latched();
            const bool stopped = performStopCharge(true);
            instant_action_listener->clear_charge_latches();
            flag_finish_ = true;
            return stopped;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    flag_finish_ = true;
    return false;
}
    

