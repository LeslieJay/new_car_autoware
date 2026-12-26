/************************************** File Info ****************************************
* @file:       subscriber_instant_action.cpp                                                                     
* @author:     刘鸿彬                                                              
* @date:       2024-11-09                                         
* @version:    V0.0     
* @class:      订阅者                                                                         
* @brief:      AGV设备接受RCS即时操作话题的订阅端，订阅话题，解析消息
------------------------------------------------------------------------------------------
* @modified:   增加一个接收消息超时判断
* @date:       2024-11-09
* @version:    V0.1
* @description:当出现中断的情况时，接收到的数据不会更新，如果不处理，会影响后续的判断
* @note:        
******************************************************************************************/
// subscriber_instant_action.cpp
#include "subscriber_instant_action.h"
#include "subscriber_order.h"
#include "publishers_agv_state.h"
#include "client_request_charging.h"
#include <cmath>

/*****************************************************************************************
* @brief:      类的构造函数
* @author:     刘鸿彬
* @date:       2024-11-09
******************************************************************************************/
InstantActionsListener::InstantActionsListener(std::shared_ptr<rclcpp::Node> node)
    :node_(node),
    receive_new_actions_(false)
{

    RCLCPP_INFO(node_->get_logger(),"created a order subscriber");
    // 创建订阅方
    std::string SerialNumber = agv_config.serial_number;
    subscription_ = node_->create_subscription<AGVInstantActions>("uagv/v1/BYD/" + SerialNumber + "/instantActions",10,std::bind(&InstantActionsListener::instant_action_callback,this,std::placeholders::_1));
    // 创建定时器
    instant_action_timer_ = node_->create_wall_timer(std::chrono::seconds(10),std::bind(&InstantActionsListener::timer_callback, this));

    // 记录上一条消息的时间
    last_msg_time_ = std::chrono::steady_clock::now();

    // 初始化接收到消息为false
    receive_new_messages = false;

    // 初始化充电客户端
    request_charging_client_ = std::make_shared<RequestChargingClient>(node_);
}

void InstantActionsListener::set_charging_client(std::shared_ptr<RequestChargingClient> charging_client) {
    request_charging_client_ = charging_client;
}


/*****************************************************************************************
* @brief:      返回解析instantAction得到的所需数据
* @param:      无
* @return:     自定义结构体，包含目标位姿以及动作类型
* @author:     刘鸿彬
* @date:       2024-11-10
* @version:    V0.0
******************************************************************************************/
InstantActionMessages InstantActionsListener::get_instant_action_messages(){
    // 尝试获取互斥锁,离开作用域时，会自动调用unlock()释放互斥锁
    std::lock_guard<std::recursive_mutex> lock(data_mutex_);

    // 在回调函数中，先赋值给m_goal_node_x，然后在实际使用instant_action_messages的时候在赋值给他，能够减小每次回调都赋值给instant_action_messages，导致调用时要等的时间开销，但也很小，更多是代码设计习惯，用于区分内部状态和读取快照
    instant_action_messages.goal_x = m_goal_node_x;
    instant_action_messages.goal_y = m_goal_node_y;
    instant_action_messages.goal_theta = m_goal_node_theta;

    instant_action_messages.action_type = action_type;

    instant_action_messages.last_instant_action_order_id = last_action_id;

    receive_new_messages = false;
    

    return instant_action_messages;
    
}

/*****************************************************************************************
* @brief:      获取条件变量 messagesNotEmpty 的引用
* @param:      无
* @return:     条件变量的引用
* @author:     Assistant
* @date:       2024-12-XX
* @version:    V1.0
******************************************************************************************/
std::condition_variable& InstantActionsListener::get_messages_not_empty(){
    return messagesNotEmpty_;
}

/*****************************************************************************************
* @brief:      获取 receive_new_actions 标志
* @param:      无
* @return:     receive_new_actions 的值
* @author:     Assistant
* @date:       2024-12-XX
* @version:    V1.0
******************************************************************************************/
bool InstantActionsListener::get_receive_new_actions() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return receive_new_actions_;
}

/*****************************************************************************************
* @brief:      设置 receive_new_actions 标志
* @param:      value - 要设置的值
* @return:     无
* @author:     Assistant
* @date:       2024-12-XX
* @version:    V1.0
******************************************************************************************/
void InstantActionsListener::set_receive_new_actions(bool value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    receive_new_actions_ = value;
}

/*****************************************************************************************
* @brief:      获取 interrupt_order_message
* @param:      无
* @return:     interrupt_order_message 的副本
* @author:     Assistant
* @date:       2024-12-XX
* @version:    V1.0
******************************************************************************************/
InterruptOrderMessage InstantActionsListener::get_interrupt_order_message() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return interrupt_order_message_;
}

/*****************************************************************************************
* @brief:      更新 interrupt_order_message 的 action_status
* @param:      action_status - 新的状态值
* @return:     无
* @author:     Assistant
* @date:       2024-12-XX
* @version:    V1.0
******************************************************************************************/
void InstantActionsListener::update_interrupt_order_message_status(const std::string& action_status) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    interrupt_order_message_.action_status = action_status;
}

void InstantActionsListener::set_order_listener(std::shared_ptr<OrderListener> order_listener) {
    order_listener_ = order_listener;
}

void InstantActionsListener::set_data_publish(std::shared_ptr<AGVDataPublish> data_publish) {
    data_publish_ = data_publish;
}

bool InstantActionsListener::has_start_charge_latched() const {
    return start_charge_latched_.load();
}

void InstantActionsListener::clear_start_charge_latched() {
    start_charge_latched_.store(false);
}

bool InstantActionsListener::has_stop_charge_latched() const {
    return stop_charge_latched_.load();
}

void InstantActionsListener::clear_stop_charge_latched() {
    stop_charge_latched_.store(false);
}

void InstantActionsListener::clear_charge_latches() {
    start_charge_latched_.store(false);
    stop_charge_latched_.store(false);
    standalone_charge_active_.store(false);
    std::lock_guard<std::recursive_mutex> lock(data_mutex_);
    if (action_type == "start_charge" || action_type == "START_CHARGE" ||
        action_type == "stop_charge" || action_type == "STOP_CHARGE" ||
        action_type == "cancelOrder") {
        action_type = "no_message_received";
        last_action_id.clear();
        receive_new_messages = false;
    }
}

std::string InstantActionsListener::get_latched_charge_action_id() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return latched_charge_action_id_;
}

/*****************************************************************************************
* @brief:      从MQTT消息同步数据（用于纯MQTT模式）
* @param:      mqtt_instant_action_messages - MQTT解析后的消息
* @return:     无
* @author:     Assistant
* @date:       2024-11-20
* @version:    V0.0
* @note:       在纯MQTT模式下，ROS2订阅者不会收到消息，需要通过此方法手动同步
******************************************************************************************/
// void InstantActionsListener::update_from_mqtt(const AGVInstantActions &mqtt_instant_action_messages){

//     RCLCPP_INFO(node_->get_logger(), "正在同步MQTT消息到InstantActionsListener...");

//     try {
//         instant_action_callback(mqtt_instant_action_messages);
//         std::cout << "DEBUG: instant_action_callback() 调用成功" << std::endl;
//     } catch (const std::exception& e) {
//         std::cout << "DEBUG: instant_action_callback() 抛出异常: " << e.what() << std::endl;
//         RCLCPP_ERROR(node_->get_logger(), "instant_action_callback异常: %s", e.what());
//         return;
//     }

//     RCLCPP_INFO(node_->get_logger(), "✓ MQTT消息已同步到InstantActionsListener成功");
// }
void InstantActionsListener::update_from_mqtt(const AGVInstantActions &mqtt_instant_action_messages){
    RCLCPP_INFO(node_->get_logger(), "正在同步MQTT消息到InstantActionsListener...");

    std::cout << "\n===== AGVInstantActions Message =====" << std::endl;
    std::cout << "header_id: " << mqtt_instant_action_messages.header_id << std::endl;
    std::cout << "timestamp: " << mqtt_instant_action_messages.timestamp << std::endl;
    std::cout << "version: " << mqtt_instant_action_messages.version << std::endl;
    std::cout << "manufacturer: " << mqtt_instant_action_messages.manufacturer << std::endl;
    std::cout << "serial_number: " << mqtt_instant_action_messages.serial_number << std::endl;
    
    std::cout << "actions count: " << mqtt_instant_action_messages.actions.size() << std::endl;
    for (size_t i = 0; i < mqtt_instant_action_messages.actions.size(); ++i) {
        const auto &action = mqtt_instant_action_messages.actions[i];
        std::cout << "  Action[" << i << "]:" << std::endl;
        std::cout << "    action_type: " << action.action_type << std::endl;
        std::cout << "    action_id: " << action.action_id << std::endl;
        std::cout << "    action_description: " << action.action_description << std::endl;
        std::cout << "    blocking_type: " << action.blocking_type << std::endl;
        
        std::cout << "    action_parameters count: " << action.action_parameters.size() << std::endl;
        for (size_t j = 0; j < action.action_parameters.size(); ++j) {
            const auto &param = action.action_parameters[j];
            // 临时输出，避免编译错误（后续替换为 switch-case 解析 value）
            std::cout << "      Parameter[" << j << "]: key=" << param.key 
                      << ", value=<Value at " << &param.value << ">" << std::endl;
        }
    }
    std::cout << "=====================================\n" << std::endl;

    try {
        instant_action_callback(mqtt_instant_action_messages);
        std::cout << "DEBUG: instant_action_callback() 调用成功" << std::endl;
    } catch (const std::exception& e) {
        std::cout << "DEBUG: instant_action_callback() 抛出异常: " << e.what() << std::endl;
        RCLCPP_ERROR(node_->get_logger(), "instant_action_callback异常: %s", e.what());
        return;
    }

    RCLCPP_INFO(node_->get_logger(), "✓ MQTT消息已同步到InstantActionsListener成功");
}
// 订阅方回调函数
/*****************************************************************************************
* @brief:      订阅方回调函数,获取RCS发布的即时命令
* @param:      RCS发布的消息
* @return:     无
* @author:     刘鸿彬
* @date:       2024-11-10
* @version:    V0.0
******************************************************************************************/
void InstantActionsListener::set_connect_auto_running(bool running, bool finished_successfully) {
    std::lock_guard<std::recursive_mutex> lock(data_mutex_);
    connect_auto_running_.store(running);
    if (!running && finished_successfully) {
        last_connect_auto_finish_time_ = std::chrono::steady_clock::now();
        has_connect_auto_finish_record_ = true;
        last_connect_auto_x_ = m_goal_node_x;
        last_connect_auto_y_ = m_goal_node_y;
    }
}

void InstantActionsListener::instant_action_callback(const AGVInstantActions &msg){
    
    // 尝试获取互斥锁,离开作用域时，会自动调用unlock()释放互斥锁
    std::lock_guard<std::recursive_mutex> lock(data_mutex_);
    if (msg.actions.empty()) {
        RCLCPP_WARN(node_->get_logger(), "收到空的 instantActions 消息，忽略！");
        return;
    }
    // 接收到消息之后进行判断，剔除掉重复的数据
    if(receive_new_messages){
        // 旧消息的处理-重复的全局任务消息
        if (last_action_id  == msg.actions[0].action_id) {
            // 如果条件不满足，就不处理消息
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),"订阅到的消息为旧消息！");
            return;
        }
    }

    // 此处判断一下发来的是不是心跳，如果是心跳，则过滤
    if(msg.actions[0].action_type == "heartbeat_ack"){
        last_msg_time_ = std::chrono::steady_clock::now();
        RCLCPP_INFO(node_->get_logger(), "持续连接中！");
        return;
    }

    // 先解析本次消息类型，防止被忽略的消息提前污染 action_type / last_action_id
    const std::string incoming_action_type = msg.actions[0].action_type;
    ActionType action_type_convert = convertActionTypeOrThrow(incoming_action_type);

    // 防重入保护：当前已有活跃订单或正在执行/等待执行 connect_success_auto 时，
    // 直接忽略重复下发（即使 RCS 每次生成新 UUID），避免覆盖订单状态、触发 INITIALIZING 刷屏与 RUNNING/INITIALIZING 抖动
    if (action_type_convert == ActionType::CONNECT_SUCCESS_AUTO) {
        if ((order_listener_ && order_listener_->get_order) ||
            connect_auto_running_.load() ||
            action_type == "connect_success_auto") {
            last_msg_time_ = std::chrono::steady_clock::now();
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 2000,
                "忽略重复/并发的 connect_success_auto (action_id=%s): 当前已有活跃订单(get_order=%d)或正在执行 connect_success_auto(running=%d)",
                msg.actions[0].action_id.c_str(),
                (order_listener_ && order_listener_->get_order) ? 1 : 0,
                connect_auto_running_.load() ? 1 : 0);
            return;
        }
        // 完成防抖：刚成功完成同目标点的 connect_success_auto 后 3 秒内，忽略在途滞后的重复报文
        if (has_connect_auto_finish_record_ && msg.actions[0].action_parameters.size() >= 2) {
            auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - last_connect_auto_finish_time_).count();
            double px = msg.actions[0].action_parameters[0].value.number_value;
            double py = msg.actions[0].action_parameters[1].value.number_value;
            double target_dist = std::hypot(px - last_connect_auto_x_, py - last_connect_auto_y_);
            if (elapsed_ms < 3000 && target_dist < 0.5) {
                last_msg_time_ = std::chrono::steady_clock::now();
                RCLCPP_WARN_THROTTLE(
                    node_->get_logger(), *node_->get_clock(), 2000,
                    "忽略刚完成同目标点的滞后 connect_success_auto (action_id=%s, elapsed=%ldms, dist=%.2fm)",
                    msg.actions[0].action_id.c_str(), static_cast<long>(elapsed_ms), target_dist);
                return;
            }
        }
    }

    // 记录最近消息的action数据
    last_action_id  = msg.actions[0].action_id;

    // 数据解析
    action_type = incoming_action_type;

    // ========== 新增：循环内每次更新后输出 ==========
    std::cout << "Updated instant_action_messages_ info in loop: "
                << "action_type=" << msg.actions[0].action_type
                << std::endl;
    switch (action_type_convert) {

    case ActionType::CONNECT_SUCCESS_AUTO:

        if (msg.actions[0].action_parameters.size() < 3) {
            RCLCPP_ERROR(node_->get_logger(), "connect_success_auto 参数不足（需要 x, y, theta，实际=%zu），忽略！",
                msg.actions[0].action_parameters.size());
            action_type = "no_message_received";
            return;
        }

        RCLCPP_INFO(node_->get_logger(), "正在向最近节点位置移动！");

        connect_auto_running_.store(true);
        m_goal_node_x = msg.actions[0].action_parameters[0].value.number_value;
        m_goal_node_y = msg.actions[0].action_parameters[1].value.number_value;
        m_goal_node_theta = msg.actions[0].action_parameters[2].value.number_value;
        RCLCPP_INFO(node_->get_logger(), "前往最近目标点 x: %f,y: %f,theta: %f,", m_goal_node_x, m_goal_node_y, m_goal_node_theta);

        if (order_listener_) {
            ActionStates action_state;
            action_state.action_id = msg.actions[0].action_id;
            action_state.action_type = msg.actions[0].action_type;
            action_state.action_description = msg.actions[0].action_description;
            action_state.blocking_type = msg.actions[0].blocking_type;
            action_state.action_status = "INITIALIZING";

            order_listener_->set_instant_action_state(action_state);
        }

        if (data_publish_) {
            data_publish_->state_timer_callback();
        }
        break;

    case ActionType::CONNECT_FAIL_AUTO:

        RCLCPP_INFO(node_->get_logger(), "远离目标点！");
        break;

    case ActionType::AGV_ONLINE:

        RCLCPP_INFO(node_->get_logger(), "AGV上线成功！");
        
        // 从action_parameters中提取map_id
        for (const auto& param : msg.actions[0].action_parameters) {
            if (param.key == "map_id") {
                agv_config.agv_position.map_id = param.value.string_value;
                RCLCPP_INFO(node_->get_logger(), "从AGV_ONLINE instant action中获取map_id: %s", agv_config.agv_position.map_id.c_str());
                break;
            }
        }
        break;

    case ActionType::AGV_OFFLINE:

        RCLCPP_INFO(node_->get_logger(), "断开连接!");
        break;

    case ActionType::START_CHARGE: {
        RCLCPP_INFO(node_->get_logger(), "收到开始充电指令 (start_charge)!");
        start_charge_latched_.store(true);
        stop_charge_latched_.store(false);

        const std::string cur_action_id = msg.actions[0].action_id;
        const std::string cur_action_type = msg.actions[0].action_type;
        const std::string cur_action_desc = msg.actions[0].action_description;
        const std::string cur_blocking_type = msg.actions[0].blocking_type;

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            latched_charge_action_id_ = cur_action_id;
        }

        // 若当前存在活跃订单的 CHARGE 动作，保持 actionType="CHARGE" 与原 actionId 不变，
        // 并交由 AGVBatteryControl 统一串行调用底层充电服务，避免覆盖 CHARGE 或并发抢锁
        if (order_listener_ && order_listener_->has_active_charge_action()) {
            standalone_charge_active_.store(false);
            order_listener_->update_charge_action_status("RUNNING");
            if (data_publish_) {
                data_publish_->set_force_charging_false(false);
                data_publish_->state_timer_callback();
            }
            RCLCPP_INFO(node_->get_logger(),
                        "检测到活跃订单 CHARGE 动作，已锁存 start_charge，保持上报 actionType=CHARGE (RUNNING) 并交由电池控制模块执行");
            break;
        }

        // 独立即时充电指令（无活跃 CHARGE 订单）：初始化/更新状态为 RUNNING 并立即上报一次
        standalone_charge_active_.store(true);
        ActionStates action_state;
        action_state.action_id = cur_action_id;
        action_state.action_type = cur_action_type;
        action_state.action_description = cur_action_desc;
        action_state.blocking_type = cur_blocking_type;
        action_state.action_status = "RUNNING";

        if (order_listener_) {
            order_listener_->add_or_update_action_state(action_state);
        }
        if (data_publish_) {
            data_publish_->set_force_charging_false(false);
            data_publish_->state_timer_callback();
        }

        // 在线时调用 can_ws 充电服务端，若服务端未启动则按无硬件模式保持 RUNNING 等待 stop_charge
        std::thread([this, action_state]() mutable {
            if (!request_charging_client_) {
                request_charging_client_ = std::make_shared<RequestChargingClient>(node_);
            }
            if (!request_charging_client_->wait_for_service_ready(std::chrono::milliseconds(1000))) {
                RCLCPP_WARN(node_->get_logger(), "can_ws /battery_control 服务未启动，保持独立 start_charge 为 RUNNING 状态等待 stop_charge");
                return;
            }
            if (!standalone_charge_active_.load() || stop_charge_latched_.load()) {
                return;
            }

            RCLCPP_INFO(node_->get_logger(), "开始向 can_ws 充电服务端发送开始充电请求 (charging=1)...");
            auto future_and_id = request_charging_client_->send_request(1);
            auto wait_status = future_and_id.future.wait_for(std::chrono::seconds(40));
            bool charge_success = false;
            if (wait_status == std::future_status::ready) {
                auto response = future_and_id.future.get();
                RCLCPP_INFO(node_->get_logger(),
                            "收到 can_ws 充电服务端响应: battery_status=%d, charging_status=%d",
                            response->battery_status, response->charging_status);
                if (response->battery_status == 1 && response->charging_status == 1) {
                    charge_success = true;
                }
            } else {
                RCLCPP_WARN(node_->get_logger(), "等待 can_ws 充电服务端响应超时(40s)!");
            }

            if (!standalone_charge_active_.load() || stop_charge_latched_.load()) {
                RCLCPP_INFO(node_->get_logger(), "独立 start_charge 已被 stop_charge 接管，跳过异步状态覆盖");
                return;
            }

            if (charge_success) {
                action_state.action_status = "RUNNING";
                if (order_listener_) {
                    order_listener_->add_or_update_action_state(action_state);
                }
                if (data_publish_) {
                    data_publish_->set_force_charging_false(false);
                    data_publish_->state_timer_callback();
                }
                RCLCPP_INFO(node_->get_logger(), "✓ 开始充电成功，底盘处于充电模式，上报 state: actionStatus=RUNNING, charging=true");
            } else {
                standalone_charge_active_.store(false);
                action_state.action_status = "FAILED";
                if (order_listener_) {
                    order_listener_->add_or_update_action_state(action_state);
                }
                if (data_publish_) {
                    data_publish_->state_timer_callback();
                }
                RCLCPP_ERROR(node_->get_logger(), "✗ 开始充电失败，上报 state: actionStatus=FAILED");
            }
        }).detach();

        break;
    }

    case ActionType::STOP_CHARGE: {
        RCLCPP_INFO(node_->get_logger(), "收到结束充电指令 (stop_charge)!");
        stop_charge_latched_.store(true);
        start_charge_latched_.store(false);

        const std::string cur_action_id = msg.actions[0].action_id;
        const std::string cur_action_type = msg.actions[0].action_type;
        const std::string cur_action_desc = msg.actions[0].action_description;
        const std::string cur_blocking_type = msg.actions[0].blocking_type;

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            latched_charge_action_id_ = cur_action_id;
        }

        // 若当前存在活跃订单的 CHARGE 动作，交由 AGVBatteryControl 统一执行停充与订单结算，
        // 保持 actionType="CHARGE" 并最终上报 CHARGE(FINISHED)
        if (order_listener_ && order_listener_->has_active_charge_action()) {
            standalone_charge_active_.store(false);
            RCLCPP_INFO(node_->get_logger(),
                        "检测到活跃订单 CHARGE 动作，已锁存 stop_charge，交由电池控制模块完成停充并上报 CHARGE(FINISHED)");
            break;
        }

        // 若上一个 CHARGE 订单已结算（例如重复下发 stop_charge），保留其 CHARGE(FINISHED) 不被 stop_charge 覆盖
        if (order_listener_ && order_listener_->has_charge_action() && !standalone_charge_active_.load()) {
            order_listener_->finish_charge_actions();
            if (data_publish_) {
                data_publish_->set_force_charging_false(true);
                data_publish_->state_timer_callback();
            }
            if (request_charging_client_ && request_charging_client_->is_service_ready()) {
                std::thread([this]() {
                    auto future_and_id = request_charging_client_->send_request(0);
                    future_and_id.future.wait_for(std::chrono::seconds(40));
                }).detach();
            }
            RCLCPP_INFO(node_->get_logger(), "已有 CHARGE 订单状态，保持上报 CHARGE(FINISHED)");
            break;
        }

        // 独立即时停止充电指令（无 CHARGE 订单）
        standalone_charge_active_.store(false);
        ActionStates action_state;
        action_state.action_id = cur_action_id;
        action_state.action_type = cur_action_type;
        action_state.action_description = cur_action_desc;
        action_state.blocking_type = cur_blocking_type;
        action_state.action_status = "RUNNING";

        if (order_listener_) {
            order_listener_->add_or_update_action_state(action_state);
        }
        if (data_publish_) {
            data_publish_->state_timer_callback();
        }

        std::thread([this, action_state]() mutable {
            if (!request_charging_client_) {
                request_charging_client_ = std::make_shared<RequestChargingClient>(node_);
            }
            if (!request_charging_client_->wait_for_service_ready(std::chrono::milliseconds(1000))) {
                RCLCPP_WARN(node_->get_logger(), "can_ws /battery_control 服务未启动，直接完成停止充电状态切换!");
                action_state.action_status = "FINISHED";
                if (order_listener_) {
                    order_listener_->add_or_update_action_state(action_state);
                    order_listener_->finish_charge_actions();
                }
                if (data_publish_) {
                    data_publish_->set_force_charging_false(true);
                    data_publish_->state_timer_callback();
                }
                return;
            }

            RCLCPP_INFO(node_->get_logger(), "开始向 can_ws 充电服务端发送停止充电请求 (charging=0)...");
            auto future_and_id = request_charging_client_->send_request(0);
            auto wait_status = future_and_id.future.wait_for(std::chrono::seconds(40));
            if (wait_status == std::future_status::ready) {
                auto response = future_and_id.future.get();
                RCLCPP_INFO(node_->get_logger(),
                            "收到 can_ws 充电服务端响应: battery_status=%d, charging_status=%d",
                            response->battery_status, response->charging_status);
            } else {
                RCLCPP_WARN(node_->get_logger(), "等待 can_ws 充电服务端响应超时(40s)!");
            }

            action_state.action_status = "FINISHED";
            if (order_listener_) {
                order_listener_->add_or_update_action_state(action_state);
                order_listener_->finish_charge_actions();
            }
            if (data_publish_) {
                data_publish_->set_force_charging_false(true);
                data_publish_->state_timer_callback();
            }
            RCLCPP_INFO(node_->get_logger(), "✓ 停止充电完成，上报 state: charging=false, actionStatus=FINISHED");
        }).detach();

        break;
    }

    case ActionType::ORDER_FINISHED:

        RCLCPP_INFO(node_->get_logger(), "任务完成!");
        break;

    case ActionType::CANCEL_ORDER:

        RCLCPP_INFO(node_->get_logger(), "任务取消!");
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            interrupt_order_message_.action_id = msg.actions[0].action_id;
            interrupt_order_message_.action_type = msg.actions[0].action_type;
            interrupt_order_message_.action_description = msg.actions[0].action_description;
            interrupt_order_message_.blocking_type = msg.actions[0].blocking_type;
            interrupt_order_message_.action_status = "WAITING";
        }
        break;
    
    case ActionType::START_PAUSE:

        RCLCPP_INFO(node_->get_logger(), "车辆暂停!");
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            interrupt_order_message_.action_id = msg.actions[0].action_id;
            interrupt_order_message_.action_type = msg.actions[0].action_type;
            interrupt_order_message_.action_description = msg.actions[0].action_description;
            interrupt_order_message_.blocking_type = msg.actions[0].blocking_type;
            interrupt_order_message_.action_status = "WAITING";
        }
        break;
    
    case ActionType::STOP_PAUSE:

        RCLCPP_INFO(node_->get_logger(), "取消暂停!");
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            interrupt_order_message_.action_id = msg.actions[0].action_id;
            interrupt_order_message_.action_type = msg.actions[0].action_type;
            interrupt_order_message_.action_description = msg.actions[0].action_description;
            interrupt_order_message_.blocking_type = msg.actions[0].blocking_type;
            interrupt_order_message_.action_status = "WAITING";
        }
        break;
    
    case ActionType::FACTSHEET_REQUEST:

        RCLCPP_INFO(node_->get_logger(), "收到factsheet请求!");
        break;
    
    default:

        RCLCPP_INFO(node_->get_logger(), "其他未判断情况!");
    }

    // 更新接收上条数据的时间
    last_msg_time_ = std::chrono::steady_clock::now();
    // 读取完数据之后，改变标志位
    receive_new_messages = true;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        receive_new_actions_ = true;
    }
    
    // 通知所有等待的消费者线程
    messagesNotEmpty_.notify_all();
    RCLCPP_INFO(node_->get_logger(), "激活数据更新线程!");

}
/*****************************************************************************************
* @brief:      每隔10s触发一次定时器，如果收到消息则重置，未收到消息，进行处理
* @param:      无
* @return:     无
* @author:     刘鸿彬
* @date:       2024-11-09
* @version:    V0.0
******************************************************************************************/
void InstantActionsListener::timer_callback(){

    auto now = std::chrono::steady_clock::now();
    // 计算时间差
    auto diff = now - last_msg_time_;

    // 检查自上次接收消息以来的时间是否超过了超时阈值
    if (std::chrono::duration_cast<std::chrono::seconds>(diff).count() > 10) {
        RCLCPP_ERROR(node_->get_logger(), "超过10s未接收到instant action消息");
        std::lock_guard<std::recursive_mutex> lock(data_mutex_);
        // 如果当前记录的是未消费的充电动作且已锁存，不要将其冲刷为 no_message_received
        if ((action_type == "start_charge" && start_charge_latched_.load()) ||
            (action_type == "stop_charge" && stop_charge_latched_.load())) {
            RCLCPP_INFO(node_->get_logger(), "保留锁存的充电动作 (%s)，跳过超时重置", action_type.c_str());
        } else {
            if (action_type == "connect_success_auto") {
                // 超过 10s 仍未被执行消费，释放运行标志防止死锁
                connect_auto_running_.store(false);
            }
            action_type = "no_message_received";
        }
    }
}
/*****************************************************************************************
* @brief:      定义了一个枚举来表示action类型,提高代码的可读性和可维护性
* @param:      action_type_str ：动作类型字符串
* @return:     匹配则返回对应的枚举值；如果不匹配，则抛出异常
* @author:     刘鸿彬
* @date:       2024-11-12
* @version:    V0.0
******************************************************************************************/
ActionType InstantActionsListener::convertActionTypeOrThrow(const std::string& action_type_str){

    if (action_type_str == "connect_success_auto") return ActionType::CONNECT_SUCCESS_AUTO;
    else if (action_type_str == "connect_fail_auto") return ActionType::CONNECT_FAIL_AUTO;
    else if (action_type_str == "agv_online") return ActionType::AGV_ONLINE;
    else if (action_type_str == "heartbeat_ack") return ActionType::HEARTBEAT_ACK;
    else if (action_type_str == "agv_offline") return ActionType::AGV_OFFLINE;
    else if (action_type_str == "start_charge" || action_type_str == "START_CHARGE") return ActionType::START_CHARGE;
    else if (action_type_str == "stop_charge" || action_type_str == "STOP_CHARGE") return ActionType::STOP_CHARGE;
    else if (action_type_str == "order_finished") return ActionType::ORDER_FINISHED;

    else if (action_type_str == "cancelOrder") return ActionType::CANCEL_ORDER;
    else if (action_type_str == "startPause") return ActionType::START_PAUSE;
    else if (action_type_str == "stopPause") return ActionType::STOP_PAUSE;
    else if (action_type_str == "factsheetRequest") return ActionType::FACTSHEET_REQUEST;
    else throw std::invalid_argument("Unknown action type: " + action_type_str);

}
// int main(int argc, char const *argv[]){
//     // 初始化，启动节点，释放资源
//     rclcpp::init(argc,argv);

//     auto  listener_instant_action = std::make_shared<InstantActionsListener>();

//     // auto connection = listener_instant_action->connection_;
//     // auto agv_state  = AGVStateToRCS::getInstance();
//     // agv_state->action_size=0;
//     // agv_state->node_size =0;
//     // agv_state->edge_size = 0;
//     // auto connection = std::make_shared<AGVConnectionToRCS>();
//     // auto agv_state = std::make_shared<AGVStateToRCS>();
//     bool topic_published;
//     // RCS未发布话题时，不断发送连接请求
//     // 退出条件
//     while(!topic_published){
//             // 判断RCS是否发布该话题
//         topic_published = listener_instant_action->count_publishers("uagv/v1/BYD/agv0001/instantActions") > 0;
//         RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "没有检测到instantAction话题！");
//         // rclcpp::spin_some(connection);
//         // rclcpp::spin_some(agv_state);
//         sleep(1);

//     }
//     RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "检测到instantAction话题！");

//     // rclcpp::spin_some(connection);
//     // rclcpp::spin_some(agv_state);
//     // 启动节点
//     rclcpp::spin(listener_instant_action);

//     rclcpp::shutdown();

//     return 0;
// }
