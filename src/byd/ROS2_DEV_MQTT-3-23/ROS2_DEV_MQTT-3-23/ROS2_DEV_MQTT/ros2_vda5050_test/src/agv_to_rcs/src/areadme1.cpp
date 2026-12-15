=====================================

Updated instant_action_messages_ info in loop: action_type=start_charge
[INFO] [1796977817.899023192] [agv_to_rcs_main]: 收到开始充电指令 (start_charge)!
[INFO] [1796977817.899086424] [agv_to_rcs_main]: action数据完成填充，大小 1
[INFO] [1796977817.899300727] [agv_to_rcs_main]: state_timer_callback回调结束
[INFO] [1796977817.899433175] [agv_to_rcs_main]: 激活数据更新线程!
DEBUG: instant_action_callback() 调用成功
[INFO] [1796977817.899445911] [agv_to_rcs_main]: 开始向 can_ws 充电服务端发送开始充电请求 (charging=1)...
[INFO] [1796977817.899473527] [agv_to_rcs_main]: ✓ MQTT消息已同步到InstantActionsListener成功
[INFO] [1796977817.900466037] [rclcpp]: 成功连接到充电服务: /battery_control
[INFO] [1796977817.900508757] [rclcpp]: 充电请求数据成功发送！1
[INFO] [1796977817.908688674] [agv_to_rcs_main]: State transition: idle -> running
RunningStateBehaviors 进入LaserRunningStateBehaviors::tick() 
SOFTACTION    
RunningStateBehaviors 正在执行:OnReceiveOrder() 
[INFO] [1796977817.908879809] [rclcpp]: 【订单数据同步】检测到新订单/增量更新，messages_change: 1, released_nodes: 1, current_nodes: 1, order_update_id: 0
DEBUG: 准备保存已完成动作状态
DEBUG: order_messages_.action_size = 1
DEBUG: order_messages_.msg_state.action_states.size() = 1
🔄 记录当前订单动作状态(RUNNING): bf71690a-c94c-4982-adfe-bbcffb445ca4
DEBUG: 动作状态恢复完成
SOFTACTION    
[INFO] [1796977817.908934017] [rclcpp]: 目标坐标(-129.75,-31.28,0.49),当前坐标(-108.82,-21.39,0.45),
[INFO] [1796977817.908953089] [rclcpp]: 允许偏差(0.30,0.30,0.30)
point_index:0  1
[INFO] [1796977817.908965697] [rclcpp]: last_node_id ：  
[ERROR] [1796977817.908973153] [rclcpp]: order_messages_.msg_state.order_update_id: 0
 进行动作检查！
节点 22_65有动作 40578255-5cfa-480d-af95-0f5d130c2d7d
[ros2run]: Segmentation fault
not found: "/home/nvidia/autoware/install/can_dy_driver/share/can_dy_driver/local_setup.bash"
