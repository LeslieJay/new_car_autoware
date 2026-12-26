git用法：
1.git add .
2.git commit -m "project name"
这两步会记录本地的变更，下拉云端时不会覆盖这些
3.git pull --rebase origin main下拉云端覆盖本地和自己改动无关的部分
4.git push把融合自己代码的部分推上去
5.另一台车上的代码必须和云端保持一致，或者git add.过了，然后直接git pull拉下来覆盖就行
ros2 launch byd_launch parallel_bringup.launch.py 2>&1 | tee "launch_$(date +%Y%m%d_%H%M%S).log"
完全放弃本地修改，直接用云端覆盖，直接
1.git fetch origin
2.git reset --hard origin/main

每次覆盖必须更改两处

1.qaa0002
2.kSixDevId


告诉ai，问题只集中在ros平台这个文件夹里，然后在描写一下和哪些功能有关，不然有时候他太能分析了
clash在更新代理的时候，可能仍然会走当前不行的代理，导致无法更新，必须换一个代理，或者切换到直连模式
全局缩放（window.zoomLevel）


倒车过程中需要额外启动两个感知，需要等所有其余东西启动了后，在autoware下单独启动
ros2 launch didrive_rear_pedestrian_warning  rear_pedestrian_warning.launch.xml
ros2 launch didrive_yolo_detector yolo26_detector.launch.xml
ros2 topic echo /control/rear_warning_level


目标点离当前坐标太近，autoware无法规划，但是服务端什么的都会正常进入状态？？？
测试出另一个问题，在上线没执行完之前，是不能接受order的，似乎正常，本来就不允许覆盖


为了防止到达状态残留，ros平台必须要与目标点距离小于1m，才能认为到达了
用ai后必须删掉重编，不然会有些奇奇怪怪的问题
rm -rf build/agv_to_rcs build/byd_launch        install/agv_to_rcs install/byd_launch
colcon build --packages-select agv_to_rcs byd_launch --symlink-install

cansend can1 610##12450424F584353444B2C302C303B
cansend can1 610##12450424F5853415645
candump can1,610:7FF


升起
cansend can0 401#0000000001000000
下降
cansend can0 401#0000000002000000
candump -L can1,603:7FF | pv -l -i 1 > /dev/null报文频率
python3 src/byd/scripts/monitor_hook_can.py
sudo apt update
sudo apt install -y mosquitto-clients

读取mqtt服务端命令打印
mosquitto_sub -h 202.103.149.205 -p 1883 -u 'root' -P 'Root1234#$' -t 'uagv/v1/BYD/qaa0002/order' -q 1 -v
读取本地发送的mqtt命令
mosquitto_sub -h agv.byd.com -p 1883   -u 'root' -P 'Root1234#$'   -t 'uagv/v1/BYD/qaa0002/instantActions'   -v
如果mqtt服务器设置了开启了 ACL（权限控制），订阅被静默拒绝，拒绝授权，不会报错退出，也不会打印任何错误日志，而是默默挂起等待
QoS 0 报文会被服务端直接丢弃，并且客户端也不会收到任何错误，手动发也收不到
sudo tcpdump -i any -nn -A -l 'port 1883 and dst host 202.103.149.205' | grep --line-buffered -o '{.*}'
它会把底层的 TCP 头等乱码全部过滤掉，在终端上以 10Hz 实时滚屏打印出你的 AGV 每一帧发出的完整 JSON 数据，效果和 mosquitto_sub 完全一样。
0x181的byte4的bit6=1为起升到位，bit7=1为下降到位


rcs
上线
ros2 topic pub --once /uagv/v1/BYD/qaa0002/instantActions vda5050_interfaces/msg/AGVInstantActions "{header_id: 0, timestamp: '2026-10-20T14:55:40.123500', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', actions: [{action_type: 'connect_success_auto', action_id: 'adec2f7d-b14a-4dd9-8e69-c77125570f2d', blocking_type: 'HARD', action_parameters: [{key: 'x', value: {number_value: 118.068759798213}}, {key: 'y', value: {number_value: -97.8163926500813}}, {key: 'theta', value: {number_value: 0.523598775598299}}]}]}"
无动作
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 0, timestamp: '2026-10-19T10:23:57.198640', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', order_id: 'eb5113f2-b34d-4348-969c-e2927f944bb4', order_update_id: 0, zone_set_id: '22', nodes: [{node_id: '22_55', sequence_id: 0, released: true, node_position: {x: 200.031101037501, y: -56.180974767243804, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_56', sequence_id: 2, released: true, node_position: {x: 232.970187124513, y: -39.373004647194804, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_35', sequence_id: 4, released: true, node_position: {x: 263.660036542853, y: -22.4194121926116, theta: 0.527438499952686, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_34', sequence_id: 6, released: true, node_position: {x: 271.885198793965, y: -19.0551934595959, theta: -0.264417381677141, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_33', sequence_id: 8, released: true, node_position: {x: 278.22100709171804, y: -21.0058806858137, theta: -1.05958938888576, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}], edges: [{edge_id: '22_55-22_56', sequence_id: 1, edge_description: '', released: true, start_node_id: '22_55', end_node_id: '22_56', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: 'TANGENTIAL', direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 200.0311010375006, y: -56.18097476724383, weight: 1.0}, {x: 232.97018712451327, y: -39.37300464719483, weight: 1.0}]}, actions: []}, {edge_id: '22_56-22_35', sequence_id: 3, edge_description: '', released: true, start_node_id: '22_56', end_node_id: '22_35', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: 'TANGENTIAL', direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 232.97018712451327, y: -39.37300464719483, weight: 1.0}, {x: 263.66003654285265, y: -22.419412192611624, weight: 1.0}]}, actions: []}, {edge_id: '22_35-22_34', sequence_id: 5, edge_description: '', released: true, start_node_id: '22_35', end_node_id: '22_34', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: 'TANGENTIAL', direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 263.66003654285265, y: -22.419412192611624, weight: 1.0}, {x: 271.8851987939646, y: -19.05519345959586, weight: 1.0}]}, actions: []}, {edge_id: '22_34-22_33', sequence_id: 7, edge_description: '', released: true, start_node_id: '22_34', end_node_id: '22_33', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: 'TANGENTIAL', direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 271.8851987939646, y: -19.05519345959586, weight: 1.0}, {x: 278.22100709171826, y: -21.00588068581369, weight: 1.0}]}, actions: []}]}"
不能到达无动作
收到新任务后，actionStatus没有更新，仍然为finised


LOAD
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 1, timestamp: '2026-10-22T14:24:22.582067', version: v1, manufacturer: BYD, serial_number: qaa0002, order_id: 'a11f2fcb-ad9b-482d-8f54-8c40776750a3', order_update_id: 0, zone_set_id: '22', nodes: [{node_id: '22_59', sequence_id: 0, released: true, node_position: {x: 103.393354895885, y: -143.439038231118, theta: 1.91986217719376, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_4', sequence_id: 2, released: true, node_position: {x: 95.3073259527992, y: -128.257227662145, theta: 2.0943951023932, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_3', sequence_id: 4, released: true, node_position: {x: 91.1729334978984, y: -116.997107781759, theta: 1.5707963267949, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_2', sequence_id: 6, released: true, node_position: {x: 93.61344547095909, y: -110.584885277652, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_52', sequence_id: 8, released: true, node_position: {x: 99.87762687644279, y: -106.530570926797, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_36', sequence_id: 10, released: true, node_position: {x: 106.354107653681, y: -103.326985594282, theta: 0.539655804716647, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_53', sequence_id: 12, released: true, node_position: {x: 118.068759798213, y: -97.8163926500813, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_54', sequence_id: 14, released: true, node_position: {x: 157.971143286423, y: -77.8443403361675, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_55', sequence_id: 16, released: true, node_position: {x: 200.031101037501, y: -56.180974767243804, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_56', sequence_id: 18, released: true, node_position: {x: 232.970187124513, y: -39.373004647194804, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: [{action_type: LOAD, action_id: '0136092a-dba6-483b-ac6c-8c5fb00ca55c', action_description: '', blocking_type: HARD, action_parameters: [{key: height, value: {array_value: [], boolean_value: false, number_value: 100.0, string_value: ''}}, {key: rotate_angle, value: {array_value: [], boolean_value: false, number_value: 0.0, string_value: ''}}]}]}], edges: [{edge_id: '22_59-22_4', sequence_id: 1, edge_description: '', released: true, start_node_id: '22_59', end_node_id: '22_4', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 103.393354895885, y: -143.439038231118, weight: 1.0}, {x: 95.3073259527992, y: -128.257227662145, weight: 1.0}]}, actions: []}, {edge_id: '22_4-22_3', sequence_id: 3, edge_description: '', released: true, start_node_id: '22_4', end_node_id: '22_3', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 3, knot_vector: [], control_points: [{x: 95.3073259527992, y: -128.257227662145, weight: 1.0}, {x: 91.13111673242324, y: -121.5777527166763, weight: 1.0}, {x: 91.1729334978984, y: -116.997107781759, weight: 1.0}]}, actions: []}, {edge_id: '22_3-22_2', sequence_id: 5, edge_description: '', released: true, start_node_id: '22_3', end_node_id: '22_2', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 3, knot_vector: [], control_points: [{x: 91.1729334978984, y: -116.997107781759, weight: 1.0}, {x: 91.74656537047991, y: -112.8848038480174, weight: 1.0}, {x: 93.61344547095909, y: -110.584885277652, weight: 1.0}]}, actions: []}, {edge_id: '22_2-22_52', sequence_id: 7, edge_description: '', released: true, start_node_id: '22_2', end_node_id: '22_52', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 3, knot_vector: [], control_points: [{x: 93.61344547095909, y: -110.584885277652, weight: 1.0}, {x: 96.76142927836494, y: -108.40133415352695, weight: 1.0}, {x: 99.87762687644279, y: -106.530570926797, weight: 1.0}]}, actions: []}, {edge_id: '22_52-22_36', sequence_id: 9, edge_description: '', released: true, start_node_id: '22_52', end_node_id: '22_36', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 99.87762687644279, y: -106.530570926797, weight: 1.0}, {x: 106.354107653681, y: -103.326985594282, weight: 1.0}]}, actions: []}, {edge_id: '22_36-22_53', sequence_id: 11, edge_description: '', released: true, start_node_id: '22_36', end_node_id: '22_53', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 106.354107653681, y: -103.326985594282, weight: 1.0}, {x: 118.068759798213, y: -97.8163926500813, weight: 1.0}]}, actions: []}, {edge_id: '22_53-22_54', sequence_id: 13, edge_description: '', released: true, start_node_id: '22_53', end_node_id: '22_54', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 118.068759798213, y: -97.8163926500813, weight: 1.0}, {x: 157.971143286423, y: -77.8443403361675, weight: 1.0}]}, actions: []}, {edge_id: '22_54-22_55', sequence_id: 15, edge_description: '', released: true, start_node_id: '22_54', end_node_id: '22_55', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 157.971143286423, y: -77.8443403361675, weight: 1.0}, {x: 200.031101037501, y: -56.180974767243804, weight: 1.0}]}, actions: []}, {edge_id: '22_55-22_56', sequence_id: 17, edge_description: '', released: true, start_node_id: '22_55', end_node_id: '22_56', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"
UNload
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 1, timestamp: '2026-10-22T14:24:22.582067', version: v1, manufacturer: BYD, serial_number: qaa0002, order_id: 'a11f2fcb-ad9b-482d-8f54-8c40776750a3', order_update_id: 0, zone_set_id: '22', nodes: [{node_id: '22_59', sequence_id: 0, released: true, node_position: {x: 103.393354895885, y: -143.439038231118, theta: 1.91986217719376, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_4', sequence_id: 2, released: true, node_position: {x: 95.3073259527992, y: -128.257227662145, theta: 2.0943951023932, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_3', sequence_id: 4, released: true, node_position: {x: 91.1729334978984, y: -116.997107781759, theta: 1.5707963267949, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_2', sequence_id: 6, released: true, node_position: {x: 93.61344547095909, y: -110.584885277652, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_52', sequence_id: 8, released: true, node_position: {x: 99.87762687644279, y: -106.530570926797, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_36', sequence_id: 10, released: true, node_position: {x: 106.354107653681, y: -103.326985594282, theta: 0.539655804716647, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_53', sequence_id: 12, released: true, node_position: {x: 118.068759798213, y: -97.8163926500813, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_54', sequence_id: 14, released: true, node_position: {x: 157.971143286423, y: -77.8443403361675, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_55', sequence_id: 16, released: true, node_position: {x: 200.031101037501, y: -56.180974767243804, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}, {node_id: '22_56', sequence_id: 18, released: true, node_position: {x: 232.970187124513, y: -39.373004647194804, theta: 0.523598775598299, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: [{action_type: UNLOAD, action_id: '0136092a-dba6-483b-ac6c-8c5fb00ca55c', action_description: '', blocking_type: HARD, action_parameters: [{key: height, value: {array_value: [], boolean_value: false, number_value: 100.0, string_value: ''}}, {key: rotate_angle, value: {array_value: [], boolean_value: false, number_value: 0.0, string_value: ''}}]}]}], edges: [{edge_id: '22_59-22_4', sequence_id: 1, edge_description: '', released: true, start_node_id: '22_59', end_node_id: '22_4', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 103.393354895885, y: -143.439038231118, weight: 1.0}, {x: 95.3073259527992, y: -128.257227662145, weight: 1.0}]}, actions: []}, {edge_id: '22_4-22_3', sequence_id: 3, edge_description: '', released: true, start_node_id: '22_4', end_node_id: '22_3', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 3, knot_vector: [], control_points: [{x: 95.3073259527992, y: -128.257227662145, weight: 1.0}, {x: 91.13111673242324, y: -121.5777527166763, weight: 1.0}, {x: 91.1729334978984, y: -116.997107781759, weight: 1.0}]}, actions: []}, {edge_id: '22_3-22_2', sequence_id: 5, edge_description: '', released: true, start_node_id: '22_3', end_node_id: '22_2', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 3, knot_vector: [], control_points: [{x: 91.1729334978984, y: -116.997107781759, weight: 1.0}, {x: 91.74656537047991, y: -112.8848038480174, weight: 1.0}, {x: 93.61344547095909, y: -110.584885277652, weight: 1.0}]}, actions: []}, {edge_id: '22_2-22_52', sequence_id: 7, edge_description: '', released: true, start_node_id: '22_2', end_node_id: '22_52', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 3, knot_vector: [], control_points: [{x: 93.61344547095909, y: -110.584885277652, weight: 1.0}, {x: 96.76142927836494, y: -108.40133415352695, weight: 1.0}, {x: 99.87762687644279, y: -106.530570926797, weight: 1.0}]}, actions: []}, {edge_id: '22_52-22_36', sequence_id: 9, edge_description: '', released: true, start_node_id: '22_52', end_node_id: '22_36', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 99.87762687644279, y: -106.530570926797, weight: 1.0}, {x: 106.354107653681, y: -103.326985594282, weight: 1.0}]}, actions: []}, {edge_id: '22_36-22_53', sequence_id: 11, edge_description: '', released: true, start_node_id: '22_36', end_node_id: '22_53', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 106.354107653681, y: -103.326985594282, weight: 1.0}, {x: 118.068759798213, y: -97.8163926500813, weight: 1.0}]}, actions: []}, {edge_id: '22_53-22_54', sequence_id: 13, edge_description: '', released: true, start_node_id: '22_53', end_node_id: '22_54', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 118.068759798213, y: -97.8163926500813, weight: 1.0}, {x: 157.971143286423, y: -77.8443403361675, weight: 1.0}]}, actions: []}, {edge_id: '22_54-22_55', sequence_id: 15, edge_description: '', released: true, start_node_id: '22_54', end_node_id: '22_55', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 157.971143286423, y: -77.8443403361675, weight: 1.0}, {x: 200.031101037501, y: -56.180974767243804, weight: 1.0}]}, actions: []}, {edge_id: '22_55-22_56', sequence_id: 17, edge_description: '', released: true, start_node_id: '22_55', end_node_id: '22_56', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"


到达
ros2 topic pub /byd/autoware/state autoware_system_msgs/msg/AutowareState "{stamp: {sec: 0, nanosec: 0}, state: 6}" --once
货插客户端没动作，就是还没走到位置，光有6state也没用

ros2 topic pub /byd/autoware/state autoware_system_msgs/msg/AutowareState "{stamp: {sec: 0, nanosec: 0}, state: 5}" --once


目前在control_execute_action.cpp中，会根据LOAD，UNLOAD和pick，drop的动作类型，强制重置高度，高度为1是升起挂钩，高度为2是下降挂钩
HARDACTION带动作的点是不能抢占的，必须要等到上一个点执行完毕了，才能接受下一个任务
if_reach_point和agv_driver_control->get_flag_driving()这个由state=6触发的有什么区别，为什么要用两个，if_reach_point什么条件为1
满足这两个条件，才能
if_reach_point或许是由精度决定的，因为之前state=6不触发货插，只有到了目标点，并且state=6才触发货插


下发目标点如果can驱动没启动,发布任务也不会下发目标点，是因为挂钩驱动卡住了吗？
卸货，挂钩下降，目前发来的命令里面是反的
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 1, timestamp: '2026-07-20T14:04:11.185981+08:00', version: v1, manufacturer: BYD, serial_number: qaa0002, order_id: 'task-p2p-20260720-O51P', order_update_id: 0, zone_set_id: map_floor_1, nodes: [{node_id: '1#电池卸料点1', sequence_id: 0, released: true, node_position: {x: 299.183135986328, y: -61.0916442871094, theta: -1.07944893836975, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: []}, {node_id: '1#电池卸料点2', sequence_id: 2, released: true, node_position: {x: 294.183135986328, y: -61.0916442871094, theta: -1.07944893836975, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: [{action_type: UNLOAD, action_id: 'drop-action-001', action_description: '', blocking_type: HARD, action_parameters: [{key: height, value: {array_value: [], boolean_value: false, number_value: 1.0, string_value: ''}}]}]}], edges: [{edge_id: 'edge_to_2', sequence_id: 1, edge_description: '', released: true, start_node_id: '1#电池卸料点1', end_node_id: '1#电池卸料点2', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: false, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"
取货
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 1, timestamp: '2026-07-15T16:27:46.909346+08:00', version: v1, manufacturer: BYD, serial_number: qaa0002, order_id: 'task-p2p-20260715-EL05', order_update_id: 0, zone_set_id: map_floor_1, nodes: [{node_id: '料点', sequence_id: 0, released: true, node_position: {x: 167.678558349609, y: -194.128631591797, theta: -2.69616770744324, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: []}, {node_id: '2#后段卸料点', sequence_id: 2, released: true, node_position: {x: 167.678558349609, y: -194.128631591797, theta: -2.69616770744324, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: [{action_type: LOAD, action_id: 'pick-action-001', action_description: '', blocking_type: HARD, action_parameters: [{key: height, value: {array_value: [], boolean_value: false, number_value: 1.0, string_value: ''}}]}]}], edges: [{edge_id: 'edge_01_料点', sequence_id: 1, edge_description: '', released: true, start_node_id: '01', end_node_id: '2#后段卸料点', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: false, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"


// 暂停
ros2 topic pub --once /uagv/v1/BYD/qaa0002/instantActions vda5050_interfaces/msg/AGVInstantActions "{header_id: 1001, timestamp: '2026-07-23T10:00:00Z', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', actions: [{action_type: 'startPause', action_id: 'b34ec9c6-28fc-4b12-8db0-000000000001', action_description: 'agv暂停', blocking_type: 'HARD', action_parameters: []}]}"
// 恢复
ros2 topic pub --once /uagv/v1/BYD/qaa0002/instantActions vda5050_interfaces/msg/AGVInstantActions "{header_id: 1001, timestamp: '2026-07-23T10:00:00Z', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', actions: [{action_type: 'stopPause', action_id: 'b34ec9c6-28fc-4b12-8db0-000000000001', action_description: 'agv恢复', blocking_type: 'HARD', action_parameters: []}]}"


取消任务,通用
ros2 topic pub --once /uagv/v1/BYD/qaa0002/instantActions vda5050_interfaces/msg/AGVInstantActions "{header_id: 2, timestamp: '2026-09-16T10:45:00.000000+08:00', version: v1, manufacturer: BYD, serial_number: qaa0002, actions: [{action_type: cancelOrder, action_id: cancel_001, blocking_type: HARD}]}"


充电需要两条命令配合，先给一个带动作的order走到动作位置，然后再给一个instantaction，改变状态到充电
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 0, timestamp: '2026-08-05T10:00:00+08:00', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', order_id: 'b32d7a42-2b1e-4b12-9531-31b6f226cee1', order_update_id: 0, zone_set_id: '22', nodes: [{node_id: '22_54', sequence_id: 0, released: true, actions: [], node_position: {x: 167.678558349609, y: -194.128631591797, theta: -2.69616770744324, map_id: '22', allowed_deviation_xy: 1.5, allowed_deviation_theta: 0.5}}, {node_id: '22_53', sequence_id: 2, released: true, actions: [{action_type: 'CHARGE', action_id: '5d962a1c-40e4-4a7d-9006-700720711bc6', blocking_type: 'HARD', action_parameters: []}], node_position: {x: 167.678558349609, y: -194.128631591797, theta: -2.69616770744324, map_id: '22', allowed_deviation_xy: 1.5, allowed_deviation_theta: 0.5}}], edges: [{edge_id: '22_54-22_53', sequence_id: 1, released: true, start_node_id: '22_54', end_node_id: '22_53', actions: [], max_speed: 1.0, orientation: 0.0, orientation_type: 'TANGENTIAL', rotation_allowed: true, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 167.678558349609, y: -194.128631591797, weight: 1.0}, {x: 167.678558349609, y: -194.128631591797, weight: 1.0}]}, obstacle_avoidance_channel: 0}]}"



唐
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 1, timestamp: '2026-07-20T14:04:11.185981+08:00', version: v1, manufacturer: BYD, serial_number: qaa0002, order_id: 'task-p2p-20260720-O51P', order_update_id: 0, zone_set_id: map_floor_1, nodes: [{node_id: '1#电池卸料点1', sequence_id: 0, released: true, node_position: {x: 299.183135986328, y: -61.0916442871094, theta: -1.07944893836975, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: []}, {node_id: '1#电池卸料点2', sequence_id: 2, released: true, node_position: {x: 294.183135986328, y: -61.0916442871094, theta: -1.07944893836975, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: [{action_type: UNLOAD, action_id: 'drop-action-001', action_description: '', blocking_type: HARD, action_parameters: [{key: height, value: {array_value: [], boolean_value: false, number_value: 1.0, string_value: ''}}]}]}], edges: [{edge_id: 'edge_to_2', sequence_id: 1, edge_description: '', released: true, start_node_id: '1#电池卸料点1', end_node_id: '1#电池卸料点2', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: TANGENTIAL, direction: '', rotation_allowed: false, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"


倒车
order要求rotation_allowed必须为true，orientation为3.141592653589793
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 1, timestamp: '2026-07-20T14:04:11.185981+08:00', version: v1, manufacturer: BYD, serial_number: qaa0002, order_id: 'task-p2p-20260720-O51P', order_update_id: 0, zone_set_id: map_floor_1, nodes: [{node_id: '1#电池卸料点1', sequence_id: 0, released: true, node_position: {x: 299.183135986328, y: -61.0916442871094, theta: -1.07944893836975, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: []}, {node_id: '1#电池卸料点2', sequence_id: 2, released: true, node_position: {x: 294.183135986328, y: -61.0916442871094, theta: -1.07944893836975, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: [{action_type: UNLOAD, action_id: 'drop-action-001', action_description: '', blocking_type: HARD, action_parameters: [{key: height, value: {array_value: [], boolean_value: false, number_value: 1.0, string_value: ''}}]}]}], edges: [{edge_id: 'edge_to_2', sequence_id: 1, edge_description: '', released: true, start_node_id: '1#电池卸料点1', end_node_id: '1#电池卸料点2', max_speed: 1.0, max_height: 0.0, orientation: 3.141592653589793, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"
必须启动倒车服务端
ros2 launch agv_high_precision_reverse_controller agv_high_precision_reverse_controller.launch.py










ros平台在收到order命令后，进行前进，在收到到达指令ros2 topic pub /byd/autoware/state autoware_system_msgs/msg/AutowareState "{stamp: {sec: 0, nanosec: 0}, state: 6}" --once
后，将上报的state中的last_node_id更新为order中最后一个点的id。但是现在有一个bug，就是在收到类似ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 1, timestamp: '2026-07-20T14:04:11.185981+08:00', version: v1, manufacturer: BYD, serial_number: qaa0002, order_id: 'task-p2p-20260720-O51P', order_update_id: 0, zone_set_id: map_floor_1, nodes: [{node_id: '1#电池卸料点1', sequence_id: 0, released: true, node_position: {x: 299.183135986328, y: -61.0916442871094, theta: -1.07944893836975, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: []}, {node_id: '1#电池卸料点2', sequence_id: 2, released: true, node_position: {x: 294.183135986328, y: -61.0916442871094, theta: -1.07944893836975, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: [{action_type: UNLOAD, action_id: 'drop-action-001', action_description: '', blocking_type: HARD, action_parameters: [{key: height, value: {array_value: [], boolean_value: false, number_value: 1.0, string_value: ''}}]}]}], edges: [{edge_id: 'edge_to_2', sequence_id: 1, edge_description: '', released: true, start_node_id: '1#电池卸料点1', end_node_id: '1#电池卸料点2', max_speed: 1.0, max_height: 0.0, orientation: 3.141592653589793, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"
这样的倒车命令时，还没有收到ros2 topic pub /byd/autoware/state autoware_system_msgs/msg/AutowareState "{stamp: {sec: 0, nanosec: 0}, state: 6}" --once，last_node_id就已经更新了，last_node_id必须等到达了才能更新，修复这个bug。
注意，这个问题只在ROS2_DEV_MQTT-3-23这个文件夹内，任何除此之外的代码都无需关注，你只需要关注收到倒车命令时，为什么ros平台会出现错误的提前last_node_id更新就行，怎么倒车等等完全不用关注



进入充电模式
cansend can0 201#0000000021000000
退出
cansend can0 201#0000000001000000

voltage
倒车地图充电模拟
后退命令
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 3, timestamp: '2026-07-20T14:15:00.000000+08:00', version: v1, manufacturer: BYD, serial_number: qaa0002, order_id: 'task-p2p-reverse-20260720-O51P', order_update_id: 0, zone_set_id: map_floor_1, nodes: [{node_id: '1#起点', sequence_id: 0, released: true, node_position: {x: -58.796874, y: -30.605823, theta: 0.463868, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: []}, {node_id: '1#终点', sequence_id: 2, released: true, node_position: {x: -85.107772, y: -43.492294, theta: 0.463866, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: [{action_type: CHARGE, action_id: 'charge-001', action_description: '', blocking_type: HARD, action_parameters: []}]}], edges: [{edge_id: 'edge_to_2_reverse', sequence_id: 1, edge_description: '', released: true, start_node_id: '1#起点', end_node_id: '1#终点', max_speed: 1.0, max_height: 0.0, orientation: 3.141592653589793, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 14.085, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"
到达
ros2 topic pub /byd/autoware/state autoware_system_msgs/msg/AutowareState "{stamp: {sec: 0, nanosec: 0}, state: 6}" --once
开始充电
ros2 topic pub /uagv/v1/BYD/qaa0002/instantActions vda5050_interfaces/msg/AGVInstantActions "{header_id: 1, timestamp: '2026-08-05T10:02:00.000000', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', actions: [{action_type: 'start_charge', action_id: 'f9459907-a47a-49ca-a19e-c1aa7c5f0862', action_description: '', blocking_type: 'HARD', action_parameters: []}]}" --once
充满，停止
ros2 topic pub --once /uagv/v1/BYD/qaa0002/instantActions vda5050_interfaces/msg/AGVInstantActions "{header_id: 464, timestamp: '2026-11-18T14:28:12.200500', version: v1, manufacturer: BYD, serial_number: qaa0002, actions: [{action_type: stop_charge, action_id: 'a44a1a2d-401f-4edd-b3c7-7d32861f8abd', action_description: '', blocking_type: HARD, action_parameters: []}]}"

还有failed状态，如果倒车点不可用，或者没规划出来，监测规划话题，应该变成这个，服务端也要调整

如果有残留任务，并且不可达，就会超快上报state，什么情况，这种情况能正常使用吗？
ros平台能正常使用，但是倒车不可抢占，处理不了，怎么做待讨论

先前进，再后退
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{ header_id: 0, timestamp: '2026-11-30T14:30:00.000000', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', order_id: 'order-p2p-forward-reverse-001', order_update_id: 0, zone_set_id: '22', nodes: [ { node_id: 'start_node', sequence_id: 0, released: true, node_position: { x: -95.0, y: -50.0, theta: -2.681594, map_id: '22', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 0.5 }, actions: [] }, { node_id: 'forward_point_1', sequence_id: 2, released: true, node_position: { x: -89.540375, y: -45.821457, theta: -2.681594, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3 }, actions: [] }, { node_id: 'reverse_point_2', sequence_id: 4, released: true, node_position: { x: -71.137573, y: -36.636974, theta: -2.681593, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3 }, actions: [] } ], edges: [ { edge_id: 'edge_start_to_forward', sequence_id: 1, edge_description: 'forward_segment', released: true, start_node_id: 'start_node', end_node_id: 'forward_point_1', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: 'TANGENTIAL', direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: { degree: 1, knot_vector: [], control_points: [] }, actions: [] }, { edge_id: 'edge_forward_to_reverse', sequence_id: 3, edge_description: 'reverse_segment', released: true, start_node_id: 'forward_point_1', end_node_id: 'reverse_point_2', max_speed: 1.0, max_height: 0.0, orientation: 3.141592653589793, orientation_type: 'TANGENTIAL', direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: { degree: 1, knot_vector: [], control_points: [] }, actions: [] } ] }"
前进
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 0, timestamp: '2026-11-30T14:30:00.000000', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', order_id: 'order-p2p-forward-001', order_update_id: 0, zone_set_id: '22', nodes: [{node_id: 'start_node', sequence_id: 0, released: true, node_position: {x: -95.0, y: -50.0, theta: -2.681594, map_id: '22', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 0.5}, actions: []}, {node_id: 'forward_point_1', sequence_id: 2, released: true, node_position: {x: -89.540375, y: -45.821457, theta: -2.681594, map_id: '22', map_description: '', allowed_deviation_xy: 0.3, allowed_deviation_theta: 0.3}, actions: []}], edges: [{edge_id: 'edge_start_to_forward', sequence_id: 1, edge_description: 'forward_segment', released: true, start_node_id: 'start_node', end_node_id: 'forward_point_1', max_speed: 1.0, max_height: 0.0, orientation: 0.0, orientation_type: 'TANGENTIAL', direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 0.0, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"

后退，真实充电点
ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 3, timestamp: '2026-07-20T14:15:00.000000+08:00', version: v1, manufacturer: BYD, serial_number: qaa0002, order_id: 'task-p2p-reverse-20260720-O51P', order_update_id: 0, zone_set_id: map_floor_1, nodes: [{node_id: '1#起点', sequence_id: 0, released: true, node_position: {x: -129.75, y: -31.28, theta: 0.488, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: []}, {node_id: '1#终点', sequence_id: 2, released: true, node_position: {x: -129.75, y: -31.28, theta: 0.488, map_id: '', map_description: '', allowed_deviation_xy: 0.5, allowed_deviation_theta: 5.0}, actions: [{action_type: CHARGE, action_id: 'charge-001', action_description: '', blocking_type: HARD, action_parameters: []}]}], edges: [{edge_id: 'edge_to_2_reverse', sequence_id: 1, edge_description: '', released: true, start_node_id: '1#起点', end_node_id: '1#终点', max_speed: 1.0, max_height: 0.0, orientation: 3.141592653589793, orientation_type: TANGENTIAL, direction: '', rotation_allowed: true, max_rotation_speed: 0.0, length: 14.085, obstacle_avoidance_channel: 0, trajectory: {degree: 1, knot_vector: [], control_points: []}, actions: []}]}"


启动dfy
npx --registry=https://registry.npmmirror.com @deepseek-ai/dsh@latest web


# 1. 全局安装（建议也指定国内镜像源）
npm install -g @deepseek-ai/dsh --registry=https://registry.npmmirror.com

# 2. 以后每次启动，直接运行
dsh web



今天在 ROS2_DEV_MQTT-3-23（agv_to_rcs 包）中一共修复并验证了 6 个核心问题：

1. 前进 / 倒车规划失败无上报（未将 actionStatus 置为 FAILED）
问题：下发前进或倒车目标后若底层规划失败，服务端没有上报机制，state 不会变为 FAILED。
修复：
在 autoware_auto_server.cpp 中新增：
前进规划超时检测：订阅 /control/command/control_cmd（QoS 匹配为 best_effort().durability_volatile()），下发目标后在超时参数 forward_planning_timeout_ms（当前测试设为 100000 ms，正式可改回 10000 ms）内未收到控制指令则中止任务（abort）；
倒车规划失败检测：根据倒车服务 /agv_high_precision_reverse_controller/set_goal_pose 返回 success == false、服务超时（10s）或 /control/reverse/state == 4（ABORTED）中止任务。
在 state_running_behaviors.cpp 中捕获 flag_aborted，将 actionStatus 同步更新为 FAILED 并立即上报 uagv/v1/BYD/qaa0002/state。
同步在 CMakeLists.txt 和 package.xml 中补充 autoware_control_msgs 依赖。
2. 倒车规划失败后状态机卡死在 lock 态，无法接收新任务
问题：倒车规划失败后行为树切入 lock 故障态，导致后续无法继续接收新的倒车/前进任务。
修复：
在 state_running_behaviors.cpp 中，规划失败（PLANNING_FAILED）结算后清理订单状态并退回 idle 状态（而非进入 lock），允许直接接受新任务；
在 autoware_auto_server.cpp 中确保倒车失败时安全 abort 并归还 worker_loop 串行线程，不卡死后续 goal。
3. 前进任务未超时却提前报错 Stop mode switch f再在再在再在再在再在再再向  ailed
问题：客户端（state_running_behaviors.cpp）和服务端（autoware_auto_server.cpp）存在重复的 10s 前进超时判断，客户端 10s 就提前取消任务并触发 call_stop_mode()；且旧 goal 的 cancel 请求可能误取消正在执行的新 goal。
修复：
移除 state_running_behaviors.cpp 中重复的前进 10s 超时逻辑，统一由 autoware_auto_server.cpp 作为唯一超时判定源；
在 AutowareAutoServer::handle_cancel 中增加 active_goal_ == goal_handle 校验，防止旧句柄误抢占。
4. 到达终点后 actionStatus 停留在 RUNNING，未变为 FINISHED
问题：单次 state == 6 信号容易被后续状态覆盖丢失；倒车到达 /control/reverse/state == 3 未纳入服务端完成判定；OnReceiveOrder 主循环未检查服务端返回的 get_flag_finish()。
修复：
在 autoware_auto_server.cpp 中增加 arrival_latched_ 锁存 state == 6，并支持倒车模式 /control/reverse/state == 3（GOAL_REACHED）结合物理距离校验（<= 1.0m）完成 goal；
在 state_running_behaviors.cpp 中增加 target_arrived_ 锁存、get_flag_finish() 检查及 final_arrival_reported_ 去重，到达终点时同步更新 last_node_id 和 actionStatus = "FINISHED" 并立即上报。
5. 多段（先前进再倒车）任务切换时高频刷屏 & 状态回退为 INITIALIZING
问题：
publishers_agv_state.cpp 中停在目标点附近会每秒重复上报，且 autoware_state_callback 对残余 state == 6 每次都触发上报；
分段切换时新下发目标未及时保持 RUNNING。
修复：
在 publishers_agv_state.h 和 publishers_agv_state.cpp 中将 near_goal 改为边沿触发，且每个定时周期最多上报一次；
在 state_running_behaviors.cpp 中仅在 is_final_goal 到达时触发一次终点上报，并在目标下发与段间推进时立即保持/切换为 RUNNING。
6. connect_success_auto 高频重发新 UUID 引发 INITIALIZING <-> RUNNING 刷屏死循环
问题：RCS 高频下发带随机新 UUID 的 connect_success_auto，绕过了 last_action_id 去重，反复覆写 order_listener 状态为 INITIALIZING 并触发立即上报，与 RUNNING 反复抖动。
修复：
在 subscriber_instant_action.h 与 subscriber_instant_action.cpp 中增加 connect_auto_running_ 防重入锁与 3s 同目标点完成防抖：当前有活跃订单或正在执行 connect_success_auto 时直接忽略重复报文；
在 state_running_behaviors.cpp 中完善 connect_success_auto 的 INITIALIZING -> RUNNING -> FINISHED/FAILED 状态流转与距离校验；
同时排查出日志中 headerId: 845875 来自同 MQTT Broker 上另一个共用 qaa0002 的残留旧进程/其他实例，重启清理后恢复正常。

小提醒：正式上线前记得把 autoware_auto_server.cpp 里用于测试的 forward_planning_timeout_ms 默认值从 100000（100s）改回 10000（10s）。



ROS2_DEV_MQTT-3-23这个代码在收到action_type: 'CHARGE'这样的充电命令，如ros2 topic pub --once /uagv/v1/BYD/qaa0002/order vda5050_interfaces/msg/AGVOrder "{header_id: 0, timestamp: '2026-08-05T10:00:00+08:00', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', order_id: 'b32d7a42-2b1e-4b12-9531-31b6f226cee1', order_update_id: 0, zone_set_id: '22', nodes: [{node_id: '22_54', sequence_id: 0, released: true, actions: [], node_position: {x: 167.678558349609, y: -194.128631591797, theta: -2.69616770744324, map_id: '22', allowed_deviation_xy: 1.5, allowed_deviation_theta: 0.5}}, {node_id: '22_53', sequence_id: 2, released: true, actions: [{action_type: 'CHARGE', action_id: '5d962a1c-40e4-4a7d-9006-700720711bc6', blocking_type: 'HARD', action_parameters: []}], node_position: {x: 167.678558349609, y: -194.128631591797, theta: -2.69616770744324, map_id: '22', allowed_deviation_xy: 1.5, allowed_deviation_theta: 0.5}}], edges: [{edge_id: '22_54-22_53', sequence_id: 1, released: true, start_node_id: '22_54', end_node_id: '22_53', actions: [], max_speed: 1.0, orientation: 0.0, orientation_type: 'TANGENTIAL', rotation_allowed: true, trajectory: {degree: 1, knot_vector: [], control_points: [{x: 167.678558349609, y: -194.128631591797, weight: 1.0}, {x: 167.678558349609, y: -194.128631591797, weight: 1.0}]}, obstacle_avoidance_channel: 0}]}"
之后，给/uagv/v1/BYD/qaa0002/state上报的actionType状态改为CHARGE,当收到ros2 topic pub /uagv/v1/BYD/qaa0002/instantActions vda5050_interfaces/msg/AGVInstantActions "{header_id: 1, timestamp: '2026-08-05T10:02:00.000000', version: 'v1', manufacturer: 'BYD', serial_number: 'qaa0002', actions: [{action_type: 'start_charge', action_id: 'f9459907-a47a-49ca-a19e-c1aa7c5f0862', action_description: '', blocking_type: 'HARD', action_parameters: []}]}" --once
后上报的状态依旧是CHARGE当收到ros2 topic pub --once /uagv/v1/BYD/qaa0002/instantActions vda5050_interfaces/msg/AGVInstantActions "{header_id: 464, timestamp: '2026-11-18T14:28:12.200500', version: v1, manufacturer: BYD, serial_number: qaa0002, actions: [{action_type: stop_charge, action_id: 'a44a1a2d-401f-4edd-b3c7-7d32861f8abd', action_description: '', blocking_type: HARD, action_parameters: []}]}"后，上报CHARGE(finished)，当前任务被认为完成。或者在充电任务的过程中，收到取消任务ros2 topic pub --once /uagv/v1/BYD/qaa0002/instantActions vda5050_interfaces/msg/AGVInstantActions "{header_id: 2, timestamp: '2026-09-16T10:45:00.000000+08:00', version: v1, manufacturer: BYD, serial_number: qaa0002, actions: [{action_type: cancelOrder, action_id: cancel_001, blocking_type: HARD}]}"
上报的/uagv/v1/BYD/qaa0002/state中，actionType改为上报CHARGE(finished)
