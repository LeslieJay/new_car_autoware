# 桌面脚本统一启动入口

`desktop_run.launch.py` 对应 `../scripts/DESKTOP_RUN.sh` 中未注释的启动命令：

- `agv_to_rcs`：`autoware_pose_to_rcs_pose`、`autoware_auto_server`、`main`。
- `rosbridge_server`：`rosbridge_websocket_launch.xml`，默认地址 `0.0.0.0:9090`。
- 三个 `mosquitto_sub`：监听原 broker 的 `order`、`instantActions`、`state` 话题，QoS 1，并显示话题名。

默认 MQTT 连接参数与原脚本一致。此入口不启动原脚本中注释的 CAN、雷达、Autoware、自动 engage 和倒车规划；原脚本中未注释的后方行人预警和 YOLO 检测目前也未纳入此入口。它继承当前终端的 ROS 环境，统一输出到当前终端，Ctrl+C 由 launch 统一结束子进程，不再打开 GNOME 终端标签页。不要与原脚本重复运行。

```bash
cd ~/autoware
source /opt/ros/humble/setup.bash
colcon build --packages-select byd_launch
source install/setup.bash
ros2 launch byd_launch desktop_run.launch.py
```

可覆盖参数：`rosbridge_address`、`rosbridge_port`、`mqtt_host`、`mqtt_port`、`mqtt_username`、`mqtt_password`、`mqtt_topic_prefix`。例如关闭三个 MQTT 监听进程：

```bash
ros2 launch byd_launch desktop_run.launch.py enable_mqtt_monitor:=false
```

需要已安装 `agv_to_rcs`、`rosbridge_server` 和 `mosquitto_sub`。启动涉及 RCS 指令链路，实车启动由现场授权人员执行。此变更仅验证构建和 launch 解析，没有启动节点或访问 MQTT。

## 2026-12-08 主机启动验证进度（北京时间）

- 前置检查通过：安装后的 launch 存在；三个 RCS 可执行文件存在，`ldd` 未发现缺失库；`rosbridge_server` 可发现；`mosquitto_sub` 已安装。
- 主机检查：9090 端口当前无监听；`can0`、`can1` 均 UP；当前环境为 ROS 域 42、Cyclone DDS、`ROS_LOCALHOST_ONLY=0`。
- 环境已有提示：`install/can_dy_driver/share/can_dy_driver/local_setup.bash` 缺失。上述包仍可发现，但不能据此判定全部运行链路正常。
- 首次前置检查时未启动；用户随后明确回复“启动”，按原配置执行主机启动验证，结果如下。

### 实际启动结果：进程启动通过，完整业务就绪受阻

2026-12-08 17:11:31（Asia/Shanghai）在主机运行 `ros2 launch byd_launch desktop_run.launch.py`，域 42。日志：`/home/nvidia/.ros/log/2026-12-08-17-11-31-882201-nvidia-desktop-125713/`。只验证启动及被动观测，没有发送订单、目标、模式切换或模拟定位，没有修改被测实现和配置。

| 项目 | 证据与判定 |
| --- | --- |
| 子进程 | 8 个子进程连续运行超过 2 分 37 秒，无进程退出；PID 为 125763、125765、125767、125769、125771、125773、125775、125777。通过。 |
| ROS 图 | 可见 `/autoware_pose_to_rcs_pose`、`/autoware_auto_server`、`/agv_to_rcs_main`、`/rosbridge_websocket`、`/rosapi`、`/rosapi_params`。通过。 |
| MQTT 监听 | 三个 `mosquitto_sub` 均与原 broker 的 1883 端口建立 TCP ESTAB 连接；未主动发布测试数据，尚未验证订单/动作消息实际接收和 ACL。 |
| rosbridge | 本地 WebSocket 握手返回 `HTTP/1.1 101 Switching Protocols`；已有 `192.168.1.2` 客户端连接并订阅多个话题。服务可用。 |
| 定位与 RCS 初始化 | 6 秒被动采样中 `/localization/kinematic_state` 和 `/map_to_base_pose` 均为 0 条；前者仅发现转换节点自身预建的模拟发布端，日志显示模拟模式关闭。`main` 持续等待当前位姿，尚未进入后续状态上报初始化。业务就绪受阻。 |
| 客户端消息兼容 | rosbridge 报 `autoware_perception_msgs.msg` 缺少 `GateDetectionResult`；直接检查实际加载的工作区 Python 模块确认该类型不存在，该客户端订阅失败。其余订阅与 WebSocket 服务仍运行。 |
| 环境提示 | overlay 仍提示缺少 `can_dy_driver/local_setup.bash`；rosbridge 另有服务超时和线程默认值告警。未在本次任务修改。 |

源码解释：`agv_to_rcs/src/main.cpp` 先等待 `current_pose_listener->get_pose`，收到位姿后才初始化后续 MQTT 状态发布；原桌面脚本及新 launch 都不启动定位链路，因此本次主机缺少定位输入时无法证明完整业务正常。恢复条件为提供实际定位输入，重新检查位姿、RCS 初始化与状态上报；客户端缺失消息类型需与客户端期望的接口版本另行核对。

截至 17:14:51，本次 launch 保持运行，未做退出清理测试。仅启动验证不涉及行驶，车辆/挂车尺寸、载荷、地图与行驶性能未验证。

## 与 Autoware 一起启动

`desktop_and_parallel.launch.py` 在同一个 ROS launch 进程中依次加载
`parallel_bringup.launch.py` 与 `desktop_run.launch.py`，使用两者当前默认参数。
它会启动实车 CAN、Autoware、激光雷达、倒车控制和 RCS 指令链路；
只应由现场授权人员在确认没有重复运行的启动实例后使用。
两个子入口同时启动，没有额外的业务就绪等待。

```bash
ros2 launch byd_launch desktop_and_parallel.launch.py
```
