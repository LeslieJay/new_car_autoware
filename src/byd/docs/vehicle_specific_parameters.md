# 车型相关参数个性化配置说明

检查日期及复核日期：2026-12-17（Asia/Shanghai）  
工作区：/home/nvidia/autoware，源码 HEAD 26343702，含未提交修改。  
范围：当前源码中的默认 parallel_bringup.launch.py → autoware.launch.xml 及其 CAN、倒车、行人停车链；desktop_and_parallel.launch.py / desktop_run.launch.py 引入的 RCS 单列。下表是静态配置审查，未启动节点，未读取运行时参数，不能替代安装产物和在线参数核验。所有车辆自动行驶的速度绝对值上限为 2 m/s。

## 配置入口和个性化顺序

默认 vehicle_model=byd_vehicle、sensor_model=byd_sensor_kit；控制为 pure_pursuit + pid；规划使用 default preset（启用 simple_avoidance、goal_planner、obstacle stop/slowdown/cruise 等）。parallel_bringup 另引入 CAN、倒车控制和行人停车。desktop_run 引入 agv_to_rcs。车型更换应先核对车身/轮胎/转向实测，再核对传感器外参、底盘协议、规划约束、控制响应，最后检查对外规格与仿真模型。下列当前值仅表示源码文件值。launch 中的 FindPackageShare/find-pkg-share 解析安装环境；源码 include 链与当前已安装版本可能不同，本报告的“启用”均指默认源码配置启用，不表示已确认在线加载。

优先级：P0 为不匹配会直接影响碰撞包络、控制转换或限速；P1 为影响跟踪、停车或感知；P2 为仿真/对外描述及场景化配置。标定时要记录无挂车/带挂车、车身和挂车尺寸、载荷、轮胎、地图与测试版本。挂车工况需另核对铰接与扫尾，不能沿用无挂车结果。

## P0：车身与运动学

来源：/home/nvidia/autoware/src/launcher/autoware_launch/vehicle/byd_vehicle_launch/byd_vehicle_description/config/vehicle_info.param.yaml

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| wheel_radius 0.2165 m | 轮胎半径的车辆描述值；仅在消费该参数的轮速/里程算法中影响换算。当前 CAN 的命令比例由独立 scale 参数控制，修改此值不会自动修正 CAN 速度。 |
| wheel_width 0.125 m | 轮胎宽度的车辆描述值。VehicleInfo 的车身碰撞宽度公式不使用此值，而使用 wheel_tread + left_overhang + right_overhang；不能靠改轮宽扩大车身包络。 |
| wheel_base 1.008 m | 轴距决定曲率与转角换算、转弯轨迹；与倒车控制的 vehicle.wheel_base 必须一致。 |
| wheel_tread 0.835 m | 左右轮中心距，参与车身横向包络和运动学；误配影响边界和扫掠。 |
| front_overhang 0.546 m | 前轴至车头，决定前部碰撞和停车端部余量。 |
| rear_overhang 0.676 m | 后轴至车尾，决定倒车、转弯扫尾和后部碰撞余量。 |
| left_overhang / right_overhang 各 0.235 m | 车轮中心到两侧外缘；左右可能不对称，影响车道边界、侧向净距和障碍绕行。 |
| vehicle_height 2.4 m | 车辆高度描述，参与相关高度过滤/几何计算；不会自动保证所有规划器处理限高。载荷/挂车更高时，还需检查实际消费该参数的模块和独立高度阈值。 |
| max_steer_angle 1.0 rad | 最大可用转角，约束最小转弯半径、规划可行性和控制饱和；要与实际轮角及倒车控制、gate 对齐。 |

按当前几何参数计算的名义长为 2.230 m，宽为 1.305 m。这只是上述字段的算术结果，不是实测外廓；附件、货物和挂车须另计。VehicleInfo::createFootprint 以 base_link 对应的后轴参考点计算：车头 x=1.554 m、车尾 x=-0.676 m、左右边界 y=±0.6525 m。转向参数需分清前轮角、方向盘角和 CAN 原始量。上述公式已核对 /home/nvidia/autoware/src/core/autoware_core/common/autoware_vehicle_info_utils/src/vehicle_info.cpp 的 createVehicleInfo/createFootprint。

## P0：底盘指令协议及限幅

来源：/home/nvidia/autoware/src/byd/all_can_ws/can_ws/src/can_driver/config/can_params.yaml，默认由 parallel_bringup 的 can_driver_params_file 传入。

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| interface=can0、bitrate=250000、can0_use=true；interface1=can1、bitrate1=250000、can1_use=false | 必须匹配车辆线束、控制器通道和 CAN 波特率；错误会导致无反馈或无控制，不能靠软件限速弥补。 |
| control_frame_period_ms=20、control_cycle_sec=0.02 | 指令发送与加减速步长计算周期；须与 ECU 协议和实际调度周期一致。 |
| control_command_warn_timeout_ms=60、control_command_stop_timeout_ms=100 | 指令失联告警和零速抱闸帧触发时间；误配可能误停车或超时停得太晚。 |
| use_dynamic_acceleration_steps=true、default_acceleration_step_command=10、default_deceleration_step_command=10 | 控制帧加减速步长模式及回退值；直接改变底盘速度爬升/下降，须按 ECU 协议和制动试验标定。 |
| acceleration_step_counts_per_mps2=16.0、deceleration_step_counts_per_mps2=17.25 | 期望加减速度到 CAN 步长计数的换算；错误会改变实际加速/制动能力。 |
| speed_command_scale_forward / reverse 均 1000、speed_command_offset_forward / reverse 均 0 | 正反向速度到协议原始量的比例与零偏；符号、比例或零点错误可造成不动、超速或方向错误。 |
| steering_command_scale_left / right 均 5729.577951、steering_command_offset=0 | 左右转角到协议值的比例和零位；错误会造成直线跑偏、转向不足或超调。左右应分别核对。 |

还存在没有写进 can_params.yaml 的车型相关项：

| 参数/代码常量（当前值） | 影响及配置方式 |
| --- | --- |
| speed_upper_bound=2000（can_receiver.cpp 声明默认值，协议计数） | 速度编码后的绝对原始量上限；默认 scale=1000 且零偏为 0 时对应 2 m/s。改变 scale/offset 后不能仍把 2000 直接当作 2 m/s。 |
| trailer.hpp 的 trailer_num=1 | 当前 CAN 转向上限算法采用的挂车数量，不是运行时实际挂接状态；影响下述转角计算，需与真实工况一致。 |
| trailer.hpp 的 l=370、a=335、b=254、l1=1009（mm） | calculateTrailerAngle 使用 atan(l1 / (sqrt(n×(l²-a²))+b/2)) 计算限角；l/a 决定根号项、b 增大使角度上限减小、l1 为代码所称牵引车轴距，增大使角度上限增大。l/a/b 的确切机械测量点源码未充分定义，须按原设计核实，不能当成前述挂车几何字段的同义参数。 |
| trailer.hpp 的 max_trailer_angle=60；can_receiver.cpp 硬上限 1.04719758 rad | n>0 时前者被计算结果覆盖；n≤0 时数值仍经过 rad 硬上限截断。存在度/弧度语义混杂，不能直接把 60 作为 rad 的车型标定值。 |
| can_ws/src/params/trailer.param.yaml 的 n=5 | 在本次核对的 CAN 回调中，实际数量来自编译进程序的 trailer.hpp，不能仅修改此 YAML 就认定更新了 CAN 限角。 |

CAN 语音参数中，voice_frame_period_ms 控制最小发帧间隔；voice_status_bit_mask 决定“正在播放”的状态位；min_voice_duration_ms 为最短不可打断时长；max_voice_duration_ms 为播放超时；voice_post_finish_gap_ms 为两次播放间隔。这些随设备协议适配，不直接决定轨迹跟踪。

来源：/home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| nominal.vel_lim / on_transition.vel_lim 均 2.0 m/s | gate 正常/模式转换限速，必须满足全自动行驶速度绝对值 ≤2 m/s。 |
| reference_speed_points | 下列分段限幅的速度插值节点；改变车辆最高速度时，应连同各数组长度和物理含义检查。 |
| steer_cmd_lim、steer_rate_lim_for_steer_cmd | 最大转角和转角变化率；过大可能超出执行器能力，过小会跟不上轨迹。 |
| lon_acc_lim_for_lon_vel、lon_jerk_lim_for_lon_acc | 纵向加速度和 jerk 约束；关系到满载制动距离、平顺性和轮胎附着。 |
| lat_acc_lim_for_steer_cmd、lat_jerk_lim_for_steer_cmd、lat_jerk_lim_for_steer_rate | 横向动态约束；关系到转弯稳定性、货物/挂车侧向运动。 |
| steer_cmd_diff_lim_from_current_steer | 当前实际转角到目标转角的允许差；影响接管和状态切换时的突变限制。 |
| stop_hold_acceleration=-1.5、emergency_acceleration=-2.4、moderate_stop_service_acceleration=-1.5 | 停车保持、紧急和服务停车的减速度指令，须核实底盘可实现性及实际制动距离。 |

control/preset/default_preset.yaml 启用 collision_detector、lane_departure_checker 与 control_validator；AEB 和 obstacle_collision_checker 在该 preset 中关闭。因此不能把后两者的 YAML 数值当成当前保护能力。

## P1：传感器安装与定位

来源：/home/nvidia/autoware/src/launcher/autoware_launch/sensor_kit/byd_sensor_kit_launch/byd_sensor_kit_description/config/sensors_calibration.yaml 和 sensor_kit_calibration.yaml。

| 参数 | 车型相关影响 |
| --- | --- |
| base_link → sensor_kit_base_link 的 x=1.15341、y=0、z=2.0085、roll/pitch/yaw=0 | 车体参考点到传感器架的六自由度外参；车顶/安装架变化会系统性移动全部传感器点云与图像投影。 |
| sensor_kit_base_link → imu_link 的 x/y/z/roll/pitch/yaw | IMU 杆臂和安装姿态；影响姿态、加速度补偿和定位融合。 |
| sensor_kit_base_link → camera_front_120、camera_front_30、camera_lf、camera_lb、camera_rf、camera_rb、camera_back 各 camera_link 的 x/y/z/roll/pitch/yaw | 每台相机的六自由度外参；影响目标方位、融合、后方预警区域和碰撞空间位置。更换支架/镜头位置必须逐台重标定。 |
| 雷达外参和时间同步 | 同样影响点云配准及障碍位置；当前上述文件中的 rslidar_left/right 项为注释，需沿实际雷达 launch 和 TF 来源核对，不能把注释值当作当前生效值。 |

NDT 的 /home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/localization/ndt_scan_matcher/ndt_scan_matcher.param.yaml 中 sensor_points.required_distance=2.0、no_ground_points.z_margin_for_ground_removal=0.5、输出协方差及 validation.initial_to_result_distance_tolerance_m=1.5 受雷达安装高度、点云分布和地图质量影响；它们是定位标定项，不是车体尺寸本身。先核实实际加载的是该文件及定位输出，避免只按文件名推断运行值。

## P1：规划、速度与正向控制

来源：/home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/planning/scenario_planning/common/common.param.yaml

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| max_vel=2.0 m/s | 规划目标速度上限；按项目要求不得超过 2 m/s，倒车按绝对值核对。 |
| normal.min_acc=-1.0、normal.max_acc=0.5 | 正常减速/加速能力与舒适性；需按空载、满载和坡道较差工况实测。 |
| normal.min_jerk=-0.5、normal.max_jerk=0.5 | 正常加速度变化率，影响平顺性、货物稳定与跟踪误差。 |
| limit.min_acc=-2.4、limit.max_acc=1.0 | 规划允许的边界加减速；必须不超过真实底盘能力。 |
| limit.min_jerk=-1.5、limit.max_jerk=1.5 | 边界 jerk；过宽会导致实际执行困难，过窄会拉长停车距离。 |

来源：/home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/planning/scenario_planning/common/autoware_velocity_smoother/velocity_smoother.param.yaml

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| stop_decel=-1.0、min_decel_for_lateral_acc_lim_filter=-1.0 | 停点和曲线减速所假定的制动能力，影响减速起点。 |
| lateral_acceleration_limits=[0.6,…]、min_curve_velocity=0.5 | 曲线横向加速度上限及最低曲线速度；需按轮胎、载荷、重心、挂车核定。 |
| decel_distance_before_curve=3.5、decel_distance_after_curve=2.0 | 入弯提前减速与出弯延续距离；受执行延迟和车长影响。 |
| velocity_thresholds=[0.1,0.3,20,30]、steering_angle_rate_limits=[11.5,11.5,10.5,3.5] deg/s | 车速分段转向速率约束；必须和实际转角反馈、执行器速率一致。 |
| engage_velocity=0.25、engage_acceleration=0.5、engage_exit_ratio=0.5 | 起步接入时的速度/加速度及退出条件；影响低速起步和状态切换。 |
| stop_dist_to_prohibit_engage=0.5、stopping_velocity=0.3、stopping_distance=1.5 | 临近停点的起步抑制、低速接近与减速区；影响近点能否起步、最终停车精度。 |

来源：/home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/control/trajectory_follower/lateral/pure_pursuit.param.yaml

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| ld_velocity_ratio=1.4 | 增大时速度项前瞻距离增大，一般更平缓但可能增加弯道滞后。 |
| ld_lateral_error_ratio=3.6 | 横偏达到门槛后，增大横偏项的前瞻距离，避免大航向角切回路径；过大可能恢复缓慢。 |
| long_ld_lateral_error_threshold=0.5 m | 决定何时启用横偏前瞻项；与低速定位噪声和允许偏差有关。 |
| ld_curvature_ratio=4.0 | 代码以负的绝对曲率项缩短前瞻距离；增大系数会在弯道更明显缩短前瞻，并非延长。 |
| min_lookahead_distance=1.2、max_lookahead_distance=5.0、reverse_min_lookahead_distance=7.0 | 最小/最大前瞻距离；需适配轴距、转向延迟和低速工况。倒车由独立控制器承担时，reverse 参数不代表实际倒车控制。 |
| converged_steer_rad=0.1 | 判断转向已收敛的阈值，影响静止对轮和起步时机。 |
| goal_precision_distance=2.5、goal_precision_full_distance=1.0、goal_precision_max_vel=0.5、goal_precision_max_lat_err=0.3、goal_precision_min_lookahead_distance=0.7 | 终点附近收缩前瞻距离的区间、速度/偏差门槛和下限；影响终点横向误差、摆动和停车稳定性。 |

来源：/home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/control/trajectory_follower/longitudinal/pid.param.yaml

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| delay_compensation_time=0.33 | 底盘响应延迟补偿；过小使停车偏晚，过大可能提前制动。 |
| kp=1.0、ki=0.1、kd=0；max/min_out=±1.0、max/min_i_effort=±0.3 | 速度闭环增益与输出/积分饱和；影响跟踪误差、振荡和积分恢复。 |
| enable_integration_at_low_speed=false；current_vel_threshold_pid_integration=0.5、time_threshold_before_pid_integration=2.0 | 低速积分开关及速度/时间条件。开关关闭时不能把时间阈值描述为已经启用的低速积分功能。与低速死区、负载变化有关。 |
| smooth_stop_max_strong_acc=-0.5、smooth_stop_min_strong_acc=-0.8 | 平滑停车强减速计算的上下界；前者是较弱的边界，后者是较强的边界。 |
| smooth_stop_weak_acc=-0.2 | 接近停点时的弱减速，影响滑行距离与平顺性。 |
| smooth_stop_weak_stop_acc=-0.8 | 弱驻停制动命令，影响接近静止时是否继续滑行。 |
| smooth_stop_strong_stop_acc=-1.5 | 强驻停制动命令，影响最终制动与载荷冲击。 |
| smooth_stop_max_fast_vel=0.5 | 快速阶段速度阈值，影响强/弱减速阶段划分。 |
| smooth_stop_min_running_vel=0.01、smooth_stop_min_running_acc=0.01 | 运动状态判断的最小速度/加速度，过小受反馈噪声影响。 |
| smooth_stop_weak_stop_time=0.5 s | 预测停车时间与此值加延迟比较，决定强/弱减速切换；不是固定执行弱制动 0.5 s。 |
| smooth_stop_weak_stop_dist=-0.02、smooth_stop_strong_stop_dist=-0.05 | 弱/强停车阶段的距离条件，影响停点附近控制与越点后的制动。 |
| stopped_vel=0、stopped_acc=-1.5 | 停稳状态的速度/制动输出；加速度字段是否真正驱动车辆取决于 CAN/ECU 解释，不能将数值直接当作实测减速度。 |
| emergency_vel=0、emergency_acc=-2.4、emergency_jerk=-3.0 | 紧急状态的速度、减速度和 jerk 输出；按真实制动能力与指令执行方式验证。 |
| max_acc=1.0、min_acc=-2.4、max_jerk=1.5、min_jerk=-1.5 | 控制器纵向限幅，应与规划、gate、CAN、真实底盘一致。 |
| slope_source、max_pitch_rad=0.1、min_pitch_rad=-0.1 | 坡度补偿来源和限制，受车体 IMU 安装与坡道工况影响。 |

目标停车还需核对 goal_planner/goal_planner.param.yaml 中 th_arrived_distance=0.1、th_stopped_velocity=0.01、fixed_goal.request_length=3.0、fixed_goal.stop_margin=0：分别影响到达判定、停稳判定、固定终点预规划长度和停点偏移。goal_search.margin_from_boundary=0.75、object_recognition.collision_check_hard_margins=[0.6] 随车宽、载荷外廓和定位误差核定。该文件另有 pull_over_velocity=3.0，大于项目上限；是否进入当前固定终点路径须用实际模块状态和参数确认，不能仅凭 YAML 断定超速。

## P0/P1：独立倒车控制

来源：/home/nvidia/autoware/src/byd/agv_high_precision_reverse_controller/config/agv_high_precision_reverse_controller.param.yaml；parallel_bringup 引入该节点。倒车控制与正向 pure pursuit/PID 分开，需单独标定。

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| vehicle.wheel_base=1.008、planning.turning_radius=2.0 | 倒车几何和最小转弯能力；与 vehicle_info、实际最大轮角一致，否则路径不可执行或贴边。 |
| planning.path_resolution=0.02、min_path_length=0.10、max_path_length=100.0 | 路径采样精度和可接受长度；长度上限是任务范围而非车辆尺寸，采样间隔影响曲率/终点精度。 |
| planning.max_detour_ratio=1.35、max_detour_margin=0.80、max_extra_turn_rad=0.70、max_total_turn_rad=1.85、max_corridor_deviation=1.50 | 限制倒车绕行、额外转向和偏离通道；需依据车辆/挂车转弯包络及道路宽度验证。 |
| lateral.max_steering_angle=1.0、max_steering_rate=0.50、steering_offset=0 | 转角/速率约束和零偏；直接影响路径跟踪、起步对轮与直线跑偏。 |
| lateral.lateral_gain=1.20、heading_gain=1.80、softening_speed=0.15、steer_preview_time=0.24、curvature_smoothing_window=5 | 横偏/航向反馈、低速软化、转向延迟前瞻和平滑窗口；影响振荡、转弯滞后和终点误差。 |
| lateral.startup_steer_align_tolerance=0.08、startup_steer_align_timeout=1.5 | 起步对轮容差与超时，受执行器响应和转角反馈延迟影响。 |
| longitudinal.max_reverse_speed=0.35、caution_reverse_speed=0.10、min_creep_speed=0.035 | 倒车最高、预警降速和蠕行速度；需满足速度绝对值 ≤2 m/s，并按低速可控性标定。 |
| longitudinal.use_signed_reverse_velocity=true | 倒车速度命令符号协议；与 CAN/车辆接口不一致可能导致反向错误或不动。 |
| longitudinal.comfortable_deceleration=0.25、stop_margin=0.060、stop_trigger_distance=0.015、final_approach_distance=0.60 | 倒车提前减速、末端截停和最终接近区；受制动延迟、低速惯性和目标精度影响。 |
| longitudinal.max_acceleration=0.30、max_deceleration=0.50、speed_kp=1.50、speed_ki=0.20、integral_limit=0.50 | 加减速及速度 PI，需按空满载、坡道和手动刹车释放后的恢复行为验证。 |
| goal.distance_tolerance=0.020、yaw_tolerance=0.01745、stop_speed_tolerance=0.025、required_settled_cycles=10 | 终点距离/航向、停稳速度及连续周期判据；设得小于定位和执行重复精度会导致长期无法完成。 |
| safety.odometry_timeout=0.20、steering_timeout=0.50、rear_warning_timeout=0.50 | 反馈/预警消息失联阈值，需考虑传感器频率和网络延迟；不可仅为消除误停而放宽。 |
| safety.max_lateral_error=0.40、max_heading_error=0.60、overshoot_tolerance=0.200 | 跟踪偏差和越过终点保护，需适配通道宽度、车尾/挂车扫掠和定位误差。 |
| safety.max_stuck_time=-1.0 s | 已核对 high_precision_reverse_node.cpp：仅 >0 时进入进度停滞分支，当前源码配置关闭该分支。 |
| safety.min_stuck_progress=-1.0 m | 已核对构造函数将内部使用值钳制至至少 0.005 m；负值不会单独“关闭保护”。当前分支关闭由 max_stuck_time 决定。节点公开参数值与内部有效值可能不同。 |

## P1：障碍与行人停车包络

来源：/home/nvidia/autoware/src/byd/launch/config/pedestrian_safety_stop.param.yaml，默认 parallel_bringup 引入。

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| unknown/pedestrian 等类别的 enable_check | 决定哪些类别进入周边停车检查；应与传感器识别能力和安全策略匹配。 |
| 各类别 surround_check_front_distance / side_distance / back_distance（unknown 0.25 m；pedestrian 0.5 m） | 从车体外廓外扩的前、侧、后安全距离；必须计入制动距离、定位误差、载荷及挂车外廓。 |
| surround_check_hysteresis_distance=0.1、state_clear_time=0.3 | 解除停车的空间/时间滞回；影响障碍消失后恢复和反复启停。 |
| stop_state_ego_speed=0.1 | 判定近乎停止的速度阈值；需考虑车速反馈噪声。 |
| data_timeout_sec=0.5、fail_safe_on_data_timeout=false、stop_only_when_stopped=true | 数据失联和执行阶段的保护策略；这是安全策略而非单纯车型尺寸，车型适配时必须由安全负责人确认并做隔离验证。 |

规划 validator 的 rear_collision_checker 和 intersection_collision_checker 在默认 preset 中启用；前者的 common.ego.reaction_time、common.ego.max_deceleration、common.ego.nominal_deceleration 与后者的 icc_parameters.ego_deceleration 分别定义本车预测/减速假设，TTC 与点云高度/范围过滤影响风险判定和目标是否进入检查。不能据此保证真实底盘会按这些数值制动。前者文件位于 config/planning/scenario_planning/common/planning_validator/rear_collision_checker.param.yaml，后者同目录 intersection_collision_checker.param.yaml。需按实际车速、制动试验、传感器高度和挂车后端复核，不宜照搬通用乘用车数值。

## P2：RCS 对外车辆规格与仿真

desktop_run.launch.py 启动 agv_to_rcs；源码 main.cpp 直接加载 /home/nvidia/autoware/src/byd/ROS2_DEV_MQTT-3-23/ROS2_DEV_MQTT-3-23/ROS2_DEV_MQTT/ros2_vda5050_test/src/agv_to_rcs/src/agv_config.yaml。仅启动 parallel_bringup 时不应假定 RCS 已运行。

| 参数（当前值） | 车型相关影响 |
| --- | --- |
| max_linear_velocity=2.5、physical_parameters.speed_max=2 | RCS 速度检查/对外规格。前者高于项目 2 m/s 上限，须查明服务端语义与实际运行配置后统一；不能依赖它作为底盘最终限速。 |
| max_angular_velocity=0.5 | 对外最大转速/运行检查，需与最小转弯半径和速度匹配。 |
| type_specification.agv_kinematic=DIFE、agv_class=FORKLIFT、max_load_mass=2000 | 运动学类型、车型类别和额定载荷，对任务分配与规格显示有影响；随新车型更新。 |
| physical_parameters.acceleration_max=2、deceleration_max=2、width=0.8、length=1.2、height_max=0.5 | 对外动力学和尺寸。宽/长与 vehicle_info 计算值不一致；height_max 的业务语义需先查明，不能直接与车高 2.4 m 等同。 |
| high/low_distance_precision、high/low_angle_precision | RCS 到位精度档位；必须与定位/终点停车可实现精度一致。 |
| skip_navigation_distance_threshold=0.5 | 近目标直接跳过导航的距离阈值；过大可造成尚未到目标便判为完成。 |
| agv_position.map_id、sites、sites_num | 与部署地图/站点一致，否则任务目标可能定位错误。 |

仿真专用文件 /home/nvidia/autoware/src/launcher/autoware_launch/vehicle/byd_vehicle_launch/byd_vehicle_description/config/simulator_model.param.yaml 必须结合所选模型解释：

| 参数（当前值） | 影响与生效边界 |
| --- | --- |
| vehicle_model_type=IDEAL_STEER_VEL | 当前构造 SimModelIdealSteerVel(wheelbase)，直接以输入速度/转角计算运动；不模拟执行器迟滞和转向速率。只能验证理想运动学，不能证明实车停车/恢复响应。 |
| vel_lim=50、vel_rate_lim=7、steer_lim=1、steer_rate_lim=5 | 虽被节点声明，但未传入当前 IDEAL_STEER_VEL 模型，不构成该模型的速度/加速/转角/速率限幅。其他延迟模型会使用相应字段。不能写成当前仿真“实际允许跑到 50”或“已限到 50”。 |
| acc_time_delay=0.1、acc_time_constant=0.1 | 加速度响应模型的纯延迟/一阶时间常数；当前理想速度模型不用。DELAY_STEER_VEL 使用的是 vel_time_delay/vel_time_constant，不能用 acc 参数替代。 |
| steer_time_delay=0.24、steer_time_constant=0.27、steer_dead_band=0 | 延迟转向模型的死时间/一阶响应/死区；当前理想模型不用，修改它们不能在当前模型中验证真实转向迟滞。 |
| timer_sampling_time_ms=25 | 仿真更新周期，影响积分步长及离散运动结果。 |
| add_measurement_noise=false | 当前关闭测量噪声，结果不足以覆盖定位噪声影响。 |
| x_stddev=0.0001、y_stddev=0.0001 | 虽以 stddev 命名，当前代码直接写入 odometry.pose.covariance 的 X_X/Y_Y 对角项（方差，m²），不能将其当作噪声幅值或实车精度。随机位置噪声由独立 pos_noise_stddev 控制，且受 add_measurement_noise 开关控制。 |

依据：/home/nvidia/autoware/src/universe/autoware_universe/simulator/autoware_simple_planning_simulator/src/simple_planning_simulator/simple_planning_simulator_core.cpp 的 initialize_vehicle_model，以及 vehicle_model/sim_model_ideal_steer_vel.cpp。2 m/s 上限必须独立核验输入与反馈，不能依赖当前模型未消费的 vel_lim。

raw_vehicle_cmd_converter.param.yaml 在 autoware.launch.xml 中作为 simulator 组件参数传递；其中 accel/brake/steer map、max_throttle/max_brake、转向 PID/VGR 系数若实际启用均需按车型标定。默认真实 CAN 链不能仅凭此文件的存在认定使用了这些映射。

## 补充：默认简化绕障与挂车参数

来源：/home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/autoware_behavior_path_simple_avoidance_module/simple_avoidance.param.yaml。以下键均在 simple_avoidance 下。仅属于该模块，不能据此认定正向其他模块、倒车和所有碰撞检查均已支持挂车。

| 参数（当前值） | 影响与个性化依据 |
| --- | --- |
| lateral_margin=1.0 m | 车身与目标侧向余量，决定所需侧移；依赖外廓、定位和感知误差。 |
| longitudinal_margin_before_object_front=2.0 m | 完成侧移到障碍前沿的纵向余量，需覆盖车长和转向延迟。 |
| max_shift_length=5.0 m | 允许侧移上限，须满足道路宽度和实际可行驶区域。 |
| avoidance_start_distance_before_object_front=10.0 m | 理想侧移起点距离；过短来不及转向，过长会提前占用邻道。 |
| min_shifting_distance=5.0 m | 侧移最小纵向距离；影响曲率、跟踪和可用空间。 |
| shifting_lateral_jerk=1.5 m/s³ | 侧移距离计算的横向 jerk，需按执行器响应及载荷稳定性核定。 |
| min_shifting_speed=0.1 m/s | 计算侧移距离的最低假设速度，不是最低行驶速度。 |
| return_distance_after_object=4.0 m | 车尾通过障碍后延后回正距离；挂车须结合全链外廓检查。 |
| road_boundary_margin=0 m | footprint 到原始道路边界的附加净距；0 不表示可以越界，也不覆盖定位误差。 |
| lateral_execution_threshold=0.2 m | 偏移回零并结束模块的横偏容差。 |
| lateral_tracking_error_threshold=0.4 m | 跟踪偏差保护阈值，影响可用侧向余量与误停概率。 |
| lateral_tracking_grace_time=0.5 s | 跟踪偏差的容许过渡时间，需考虑控制响应和消息延迟。 |
| trailer.configuration_topic=/vehicle/status/trailer_configuration | 接收实际挂车配置的接口；没有消息不等于已证实无挂车。 |
| trailer.tractor_rear_axle_to_hitch=0.60 m | 后轴到牵引点距离，影响挂车轨迹和扫尾。 |
| trailer.type_names=[default] | 可用挂车类型表，必须与配置消息的类型及实测几何对应。 |
| trailer.types.default.width=1.305 m | 挂车宽度，决定侧向包络和可行净距。 |
| trailer.types.default.axle_to_body_front=1.00 m | 轴到挂车前缘距离，影响前部扫掠。 |
| trailer.types.default.axle_to_body_rear=0.70 m | 轴到挂车后缘距离，影响扫尾和完全通过障碍的时机。 |
| trailer.types.default.front_hitch_to_axle=0.90 m | 前连接点到挂车轴距离，影响铰接运动学和内轮差。 |
| trailer.types.default.axle_to_rear_hitch=0.60 m | 轴到后连接点距离，影响下一节挂车轨迹。 |
| trailer.types.default.max_articulation_angle_deg=45° | 铰接角上限，不是牵引车轮角，不能与 max_steer_angle 互换。 |
| trailer.footprint_sampling_interval=0.50 m | 挂车扫掠采样间隔；过粗易漏检，过细增加开销。 |
| trailer.lateral_search_resolution=0.10 m | 侧移搜索步长，影响解精度与计算量。 |
| trailer.return_search_resolution=0.50 m | 回正位置搜索步长，影响回正距离与计算量。 |
| trailer.max_extra_return_distance=20 m | 挂车延后回正的最大额外距离，过短可能无可行解。 |
| trailer.max_planning_time_ms=20 ms | 挂车搜索预算，不等于整条规划链周期。 |
| trailer.stationary_speed_threshold=0.05 m/s | 挂车配置处理的静止速度门槛，受反馈噪声影响。 |

配置明确把 default 挂车几何标为“仅用于接口和仿真验证”，不可作为实车尺寸交付。manager.cpp 已声明并加载这些参数；实际挂接配置尚未核验。它与 CAN 编译期 trailer.hpp 是独立来源，不会自动同步。

## 补充：障碍停车、道路边界与到达判据

来源：/home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner/obstacle_stop.param.yaml；键位于 obstacle_stop 下。

| 参数（当前值） | 影响 |
| --- | --- |
| stop_planning.stop_margin=5.0 m | 障碍前期望纵向停车余量，需结合车头参考点、制动和任务距离。 |
| stop_planning.terminal_stop_margin=0.6 m | 终点附近的障碍停车余量，不是目标到达误差。 |
| stop_planning.min_behavior_stop_margin=5.0 m | 行为停车余量处理的下限，应与上游停车点对照。 |
| stop_planning.min_on_duration=0.4 s | 触发停车决定的持续时间，等待须纳入响应距离。 |
| stop_planning.min_off_duration=0.7 s | 取消停车决定的时间滞回，影响障碍解除后的恢复。 |
| stop_planning.object_type_specified_params.unknown.limit_min_acc=-1.0 m/s² | UNKNOWN 目标的独立减速度边界，不能仅核对 common.limit。 |
| obstacle_filtering.lateral_margin.nominal.default/unknown=0.15 m、pointcloud=0.20 m | 碰撞横向余量，需与绕障所留净距共同验证。 |
| obstacle_filtering.detection_height.top_limit.default/unknown=2.6 m | 障碍高度上限，不随 vehicle_height 自动更新；高车/高载荷需复核。 |
| obstacle_filtering.detection_height.bottom_limit=-0.15 m | 高度过滤下限，受雷达高度、地面起伏和坐标系影响。 |

道路边界检查来源：/home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/control/lane_departure_checker/lane_departure_checker.param.yaml。

| 参数（当前值） | 影响 |
| --- | --- |
| footprint_margin_scale=1.0 | 按位姿协方差扩张 footprint 的系数，需结合定位不确定性。 |
| footprint_extra_margin=0 m | footprint 固定外扩量，影响贴边与扫掠余量。 |
| max_deceleration=2.8 m/s² | 停车距离预测假设，不是实测能力；与规划边界 2.4 不同，需由试验解释差异。 |
| delay_time=1.3 s | 停止预测延迟，影响检查距离，须覆盖实际响应链。 |
| boundary_types_to_detect=[curbstone] | 被检查的地图边界类型；没有相应标签不能保证覆盖。 |

该文件 boundary_departure_checker=true，但 will_out_of_lane_checker=false、out_of_lane_checker=false，不能将节点启动等同于全部道路偏离检查开启。

统一到达判据来源：/home/nvidia/autoware/src/launcher/autoware_launch/autoware_launch/config/planning/mission_planning/mission_planner/mission_planner.param.yaml。byd_vehicle_state 的 vehicle_state.launch.py 共享加载该文件。

| 参数（当前值） | 影响 |
| --- | --- |
| arrival_check_lateral_distance=0.02 m | 目标系横向到达容差，需与定位/控制精度匹配。 |
| arrival_check_longitudinal_undershoot_distance=0.02 m | 未到目标时允许的纵向距离。 |
| arrival_check_longitudinal_overshoot_distance=0.02 m | 越过目标后允许的纵向距离。 |
| arrival_check_angle_deg=1° | 航向到达容差；此处用度，倒车 goal.yaw_tolerance 用弧度。 |
| arrival_check_duration=1.0 s | 条件持续时间，影响正式到达上报时刻。 |

goal_planner 的 0.1 m、倒车控制的 0.02 m 与上述目标系判据处于不同环节，不能当作唯一的全系统到达阈值。

## 补充：雷达设备与后方图像预警

雷达源码入口：/home/nvidia/autoware/src/imu_lidar/src/rs_ws/src/rslidar_sdk/launch/start_3.py，加载同包 config/config_top.yaml、config_left.yaml、config_right.yaml。

| 参数 | 影响 |
| --- | --- |
| lidar_type（top=RSHELIOS；left/right=RSAIRY） | 驱动解码型号，必须与硬件匹配。 |
| device_ip、msop_port、difop_port、imu_port | 数据/配置/IMU 通信端点，随线束网络适配，各雷达须分别核对。 |
| ros_frame_id（top=sensor_kit_base_link；left/right=rslidar_left/right） | 点云坐标语义，必须有唯一且正确的对应 TF；更改名字不等于转换坐标。 |
| min_distance=0.2、max_distance=200 m | 接收点云距离范围，影响近车盲区和远距噪声。 |
| start_angle=0、end_angle=360° | 接收视场范围，屏蔽自车反射时要避免丢失近车障碍。 |
| use_lidar_clock=false、ts_first_point=true | 系统/雷达时间及首/末点时间语义，影响定位和多传感器同步。 |

左右雷达 xacro 与 YAML 外参项均被注释，实际空间变换可能由其他节点提供，本次未确认完整来源；车型迁移需补证，不能使用注释值代替。

后方预警来源：/home/nvidia/autoware/src/didrive_perception/didrive_rear_pedestrian_warning/config/bounds.param.yaml。didrive_perception.launch.xml 默认启用并明确传入该文件。

| 参数（当前值） | 影响 |
| --- | --- |
| stop_zone_coords=[150,1200,300,850,1300,850,1300,1200] | 像素停车区域，决定输出 STOP；需按相机安装、分辨率和车尾/挂车遮挡重新标定，不是米制距离。 |
| caution_zone_coords=[300,850,419,500,1300,500,1300,850] | 像素减速区域，输出 CAUTION，倒车控制据此使用 caution_reverse_speed。 |
| warning_zone_coords=[419,500,664,75,1300,75,1300,500] | 像素预警区；当前倒车控制不因 WARNING 本身降速。 |
| input_timeout_sec=3.0 s | 输入/同步超时日志阈值，不能等同于倒车 rear_warning_timeout 停车保护。 |
| sync_diff_warn_sec=0.2 s | 图像/检测时间差告警阈值，当前使用点不是拒绝数据或自动停车条件。 |
| use_sensor_qos_for_image=true | 图像订阅 QoS，影响能否收到相机数据，须随发布策略核对。 |

## 重复量与验收检查清单

1. 几何：实测车辆外廓、轴距、轮距、轮胎、转向极限；同步核对 vehicle_info、倒车 wheel_base/max_steering_angle、gate 转角和规划转弯半径。挂车另记录连接点、轴距、宽高、载荷和扫掠。
2. 执行：在隔离环境核对 CAN 正反向速度符号、比例、零点、转角左右比例、反馈延迟、最大转角/速率、制动能力；将规划、smoother、正向 PID、倒车 PI、gate 的限幅与实测能力对齐。
3. 感知定位：逐个核对 TF 外参、雷达/相机视场和时间同步；用地图及静态目标检查坐标位置，确认 NDT、后方预警和障碍停车区域。
4. 速度与外廓：所有自动行驶区间核验底盘反馈速度绝对值 ≤2 m/s；RCS 2.5 与 goal_planner pull_over 3.0 是待核对配置，不可直接视为当前已超速；仿真 vel_lim=50 在当前理想速度模型中不生效，须另核验限速。分别记录无挂车和挂车结果。
5. 验证次序：只读核对实际安装产物/节点参数 → 最小构建与单元回归 → 安全隔离的 planning 闭环 → logging 同源回放。仿真前核实 DDS、桥接、CAN/底盘接口隔离；仅设置 ROS_DOMAIN_ID 不足以证明隔离。本次未执行任何构建或仿真。

## 本次结论边界

本报告已对照参数声明、关键使用点和默认 include 链复核，但不是对全部包、全部参数和全部运行分支的穷举。本次补充主要遗漏项并保留边界；源码工作区存在并行变化，本文数值是读取时快照，不代表冻结版本。

本报告基于当前远程源码和 YAML；没有改变源码或运行参数，没有启动节点、实车或底盘，也未切换驾驶模式。工作区已有未提交修改，本轮仅更新本文件。实际加载值、车辆/挂车实测数据、RCS 规格语义和仿真隔离状态尚需后续核实。

## 复核记录与剩余事项

2026-12-17：原文不能作为完整迁移手册。本轮已修正理想仿真参数生效范围、wheel_width/车身包络和 wheel_radius/CAN 换算关系、倒车停滞保护关闭与内部钳制的区别；补充 CAN 原始量限速及编译期挂车配置、简化绕障挂车几何、统一到达判据、后方预警像素区域和障碍高度过滤；拆解原先未逐项解释的平滑停车参数。

尚需补证：实际节点参数/产物版本、左右雷达变换来源、CAN l/a/b 的机械测量定义、真实挂接消息、空满载实测能力和 RCS 规格业务语义。上述事项不阻塞文档交付，但在对应车型适配前必须补齐。未因静态复核判定仿真或实车验收通过。

关键源码依据：

| 结论 | 源码入口/使用点 |
| --- | --- |
| 车体包络公式 | /home/nvidia/autoware/src/core/autoware_core/common/autoware_vehicle_info_utils/src/vehicle_info.cpp：createVehicleInfo、createFootprint |
| CAN 编码与挂车限角 | /home/nvidia/autoware/src/byd/all_can_ws/can_ws/src/can_driver/src/can_receiver.cpp：构造函数、calculateTrailerAngle、control_cmd_callback；同包 include/can_driver/trailer.hpp |
| 倒车有效值与停滞保护 | /home/nvidia/autoware/src/byd/agv_high_precision_reverse_controller/src/high_precision_reverse_node.cpp：构造函数、max_stuck_time_ > 0 分支 |
| 挂车几何加载 | /home/nvidia/autoware/src/universe/autoware_universe/planning/behavior_path_planner/autoware_behavior_path_simple_avoidance_module/src/manager.cpp：trailer 参数声明和配置订阅 |
| 理想仿真模型 | /home/nvidia/autoware/src/universe/autoware_universe/simulator/autoware_simple_planning_simulator/src/simple_planning_simulator/simple_planning_simulator_core.cpp：initialize_vehicle_model；同目录 vehicle_model/sim_model_ideal_steer_vel.cpp |
| 后方预警区域/超时 | /home/nvidia/autoware/src/didrive_perception/didrive_rear_pedestrian_warning/src/rear_pedestrian_warning_node.cpp：参数加载、同步告警、区域判定 |
| 到达判据加载 | /home/nvidia/autoware/src/byd/byd_vehicle_state/launch/vehicle_state.launch.py：mission_planner_config_file、parameters |
