# `bev_homography.param.yaml` 参数说明文档

本文档说明 `config/bev_homography.param.yaml` 中各项参数的含义与调参建议。参数按用途分为 **7 组**，其中**日常调参主要调整第 3 组和第 5 组**，改完重启预警节点即可生效，无需重新编译。

---

## 一、相机内参（标定自动生成，一般不要手改）

| 参数 | 示例值 | 含义 |
|---|---|---|
| `camera_preset` | `bus12` | 标定脚本使用的内参预设名称（仅记录用途） |
| `image_width` / `image_height` | `1920` / `1200` | 标定时的参考分辨率；若实际输入分辨率不同，节点会自动按比例缩放内参 |
| `camera_K` | 9 个浮点数 (3×3) | 原始鱼眼相机内参矩阵 `[fx, 0, cx, 0, fy, cy, 0, 0, 1]` |
| `camera_D` | 4 个浮点数 | Kannala-Brandt 鱼眼畸变系数 `[k1, k2, k3, k4]` |
| `camera_P` | 9 个浮点数 (3×3) | 去畸变后的等效针孔内参矩阵，用于点去畸变与投影 |

---

## 二、相机姿态与地面单应矩阵（标定自动生成，一般不要手改）

| 参数 | 示例值 | 含义 |
|---|---|---|
| `camera_height_m` / `camera_pitch_deg` / `camera_yaw_deg` / `camera_roll_deg` / `camera_x_offset_m` | `2.1` / `43.4` / `0.0` / `0.0` / `0.0` | 标定记录的镜头安装高度与姿态角（便于复查；运行时真正起作用的是下面两个单应矩阵 `H`） |
| `camera_y_offset_m` | `0.0` | 镜头相对车尾保险杠的纵向偏移（米，向车后为正），用于约束 BEV 渲染的最近有效地面边界 |
| `H_img_to_ground` | 9 个浮点数 (3×3) | **核心矩阵**：将去畸变后的图像像素 `(u, v)` 映射到地面真实物理坐标 `(X_g, Y_g)`（单位：米；`X_g` 向右为正，`Y_g` 车尾正后方为正） |
| `H_ground_to_img` | 9 个浮点数 (3×3) | `H_img_to_ground` 的逆矩阵，把地面米坐标反投影回图像，用于生成 BEV 俯视图和左屏贴地引导线 |

---

## 三、物理预警走廊尺寸（★ 最常现场调参）

单位全部为**米**：

| 参数 | 示例值 | 含义 |
|---|---|---|
| `vehicle_width_m` | `1.45` | 自车车身宽度（决定 BEV 底部 `EGO` 框宽度和走廊基准宽） |
| `lateral_margin_m` | `0.25` | 走廊**单侧**额外安全余量；最终判定走廊总宽 = `vehicle_width_m + 2 × lateral_margin_m`（例如 `1.45 + 0.50 = 1.95m`，即 `X_g ∈ [-0.975m, +0.975m]`） |
| `stop_max_dist_m` | `1.5` | **红区 `STOP`（等级 3）** 最远距离：`0 ~ 1.5m` |
| `caution_max_dist_m` | `3.5` | **橙区 `CAUTION`（等级 2）** 最远距离：`1.5 ~ 3.5m`（注：`agv_simple_reverse_planner` 在 `>= CAUTION` 即会停车） |
| `warning_max_dist_m` | `6.0` | **黄区 `WARNING`（等级 1）** 最远距离：`3.5 ~ 6.0m` |

---

## 四、2D 梯形兜底坐标（仅回退模式生效）

| 参数 | 含义 |
|---|---|
| `stop_zone_coords` / `caution_zone_coords` / `warning_zone_coords` | 由 `H` 反算出的原始图像 4 顶点 `[左下, 左上, 右上, 右下]` 像素坐标；**仅在 `use_bev_mode: false` 时生效**，BEV 模式下不参与计算 |

---

## 五、检测过滤、接地判定与时序防抖（★ 调灵敏度与防误停）

| 参数 | 示例值 | 含义 |
|---|---|---|
| `use_bev_mode` | `true` | `true` 使用 BEV 物理地面坐标判定；`false` 回退为 2D 梯形底边判定 |
| `enable_class_filter` | `false` | 是否启用类别白名单过滤；`false` = **全类别生效**（含 `255` 未知类别） |
| `allowed_labels` | `[0, 1, 2, 3, 5]` | 仅当 `enable_class_filter: true` 时生效的白名单类别（`0=Pedestrian, 1=Bicycle, 2=Car, 3=Truck, 5=Bus`） |
| `min_confidence` | `0.20` | 预警节点的最低置信度门槛（低于此值的框在左图画细灰框、不参与报警）。*注：若上游 `didrive_yolo_detector/config/yolo26_detector.param.yaml` 的 `score_threshold` 更高（如 `0.25`），则低于 `score_threshold` 的目标在上游已被过滤，需同步调低上游才生效* |
| `min_box_width_px` / `min_box_height_px` | `20` / `25` | 过滤宽高小于该像素值的极小噪声框 |
| `bottom_edge_trim_ratio` | `0.15` | 检测框底边**左右各内缩比例**；`0.15` 表示去掉左右各 15% 的框边空白，只用底边中间 **70%** 做接地判定（越大越不容易被侧方物体蹭边触发，越小越保守） |
| `bottom_sample_points` | `5` | 在内缩后的底边上均匀采样的点数（5 个白点），每个点都会投影到地面算坐标 |
| `bottom_truncation_margin_px` | `6` | 近场截断兜底规则：若检测框底边贴近图像最下沿（距离底部 `<= 6px`），说明目标极近、脚/轮已被画面截断，只要横向落入走廊就直接判 `STOP` |
| `min_corridor_overlap_m` | `0.05` | 目标投影到地面后的底边线段，至少要与走廊有 `5cm` 的横向重叠（或底边中心直接落入走廊内）才判定侵入走廊 |
| `trigger_confirm_frames` | `2` | **升级防抖帧数**：高风险等级需连续出现 `2` 帧才真正输出报警（防止单帧闪烁急停） |
| `clear_confirm_frames` | `5` | **恢复防抖帧数**：连续 `5` 帧无障碍/降级才恢复低等级（防止目标在边界抖动导致频繁启停） |

---

## 六、双视角调试图配置（仅影响 RViz 显示，不影响报警逻辑）

| 参数 | 示例值 | 含义 |
|---|---|---|
| `publish_debug_image` | `true` | 是否发布 `/perception/rear_pedestrian_warning/debug_image`（实车部署若需节省 CPU/带宽可改 `false`） |
| `show_bev_dual_view` | `true` | `true` 输出左右双屏（实车倒车影像 + BEV 俯视图）；`false` 仅输出左屏相机图 |
| `bev_width_px` / `bev_height_px` | `520` / `720` | 右屏 BEV 俯视图的画布像素尺寸 |
| `bev_px_per_m` | `80.0` | BEV 比例尺（每米对应 `80` 像素；值越小俯视图可视范围越广） |
| `bev_bumper_margin_px` | `64` | BEV 底部留给自车车尾图标（`EGO` 框）的像素高度 |

---

## 七、输入超时与通信监控参数

| 参数 | 示例值 | 含义 |
|---|---|---|
| `input_timeout_sec` | `3.0` | 超过 `3s` 未收到图像、目标或未完成时间同步，则打印告警日志 |
| `warn_interval_sec` | `5.0` | 同类告警日志的节流间隔（每 `5s` 最多打印一次，防刷屏） |
| `sync_diff_warn_sec` | `0.2` | 图像与 YOLO 检测框的时间戳差超过 `0.2s` 时打印延迟告警 |
| `use_sensor_qos_for_image` | `true` | 图像订阅使用 `sensor_data (BestEffort)` QoS，匹配相机驱动发布策略 |
