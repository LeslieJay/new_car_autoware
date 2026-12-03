# Simple Avoidance 模块说明

本文档说明 `autoware_behavior_path_simple_avoidance_module`（以下简称 **Simple Avoidance**）的设计动机、与原版 `autoware_behavior_path_static_obstacle_avoidance_module`（以下简称 **Static Avoidance**）的差异，以及各改动的原因。

## 1. 模块定位

Simple Avoidance 是 BYD 为**封闭道路低速 AGV** 场景定制的精简绕障模块。它保留 Autoware behavior path planner 的核心能力——基于 `PathShifter` 生成横向偏移路径——但去掉了原版模块中大量面向开放道路、多目标、人机协同的复杂逻辑。

当前默认 preset 启用 Static Avoidance 和 Avoidance by Lane Change。回归时选用
`simple_avoidance_acceptance` preset，独立启用 Simple Avoidance，并为无挂车车型打开对向借道。

已承诺机动保持阶段和借道侧。整车通过后继续回正，目标未通过且跟踪不确定时沿承诺路径制动。
原车道回正段出现后续静态目标时，可在原回正终点之后最多延长 20 m，优先保持出绕和偏移段。
已开始回正时，从实测位置和航向接续，保持当前横向偏移或接回原借道偏移，再于越过障碍后回正。候选检查覆盖回正后净空，短接续段按曲率限制速度，并保留发布时的接续采样点。跟踪偏差超过接续容差时，按实测位姿检查当前外廓和前向扫掠空间。达到模块跟踪误差上限、外廓或前向扫掠检查失败时沿用安全停车。
找不到可行路径时保留机动并请求停车，条件解除后再次检查。

在工作区根目录运行独立 ROS domain 仿真：

```bash
src/byd/obstacle_avoidance_limit_test/run_dual_avoidance_test.sh \
  --config src/byd/obstacle_avoidance_limit_test/config/simple_avoidance_acceptance.yaml \
  --cases empty,borrow,delay_before_return --repeats 1
```

用例使用 hy_1031 906/907 路段、BYD 无挂车仿真车型和独立运行目录。成功条件包括实际
approved + RUNNING、整车回归、完整到达和速度绝对值不超过 2 m/s。带挂车仍走既有规划分支。

左右同向宽度扫描使用独立生成的三车道地图，支持在原车道可行时保留原走廊，
短过渡的车头扫掠触线时，先尝试在原车道内拉长过渡。仍放不下时，按所需偏移量借用一侧合法邻道。
测试入口会保存地图、每档障碍物参数、
已执行行为路径、实测车身跨线深度和终点误差。

```bash
src/byd/obstacle_avoidance_limit_test/run_dual_avoidance_test.sh \
  --config src/byd/obstacle_avoidance_limit_test/config/simple_avoidance_width_scan.yaml
```

地图生成依赖 Python `pyproj`。扫描两侧各 1.0、2.0、2.9、3.2、3.6 m，
仿真用 BYD 无挂车车型和 1 m/s 设定速度。障碍用例要求模块获批执行、整车通过并回归。
终点认可路由 ARRIVED，或在目标 5 cm 内以不超过 0.02 m/s 的速度保持至少 1 秒。

---

## 2. 总体对比

| 维度 | Static Avoidance（原版） | Simple Avoidance（本模块） |
|------|--------------------------|----------------------------|
| 代码规模 | ~8000 行（scene + utils + shift_line_generator + debug） | 以 PathShifter 为核心，含挂车几何与回正恢复 |
| 参数数量 | 300+ 项（按对象类型、策略分组） | 少量核心参数与拖车参数 |
| 目标处理 | 多目标，复杂过滤链 | **单活动目标，锁定最近有效目标，可绕性后判定** |
| 对象类型 | 按 PEDESTRIAN / CAR / TRUCK 等分别配置 | 不区分类型，统一处理 |
| 偏移线生成 | AvoidOutline → merge/trim/combine 多阶段 | 直接生成 avoid + return，两者与已注册线冲突合成 |
| RTC 审批 | 支持左右侧 RTC，ambiguous 车辆需人工批准 | **无 RTC**，`isExecutionReady()` 恒为 true |
| 安全检查 | 相邻车道来车、对向车、hysteresis | 借用走廊占用、对象与车身扫掠碰撞、道路边界检查 |
| 速度规划 | insertPrepareVelocity / insertWaitPoint / insertStopPoint 等 | 正常绕障不改速度；承诺前仅对障碍物相关且制动可行的失败插入停车点 |
| 状态机 | avoid / yield / stop / wait-and-see | IDLE / CANDIDATE / COMMITTED / RETURNING |
| 不可行时行为 | 插入等待点或停车点 | 承诺前按失败原因处理，承诺后沿现有连续几何制动并保持状态 |
| 感知丢失补偿 | 有（compensateLostTargetObjects） | 锁定目标短时保持；回正期间仍刷新并接管后续目标 |
| 适用场景 | 开放道路、多类型障碍物、需人机协同 | 封闭道路、低速 AGV、环境可预期 |

---

## 3. 算法流程对比

### 3.1 Static Avoidance 流程（简化）

```mermaid
flowchart TD
    A[感知对象] --> B[多条件过滤<br/>类型/速度/车道/goal距离/parked判定]
    B --> C[多目标存储 + 感知丢失补偿]
    C --> D[ShiftLineGenerator<br/>AvoidOutline 生成]
    D --> E[PreProcess<br/>merge / fillGap / combine / trim]
    E --> F[PathShifter 生成路径]
    F --> G[安全检查<br/>相邻车道/对向车]
    G --> H{通过?}
    H -->|否| I[yield / stop / wait]
    H -->|是| J[RTC 审批]
    J --> K[速度插入<br/>prepare / avoid / return]
    K --> L[输出路径]
```

### 3.2 Simple Avoidance 流程

```mermaid
flowchart TD
    A[感知对象] --> B[简单过滤<br/>速度/车道/纵向距离/横向重叠]
    B --> C[刷新活动目标<br/>短时丢失保持/通过后接管下一目标]
    C --> D{有目标?}
    D -->|否| E[透传上游路径]
    D -->|是| F[calcShiftLength<br/>计算偏移量]
    F --> G[checkFeasibility<br/>jerk 距离 vs 障碍物距离]
    G --> H{可行且邻道安全?}
    H -->|否| N{满足条件停车矩阵?}
    N -->|是| O[在目标前插入停车点]
    N -->|否| E
    H -->|是| I[buildShiftLines<br/>avoid + return 两条线]
    I --> J[mergeShiftLines<br/>保留前缀/裁剪冲突尾段]
    J --> K[PathShifter 生成路径]
    K --> L[当前车道 + 绕障侧同向邻道<br/>统一边界与可行驶区域]
    L --> M[输出路径]
```

核心差异：**Simple Avoidance 保持轻量状态机**，单周期只规划一个目标；不可行时不覆盖已承诺轨迹，
按条件停车矩阵处理失败，不引入 RTC 和完整 lane-change/RSS 状态机。

---

## 4. 逐项改动说明

### 4.1 目标检测：从多目标复杂过滤到最近有效单活动目标

**原版**（`filterTargetObjects` 等）检查：

- 对象类型（行人/自行车/车辆/未知等分别配置）
- 是否静止、是否稳定（UNSTABLE_OBJECT）
- 是否在 ego 车道内/外
- 距 goal 距离（`object_check_goal_distance`，实测常导致 `TOO_NEAR_TO_GOAL`）
- parked vehicle 判定（`shiftable_ratio`、`th_offset_from_centerline`）
- ambiguous vehicle → wait-and-see 或 RTC 人工批准

**本模块**（`detectTarget()`）检查：

1. 速度 < `th_moving_speed`（默认 0.5 m/s）
2. 对象在当前 route lanelet 内
3. 纵向距离在 `[min_forward_distance, max_forward_distance]` 内
4. 横向与自车有重叠（`overlap < ego_half_width + lateral_margin` 才需要绕）
5. 多个满足条件时取**纵向最近**的一个

偏移空间、纵向距离、邻道存在性和候选碰撞在目标锁定后检查。即使当前不可绕，最近障碍物仍
保持为活动目标，以便模块对它执行条件停车，而不是跳过它去绕更远目标。

**为什么这样改：**

- 封闭道路 AGV 场景障碍物类型相对固定，无需按 CAR/TRUCK/UNKNOWN 分别调参
- 原版过滤链路过长，任一条件不满足即 `targets=0`，调试成本高（参见 `static_obstacle_avoidance_module/notes.md` 中的分层诊断）
- 单目标策略降低 PathShifter 多 shift line 合并/冲突的复杂度
- 去掉 goal 距离过滤，避免仿真中障碍物跟随 ego 前方时因距 goal 近而被误过滤

### 4.2 偏移量计算：从道路边界自适应到固定公式

**原版** `calcShiftLength()` 流程：

```
getAvoidMargin() → overhang_dist ± margin → max_left/right_shift_length 截断
```

需考虑路肩距离、hard/soft margin、对象类型 margin 等。

**本模块** `calcShiftLength()`：

```cpp
right_shift = min(0, obstacle_min_lateral - ego_half_width - lateral_margin)
left_shift  = max(0, obstacle_max_lateral + ego_half_width + lateral_margin)
```

横向左为正。计算使用障碍物外形投影，每侧取满足净距的最小偏移量。超出
`max_shift_length` 则丢弃该侧候选。优先使用不越原车道的候选，再比较借道候选。

### 4.3 偏移线生成：去掉 ShiftLineGenerator 多阶段处理

**原版** 经 `ShiftLineGenerator` 生成 AvoidOutline（al_avoid + al_return），再经：

- `applyMergeProcess` — 相邻 outline 合并
- `applyFillGapProcess` — 填补时序空隙
- `applyCombineProcess` — 与已注册线去重
- `applyTrimProcess` — 小偏移过滤、量化、去噪
- `addReturnShiftLine` — 条件性追加回正线
- `findNewShiftLine` — 提取 RTC 待审批的新线

**本模块** `buildShiftLines()` 直接构造两条 ShiftLine，并通过 `mergeShiftLines()` 与已注册线合成：

| 线段 | 起点纵向 | 终点纵向 | 偏移变化 |
|------|----------|----------|----------|
| avoid | ego + dist_to_avoid_start（障碍物前缘前的要求距离） | avoid_start + transition_distance | 当前偏移 → shift_length |
| return | 障碍物后沿 + 车尾偏置 + return_distance_after_object | return_start + jerk距离 | shift_length → 0 |

**为什么这样改：**

- 单目标生成仍保持简单，但连续目标出现时保留已承诺前缀并裁剪冲突尾段
- 原版 return shift 常因 `no_enough_distance`、`object_near_goal` 等被跳过，导致绕障后无法回正
- 直接两条线，行为可预测，便于仿真验证

### 4.4 目标保持与退出条件：保留 Static 的核心状态机思想

**原版 Static Avoidance** 在仍有目标、ego 处于 shift line、或 `PathShifter` base offset 未回零时保持 RUNNING。

**本模块** 不引入完整 stored object / RTC 体系，但保留核心行为：

- 目标一旦锁定，优先按 UUID 刷新
- shifted path 导致 overlap 短暂变成 no-overlap 时，目标最多保持 `target_lost_time_threshold`
- 已锁定目标使用 `target_hold_lateral_hysteresis`，避免阈值附近反复进入/退出
- 目标已通过时释放目标引用，保留继续回正的机动；未通过且保持超时则请求停车
- 新静态目标挡住回正走廊时，保留已承诺的偏移并搜索可行的延后回正段
- 找到的回正段先经当前对象和道路边界校验，再替换执行计划
- 只有没有有效目标、shift line 清空、base offset/ego shift/实际偏移都小于
  `lateral_execution_threshold`，并连续满足 `completion_stable_count` 周期后，模块才允许 SUCCESS

这样可避免“刚生成避障路径，但 ego 还没开始横移，模块就 SUCCESS/DELETE”的问题。

候选路径在第一条 shift line 起点前 `commitment_distance_before_shift_start` 米进入
`COMMITTED`。承诺距离使用自车到 shift line 起点的连续弧长计算，不依赖离散的 ego index。
进入 `COMMITTED` 后，如果重新计算出的目标距离已经不足以生成新的侧移线，只要上一周期路径
仍连续且通过当前对象和道路边界校验，就继续已承诺路径；校验失败则沿连续几何制动。

### 4.5 可行性检查：只保留纵向 jerk 约束

**原版** 检查：横向 jerk/accel 限制、comfortable 路径、可行驶区域边界、同向/对向冲突等。

**本模块** `checkFeasibility()` 统一计算起点、侧移终点和障碍物前缘的纵向距离：

```
transition_distance = max(jerk_distance, min_shifting_distance)
required_start_distance_before_front = max(
  avoidance_start_distance_before_object_front,
  longitudinal_margin_before_object_front + transition_distance)
dist_to_avoid_start = target.longitudinal - object_half_length
                        - required_start_distance_before_front
dist_to_shift_end = dist_to_avoid_start + transition_distance
dist_to_obstacle  = target.longitudinal - object_half_length
                    - longitudinal_margin_before_object_front

若 dist_to_avoid_start <= 0 或 dist_to_shift_end > dist_to_obstacle
  → INSUFFICIENT_DISTANCE
```

目标识别与可绕性检查解耦；最近有效目标即使暂时不可绕也会保持为活动目标。已进入
已承诺机动会保留路径并复查环境。路径不可执行时请求制动。

**为什么这样改：**

- 低速 AGV 横向 jerk 约束宽松，纵向空间是主要瓶颈
- 原版 `comfortable=0` 是常见卡点（见 troubleshooting_zh.md），多由 lateral_accel/jerk 限制导致

### 4.6 去掉 RTC（Request To Cooperate）

**原版：**

- 左右绕障分别注册 RTC 状态
- ambiguous vehicle 默认 `policy=manual`，需操作员批准
- `isExecutionReady()` 依赖 RTC 激活状态
- 仿真中常出现 `request_op=1` 导致车辆停车等待

**本模块：**

- `isExecutionReady()` 恒返回 `true`
- `scene_module_manager.param.yaml` 中 `enable_rtc: false`
- 检测到目标且路径可行即直接执行

**为什么这样改：**

- 封闭道路 AGV 无需人机协同审批
- 消除仿真/实车调试中 RTC 未批准导致的不动问题

### 4.7 简化安全检查和状态机

**原版** `fillEgoStatus()` / `updateEgoBehavior()` 状态机：

| 状态 | 行为 |
|------|------|
| safe_path | 正常执行 |
| unsafe_yield_maneuver | 不安全，切 yield/停车 |
| unsafe_cancel_approved | 取消已批准路径 |
| force_deactivated | RTC 强制停用 |
| output_path_locked | 外部锁定 |

还会在路径上插入 `insertWaitPoint()`、`insertStopPoint()`、`insertPrepareVelocity()` 等。

**本模块：**

- 默认支持原车道和同向邻道；专用 preset 可打开无挂车对向借道，要求共享虚线和连续走廊
- 对向走廊当前被占用，或有运动对象的预测进入该走廊时，请求停车
- 承诺后的普通续用和延后回正都复查道路与障碍物，检查失败时保留机动并请求制动

**为什么这样改：**

- 原版 yield/stop 与下游 `obstacle_stop` 叠加，难以区分停车原因
- 本模块采用简化几何和走廊占用检查，不引入 RSS、RTC 或完整换道状态机

### 4.8 正常绕障不修改路径速度

**原版** 在 `updateEgoBehavior()` 中按阶段写入速度：

- `insertPrepareVelocity()` — 绕障前减速
- `insertAvoidanceVelocity()` — 偏移中加速度限制
- `insertReturnDeadLine()` — 回正截止点前减速

**本模块** 正常运行时只输出偏移后的几何路径，速度来自上游 lane following / motion
planning。只有承诺前的障碍物相关不可行且满足纵向制动条件时，才在障碍物前插入零速点；纯路径
生成异常或边界数据缺失直接按路径优先级透传。只有所有输入路径都为空时，才在 ego 前方合成
非空零速应急路径，满足输出接口约束并避免 command-timeout 或 MRM。

**为什么这样改：**

- AGV 低速运行，上游已有速度规划
- 避免绕障模块与 motion planner 速度冲突
- 减少调参维度

### 4.9 参数精简

**本模块全部参数**（`simple_avoidance.param.yaml`）：

| 参数 | 默认值 | 含义 |
|------|--------|------|
| `th_moving_speed` | 0.5 | 超过此速度视为运动对象，忽略 |
| `min_forward_distance` | 0.5 | 最近检测距离 [m] |
| `max_forward_distance` | 60.0 | 最远检测距离 [m] |
| `lateral_margin` | 0.4 | 自车与障碍物之间的横向安全距离 [m] |
| `longitudinal_margin_before_object_front` | 0.4 | 侧移完成点与障碍物前缘之间的纵向安全余量 [m] |
| `max_shift_length` | 4.0 | 最大横向偏移 [m] |
| `avoidance_start_distance_before_object_front` | 10.0 | 理想到障碍物前缘的绕障起点距离 [m]；实际值还会受侧移距离和纵向安全余量约束 |
| `min_shifting_distance` | 10.0 | 侧移阶段最小纵向距离 [m] |
| `shifting_lateral_jerk` | 0.5 | 侧移横向 jerk 限制 [m/s³] |
| `min_shifting_speed` | 1.0 | 计算 jerk 距离时的最低假设速度 [m/s] |
| `return_distance_after_object` | 5.0 | 过障碍物后多远开始回正 [m] |
| `post_return_check_min_distance` | -1.0 | 回正终点之后的最小碰撞检查距离 [m]，负值沿用 `return_distance_after_object` |
| `target_lost_time_threshold` | 1.0 | 已锁定目标短暂丢失时的保持时间 [s] |
| `target_hold_lateral_hysteresis` | 0.3 | 已锁定目标 overlap 判断的横向迟滞 [m] |
| `commitment_distance_before_shift_start` | 2.0 | 距第一条 shift line 起点不大于此距离时提前进入 COMMITTED [m]；负值按 0 处理 |
| `lateral_execution_threshold` | 0.05 | 判断 base offset / ego shift 已回零的阈值 [m] |
| `road_boundary_margin` | 0.10 | 车辆 footprint 与原始道路边界的最小安全间距 [m] |
| `boundary_check_resample_interval` | 0.30 | 道路边界检查的粗采样间距 [m]；临界区域仍使用精确检查 |
| `stop_max_jerk` | 1.0 | 条件停车纵向制动距离计算使用的最大 jerk [m/s³] |
| `stop_low_speed_threshold` | 1.38 | 制动距离不足时仍允许低速车辆在目标前停车的速度阈值 [m/s] |
| `publish_steering_diagnostics` | false | 输出候选路径曲率、等效前轮角和边界净空诊断日志，不改变决策 |
| `path_generation_failure_timeout` | 0.5 | 生成失败时复用最后连续轨迹的最长时间 [s] |
| `completion_stable_count` | 3 | 回正条件连续满足多少个周期后才退出 |
| `publish_debug_marker` | true | 是否发布 shift line 调试 marker |

**与原版关键参数对照：**

| 原版参数 | 本模块对应 | 说明 |
|----------|-----------|------|
| `avoidance.target_filtering.object_check_goal_distance` | 无 | 已移除，不再因距 goal 近而过滤 |
| `avoidance.target_filtering.max_forward_distance` | `max_forward_distance` | 直接对应 |
| `avoidance.target_filtering.parked_vehicle.th_offset_from_centerline` | 无 | 不再区分 parked/ambiguous |
| `avoidance.lateral_margin` | `lateral_margin` | 简化为单一值 |
| `avoidance.max_left/right_shift_length` | `max_shift_length` | 合并为单一上限 |
| `avoidance.return_dead_line` 等 | `return_distance_after_object` | 简化为固定后向距离 |
| `avoidance.request_approval` / RTC 相关 | 无 | 完全移除 |

---

## 5. 模块集成

### 5.1 启用方式

在 preset 中设置：

```yaml
launch_static_obstacle_avoidance: "false"
launch_simple_avoidance: "true"
```

模块注册名：`simple_avoidance`，位于 `scene_module_manager.param.yaml` 的 slot2。

### 5.2 日志命名空间

```text
planning.scenario_planning.lane_driving.behavior_planning.behavior_path_planner.simple_avoidance
```

### 5.3 调试

```bash
# 查看绕障日志（WARN 节流 1s）
grep 'SIMPLE_AVOIDANCE' your.log

# pass-through 原因
# no_target / infeasible_no_room / infeasible_distance / path_generation_failed

# 成功绕障
# [SIMPLE_AVOIDANCE] avoidance path generated shift=... target_lon=... target_lat=...

# debug marker（需 publish_debug_marker: true）
ros2 topic echo /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/debug/simple_avoidance --once

# 候选路径/边界诊断（需 publish_steering_diagnostics: true）
grep '\[DEBUG-SA-STEER\]' your.log

# 对已有 bag 统一按 wheel_base 转换曲率与等效前轮角
python3 src/byd/obstacle_avoidance_limit_test/scripts/analyze_avoidance_steering.py \
  /home/nvidia/autoware/log/20260914/110528_bag \
  --output /tmp/avoidance_steering_diagnosis.md --wheel-base 1.008 \
  --max-steering-angle 0.65
```

### 5.4 编译

```bash
cd /home/byd/autoware
colcon build --packages-select autoware_behavior_path_simple_avoidance_module \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

---

## 6. 适用场景与局限

### 6.1 适用

- 封闭园区 / 工厂 / 仓库等**固定路线**低速 AGV
- 障碍物为**静止**物体；每周期只规划一个活动目标，但同一 RUNNING 生命周期可连续接管后续目标
- 不需要 RTC 人工审批
- 希望**快速调通**绕障链路、减少参数维度

### 6.2 不适用（应切回 Static Avoidance）

- 开放道路，需预测相邻车道来车、对向车并执行 RSS 等时域安全判断
- 需要对多个障碍物做全局联合优化（本模块只锁定最近有效目标并逐个接管）
- 需区分对象类型（行人 vs 车辆不同策略）
- 需 wait-and-see（观察 merging/deviating 车辆）
- 需 RTC 人工确认后再绕障
- 需完整的减速、等待、让行和停车策略

### 6.3 已知局限

1. **单活动目标**：每周期只规划一个最近有效目标；连续障碍物可在同一 RUNNING 生命周期内依次接管，
   但不做多目标全局联合优化
2. **邻道安全为当前占用语义**：静止和运动对象都会阻止借道，但不做未来轨迹/RSS 时域预测
3. **新目标不可行时条件停车**：承诺前仅在障碍物相关失败且纵向制动可行时停车；其余情况复用有效路径或透传
4. **不重新预测长期消失目标**：短时丢失使用 held target；保持超时后释放旧目标并尝试接管下一有效目标，
   不对长期消失目标重新估计位置
5. **无对象类型过滤**：动态行人/车辆若速度低于阈值可能被误当作绕障目标

---

## 7. 排障速查

| 现象 | 可能原因 | 建议 |
|------|----------|------|
| 日志 `pass-through reason=no_target` | 无满足条件的障碍物 | 查速度阈值、纵向距离、横向 overlap |
| `infeasible_no_room` | 所需偏移超过 max_shift_length | 增大 `max_shift_length` 或 `lateral_margin` |
| `infeasible_distance` | 起点或侧移终点无法满足障碍物前缘约束 | 增大障碍物前距离；若侧移本身需要更长距离，系统会自动提前起点 |
| 已生成绕障路径后又变 no_overlap | shifted path 改变了目标相对横向距离 | 已锁定目标会按 UUID 保持，检查 `target_lost_time_threshold` 和日志 |
| 绕障后不回正 | return shift 未执行完即丢失目标 | 检查 `return_distance_after_object`；模块会在 shift 未完成时继续生成 |
| 有路径但车仍停 | 下游 obstacle_stop 触发 | 非本模块问题，查 behavior velocity planner |
| 绕错方向 | 障碍物 lateral_offset 符号 | 正 offset（障碍物在左）→ 负 shift 向右绕，负 offset（障碍物在右）→ 正 shift 向左绕 |

---

## 8. 文件结构

```
autoware_behavior_path_simple_avoidance_module/
├── config/simple_avoidance.param.yaml   # 参数
├── include/.../
│   ├── scene.hpp                        # 模块主类
│   ├── manager.hpp                      # 插件管理器
│   ├── data_structs.hpp                 # 参数/目标/调试数据结构
│   └── utils.hpp
├── src/
│   ├── scene.cpp                        # 核心逻辑（detectTarget/plan/buildShiftLines）
│   ├── manager.cpp                      # 参数加载
│   └── utils.cpp                        # setOrientation/getClosestShiftLength
├── plugins.xml
└── README_zh.md                         # 本文档
```

---

## 9. 总结

Simple Avoidance 面向封闭道路低速 AGV，通过 PathShifter 实现最小可行侧移、承诺路径保持和延后回正。
走廊占用、路界和扫掠外廓检查同时适用于候选和承诺路径。
