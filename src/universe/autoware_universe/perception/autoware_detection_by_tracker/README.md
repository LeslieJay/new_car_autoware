# autoware_detection_by_tracker

## Purpose

This package feeds back the tracked objects to the detection module to keep it stable and keep detecting objects.
![purpose](image/purpose.svg)

The autoware detection by tracker takes as input an unknown object containing a cluster of points and a tracker.
The unknown object is optimized to fit the size of the tracker so that it can continue to be detected.

## Inner-workings / Algorithms

The autoware detection by tracker receives an unknown object containing a point cloud and a tracker, where the unknown object is mainly shape-fitted using euclidean clustering.
Shape fitting using euclidean clustering and other methods has a problem called under segmentation and over segmentation.

[![segmentation_fail](image/segmentation_fail.png)](https://www.researchgate.net/figure/Examples-of-an-undersegmentation-error-top-and-an-oversegmentation-error-bottom-Each_fig1_304533062)
_Adapted from [3]_

Simply looking at the overlap between the unknown object and the tracker does not work. We need to take measures for under segmentation and over segmentation.

### Policy for dealing with over segmentation

1. Merge the unknown objects in the tracker as a single object.
2. Shape fitting using the tracker information such as angle and size as reference information.

### Policy for dealing with under segmentation

1. Compare the tracker and unknown objects, and determine that those with large recall and small precision are under segmented objects.
2. In order to divide the cluster of under segmented objects, it iterate the parameters to make small clusters.
3. Adjust the parameters several times and adopt the one with the highest IoU.

## Inputs / Outputs

### Input

| Name                      | Type                                                     | Description     |
| ------------------------- | -------------------------------------------------------- | --------------- |
| `~/input/initial_objects` | `tier4_perception_msgs::msg::DetectedObjectsWithFeature` | unknown objects |
| `~/input/tracked_objects` | `tier4_perception_msgs::msg::TrackedObjects`             | trackers        |

### Output

| Name       | Type                                             | Description |
| ---------- | ------------------------------------------------ | ----------- |
| `~/output` | `autoware_perception_msgs::msg::DetectedObjects` | objects     |

## Parameters

| Name                              | Type   | Description                                                           | Default value |
| --------------------------------- | ------ | --------------------------------------------------------------------- | ------------- |
| `tracker_ignore_label.UNKNOWN`    | `bool` | If true, the node will ignore the tracker if its label is unknown.    | `true`        |
| `tracker_ignore_label.CAR`        | `bool` | If true, the node will ignore the tracker if its label is CAR.        | `false`       |
| `tracker_ignore_label.PEDESTRIAN` | `bool` | If true, the node will ignore the tracker if its label is pedestrian. | `false`       |
| `tracker_ignore_label.BICYCLE`    | `bool` | If true, the node will ignore the tracker if its label is bicycle.    | `false`       |
| `tracker_ignore_label.MOTORCYCLE` | `bool` | If true, the node will ignore the tracker if its label is MOTORCYCLE. | `false`       |
| `tracker_ignore_label.BUS`        | `bool` | If true, the node will ignore the tracker if its label is bus.        | `false`       |
| `tracker_ignore_label.TRUCK`      | `bool` | If true, the node will ignore the tracker if its label is truck.      | `false`       |
| `tracker_ignore_label.TRAILER`    | `bool` | If true, the node will ignore the tracker if its label is TRAILER.    | `false`       |

## Assumptions / Known limits

## (Optional) Error detection and handling

## (Optional) Performance characterization

## (Optional) References/External links

[1] M. Himmelsbach, et al. "Tracking and classification of arbitrary objects with bottom-up/top-down detection." (2012).

[2] Arya Senna Abdul Rachman, Arya. "3D-LIDAR Multi Object Tracking for Autonomous Driving: Multi-target Detection and Tracking under Urban Road Uncertainties." (2017).

[3] David Held, et al. "A Probabilistic Framework for Real-time 3D Segmentation using Spatial, Temporal, and Semantic Cues." (2016).

## (Optional) Future extensions / Unimplemented parts





`/home/nvidia/autoware/src/universe/autoware_universe/perception/autoware_detection_by_tracker` 是 Autoware 中利用**多目标跟踪结果反馈指导前端检测**的高级感知功能包。

它的核心思想是：**“自顶向下（Top-down）与自底向上（Bottom-up）融合”**，将后级跟踪器（Tracker）的时序先验信息反馈给前端点云检测模块，专门解决激光雷达聚类检测中常见的**过分割（Over-segmentation）**和**欠分割（Under-segmentation）**问题，使目标检测更加稳定、连续，防止目标丢失或抖动。

---

### 一、 解决的核心痛点

在传统的激光雷达规则检测流水线中（地面滤除 -> 欧氏聚类 -> 形状估计），仅依靠单帧空间点云进行几何聚类，极易受到遮挡、稀疏线束和物体邻近的影响，产生两类致命错误：

1. **过分割（Over-segmentation，把一个物体切碎了）**：
   - *现象*：一辆大型卡车/拖车、或者车身中间被遮挡的车辆，因为点云距离较远被聚类算法切成了两截或多个碎片小聚类。
   - *后果*：跟踪器无法将其关联为同一个目标，导致原跟踪轨迹中断，或者误识别成多个互相重叠的散乱目标。
2. **欠分割（Under-segmentation，把多个物体粘在一起了）**：
   - *现象*：两辆车挨得太近、或者行人贴着路边车辆行走，聚类算法直接把它们粘合成了一个巨大的未知点云簇。
   - *后果*：目标尺寸突变，无法拟合正确的 Bounding Box，原有的车辆/行人跟踪丢失。

---

### 二、 核心工作原理与算法流水线

[`autoware_detection_by_tracker`](file:///home/nvidia/autoware/src/universe/autoware_universe/perception/autoware_detection_by_tracker) 引入了一个**时序反馈闭环**：

```mermaid
flowchart TD
    Clusters["聚类点云簇 (initial_objects)<br/>来自 euclidean_cluster"] --> Node["<b>autoware_detection_by_tracker</b>"]
    Trackers["已跟踪目标 (tracked_objects)<br/>来自 multi_object_tracker (上一帧反馈)"] --> Predict["速度外推预测至当前帧时间 (TrackerHandler)"]
    Predict --> Node

    subgraph Node ["detection_by_tracker 内部处理流程"]
        Step1["1. 解决过分割 (Merge Over-Segmented)<br/>把同一 Tracker 内被切碎的多个点云簇拼合"]
        Step2["2. 解决欠分割 (Divide Under-Segmented)<br/>缩小聚类公差迭代重聚类，将黏连目标剥离出来"]
        Step1 --> Step2
    end

    Node --> Output["高鲁棒性检测目标<br/>~/output (DetectedObjects)"]
```

#### 1. 状态外推与时间同步（[`TrackerHandler`](file:///home/nvidia/autoware/src/universe/autoware_universe/perception/autoware_detection_by_tracker/src/tracker/tracker_handler.cpp#L40)）
- 接收来自跟踪模块的历史跟踪目标 `tracked_objects`；
- 根据每个目标自身的速度 $v_x$ 与角速度 $\omega_z$，按照时间差 $dt$ 进行**运动学外推预测**，得到该目标在当前激光点云时刻的先验位置、航向与包围框。

#### 2. 处理过分割：合并碎片簇（`mergeOverSegmentedObjects`）
- **判定与聚拢**：以预测出的 Tracker 边界框为基准，在其周围搜索落入其范围内的碎片点云簇。
- **拼合点云**：若某些碎片点云落在该 Tracker 包围框内部的面积比例满足阈值（`precision >= 0.5`），则认定它们其实属于同一个被切碎的目标，将它们的**点云拼接融合成一个大点云簇**。
- **利用 Tracker 先验重新拟合**：以 Tracker 既有的长宽高和航向角（`reference_yaw`）作为强先验约束，调用 [`ShapeEstimator`](file:///home/nvidia/autoware/src/universe/autoware_universe/perception/autoware_shape_estimation) 重新拟合出完整且尺寸稳定的 3D Bounding Box。

#### 3. 处理欠分割：细分剥离簇（`divideUnderSegmentedObjects`）
- **识别欠分割簇**：当一个聚类相对于某个 Tracker 表现为：**高召回率（Recall > 0.4）且低精确率（Precision < 0.5）**时，说明这个聚类包含了该目标，但其体积远大于目标本身（即混入了其他物体或背景）。
- **多轮自适应细分聚类（`optimizeUnderSegmentedObject`）**：
  - 对这团混杂点云进行局部迭代重聚类：按比例（每次缩小 0.8 倍，最多 5 次）逐步减小欧几里得聚类距离阈值（`tolerance`）和体素大小（`voxel_size`），将粗糙的大簇分解为更细小的子簇；
  - 对每次迭代分解出的子簇拟合形状，计算与 Tracker 的 2D IoU；
  - 选取 IoU 最高的子簇作为检测结果，成功将该目标从黏连的聚类中剥离出来。

---

### 三、 接口定义（输入与输出）

在 [`src/detection_by_tracker_node.cpp`](file:///home/nvidia/autoware/src/universe/autoware_universe/perception/autoware_detection_by_tracker/src/detection_by_tracker_node.cpp) 中定义：

| 接口类型 | 话题名 | 消息类型 | 说明 |
| :--- | :--- | :--- | :--- |
| **Input 1** | `~/input/initial_objects` | `tier4_perception_msgs::msg::DetectedObjectsWithFeature` | 当前帧由聚类模块生成的带有原始点云的初始目标簇 |
| **Input 2** | `~/input/tracked_objects` | `autoware_perception_msgs::msg::TrackedObjects` | 来自多目标跟踪器发布的已跟踪目标列表（提供时序先验） |
| **Output** | `~/output` | `autoware_perception_msgs::msg::DetectedObjects` | 经过 Tracker 引导修正后、修复了过分割与欠分割的标准检测目标 |

---

### 四、 在 Autoware 感知架构中的意义

通常，激光雷达感知的逻辑是**单向流水线**：
$$\text{聚类检测 (Detection)} \longrightarrow \text{多目标跟踪 (Tracking)}$$
但在复杂交通场景中，单向流水线只要前端检测一漏检或一变形，跟踪器就容易丢失目标。

`autoware_detection_by_tracker` 实现了**双向闭环流水线**：
```text
           ┌──────────────────────┐
           │   激光雷达点云聚类    │
           └──────────┬───────────┘
                      │ 初始聚类 (存在过分割/欠分割)
                      ▼
           ┌──────────────────────┐
    ┌─────►│ detection_by_tracker │ (利用跟踪结果修正并重组点云)
    │      └──────────┬───────────┘
    │                 │ 修正后的高质量目标
    │                 ▼
    │      ┌──────────────────────┐
    └──────┤ multi_object_tracker │ (跟踪目标)
  跟踪先验反馈└──────────────────────┘
```

**总结**：`autoware_detection_by_tracker` 是 Autoware 中**利用历史跟踪目标的先验位置、朝向和尺寸，反向对当前帧点云聚类进行过分割拼合与欠分割切分**的闭环增强功能包，极大提升了车辆与行人在复杂路况和遮挡环境下的检测连续性与跟踪稳定性。