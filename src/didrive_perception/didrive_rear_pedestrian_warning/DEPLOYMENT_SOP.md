# 后视相机 BEV 泊车防撞预警方案 — 跨车部署 SOP

本文档用于将「后视相机 BEV 泊车俯视防撞预警方案」快速部署到新车辆。全流程约 **15 分钟**即可完成标定、配置上线与实车验收。

---

## 一、部署前准备（2 分钟）

### 1. 代码与环境确认
确保目标车工作空间包含以下最新代码包：
- `src/didrive_perception/didrive_yolo_detector`
- `src/didrive_perception/didrive_rear_pedestrian_warning`
- `src/launcher/autoware_launch`（含 `didrive_perception.launch.xml`）

依赖环境检查：
- ROS 2 Humble、OpenCV、PyQt5（交互标定界面依赖 PyQt5，不依赖 OpenCV GTK 窗口）
- **TensorRT 引擎兼容性（重要）**：确认 `yolo26*.engine` 是在目标车**同款 Jetson 芯片 + 同版本 TensorRT** 上生成的；若硬件或 TRT 版本不同，需使用原始 `.onnx` 在目标车上重新生成 `.engine`。

### 2. 测量新车物理参数（卷尺量 3 个数）
| 参数 | 测量方法 | 使用位置 |
|---|---|---|
| **车身宽度** `veh_width` | 车身最宽处（米） | 标定参数 `--veh-width` |
| **镜头离地高度** `height` | 地面到后视镜头中心的垂直高度（米） | 标定参数 `--height` |
| **镜头安装偏置** `cam_x / cam_y` | 镜头相对车尾保险杠正中的左右/前后偏移（居中平齐则均为 `0.0`） | 标定工具滑块 |

### 3. 确认后视相机话题与内参
1. 启动相机驱动后，确认后视相机话题名（如 `/camera1/image_raw`）与分辨率（如 `1920×1200`）：
   ```bash
   ros2 topic list | grep image_raw
   ros2 topic hz /camera1/image_raw
   ```
2. **相机内参判断**：
   - 若新车采用**同型号 1920×1200 KB 鱼眼相机**：直接沿用标定脚本内置预设 `--camera bus12` 即可（同型号焦距微小差异会被单应矩阵自动吸收）。
   - 若更换了**不同型号/焦距镜头**：需先用棋盘格标定出新内参 `(K, D, P)`，添加到 `scripts/calibrate_bev_homography.py` 的 `CAMERA_PRESETS` 中（普通无畸变针孔镜头填 `D = [0, 0, 0, 0], P = K`）。

---

## 二、地面 BEV 单应矩阵标定（5 分钟）

### 1. 场地与停车
- 将车停在**平整地面**上，使车身尽量与地面**两条平行直线**平行（标准停车位线、车道线、地砖缝，或地面贴两条平行白胶带）。
- 拿卷尺量 2 个校验基准：
  - 两条平行线的中心间距 `slot_width`（米）；
  - 车尾保险杠最外沿到前方某个清晰标记点/横线的纵向距离 `L_ref`（如 `2.0m`）。

### 2. 运行交互标定工具
在带桌面显示的终端中执行：
```bash
source /opt/ros/humble/setup.bash
python3 /home/nvidia/autoware/src/didrive_perception/didrive_rear_pedestrian_warning/scripts/calibrate_bev_homography.py \
  --topic /camera1/image_raw \
  --camera bus12 \
  --height <实测镜头高度_米> \
  --slot-width <平行线间距_米> \
  --veh-width <新车宽度_米> \
  --pitch 30
```

### 3. 四步滑块调参
1. **调 `Pitch`（俯仰角）**：盯住右图 BEV 俯视图里的两条地面平行线，调整 `Pitch` 直到两条线**上下等宽、互相平行**。
2. **调 `Yaw` & `Roll`**：微调使两条平行线**完全竖直**，且左右两端点位于同一水平线上。
3. **核对 `Height` & `CamX`**：观察两条平行线是否刚好压住右图中的**青色虚线**（宽度 = `slot_width`）；如不重合，微调 `Height` / `CamX`。
4. **核对 `CamY`**：查看前方实测参考点在右图是否落在 `L_ref` 对应的米数网格线上；若存在整体前后偏差，微调 `CamY` 对齐。

### 4. 保存标定结果
- 按键盘快捷键 **`S`**（或点击绿色保存按钮），脚本会**直接覆盖写入**以下文件，**无需手动复制到其他位置**：
  - `config/bev_homography.param.yaml`（已自动带齐 `K/D/P`、单应矩阵 `H`、走廊尺寸及默认过滤防抖参数，launch 默认直接加载此文件）
  - `config/bev_homography.param_preview.jpg`（双视角截图，留档备查）
- 按 **`Q`** 退出。

---

## 三、核对运行参数与话题配置（2 分钟）

### 1. 按新车安全要求核对 `config/bev_homography.param.yaml`
保存后顺手检查底部运行策略参数（详细说明见 `BEV_PARAMS_GUIDE.md`；每次重新按 `S` 保存会重置底部默认值）：
- **安全走廊尺寸**：
  - `lateral_margin_m: 0.25`（单侧安全余量，总宽 = 车宽 + 2×余量）
  - `stop_max_dist_m` / `caution_max_dist_m` / `warning_max_dist_m`（注意：若下游规划器在 `CAUTION` 即触发刹停，需按实际刹车距离设定 `caution_max_dist_m`）
- **过滤与防抖策略**：
  - `enable_class_filter: false`（全类别生效；如仅需拦人/车再改 `true`）
  - `min_confidence: 0.25`（应不高于或与上游 YOLO 的 `score_threshold` 匹配）
  - `trigger_confirm_frames: 2`（防单帧误检）
  - `clear_confirm_frames: 5`（若现场低置信度目标容易掉帧抖动，可调至 `10~15`）

### 2. 确认后视话题一致（如目标车不是 `/camera1/image_raw`）
同步检查并修改以下 4 处的相机输入话题（确保完全一致）：
1. `didrive_yolo_detector/config/yolo26_detector.param.yaml`（`input_topic`、`model_path`、`score_threshold`）
2. `didrive_yolo_detector/launch/yolo26_detector.launch.xml`（`input_image`）
3. `didrive_rear_pedestrian_warning/launch/rear_pedestrian_warning.launch.xml`（`input_image_topic` 与 `param_file`）
4. `autoware_launch/launch/components/didrive_perception.launch.xml`

---

## 四、编译部署（2 分钟）

**新车首次部署**（首次生成 `bev_homography.param.yaml` 需在 `install/` 下建立软链接）或修改源码后执行编译：
```bash
cd /home/nvidia/autoware
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  didrive_yolo_detector \
  didrive_rear_pedestrian_warning \
  autoware_launch
```
> 首次建立软链接后，后续在同一辆车上重新标定覆盖 `bev_homography.param.yaml` 或微调参数时，**无需重新编译**，直接重启预警节点即生效。

---

## 五、实车验收测试清单（5 分钟，4 项必测）

启动感知链路（或分别启动 `yolo26_detector.launch.xml` 与 `rear_pedestrian_warning.launch.xml`），逐项确认：

| 序号 | 验收项 | 操作方式 | 通过标准 |
|---|---|---|---|
| **1** | **节点启动与同步** | 查看终端日志 | 打印 `模式: BEV 泊车俯视物理坐标判定` 且 `首次完成时间同步！... 时间戳差: 0.000s` |
| **2** | **RViz 双视角画面** | RViz 订阅 `/perception/rear_pedestrian_warning/debug_image` | 左屏贴地引导线与地面吻合，右屏 BEV 清晰流畅无明显延迟 |
| **3** | **正后方测距与分级触发** | 人员分别站于车尾正后方 `1.0m`、`2.5m`、`4.5m` 处，监控 `/control/rear_warning_level` | 测距 `d` 误差在 `±0.2m` 内；依次稳定输出 `3(STOP)`、`2(CAUTION)`、`1(WARNING)`；静止站立 10s 无 `3 <-> 0` 跳变 |
| **4** | **侧方防误停 + 实车联调** | 人员紧贴走廊外侧（距走廊边线外 `0.2m`）行走；再低速倒车逼近软障碍物 | 侧方人员在 BEV 落于框外且持续输出 `0(SAFE)` 不误停；正后方障碍物触发平稳刹停，移开后平滑恢复倒车 |

---

## 六、常见异常速查

| 现象 | 排查与处理 |
|---|---|
| TensorRT 初始化/反序列化失败 | 目标车 GPU 或 TensorRT 版本不一致，用 `.onnx` 重新转换 `.engine` |
| 日志报“未收到图像 / 未同步” | 检查 4 处配置文件中相机话题名是否统一、相机是否出流、YOLO 节点是否存活 |
| 某物体在走廊内却没画框 | 执行 `ros2 topic echo --once /perception/object_recognition/detection/rois0`：若上游无框，说明 YOLO 漏检（调低 `score_threshold` 或换 `yolo26s/m`）；若上游有框但左图画灰框，调低 `min_confidence` |
| `STATUS` 在 `0` 和 `3` 间跳变 | 适当增大 `clear_confirm_frames`（如 `10~15`） |
| 后期碰撞/拆装过后视支架 | 只需重跑「第二部分」1 分钟重新标定 `bev_homography.param.yaml`，无需改代码 |
