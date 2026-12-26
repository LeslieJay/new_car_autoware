#!/usr/bin/env python3
"""
后视相机泊车俯视（BEV / IPM）交互式标定工具（方法 1：镜头高度 + 滑块对齐平行线）

原理：
  1. 使用已标定的 Kannala-Brandt (KB) 鱼眼内参 (K, D, P) 对后视相机画面去畸变；
  2. 根据镜头离地高度 (Height) 与姿态角 (Pitch / Yaw / Roll)，解析计算地平面 (z=0) 的单应矩阵 H；
  3. 实时显示左右双视角：
     - 左图：去畸变后视画面 + 反投影的贴地泊车引导线与距离刻度；
     - 右图：BEV 泊车俯视图 + 1m 物理网格 + 车位参考线（青色虚线）。
  4. 拖动滑块使俯视图中地面两条平行线（车位线/车道线/地砖缝）完全竖直且平行，
     再对照实际车位宽度微调 Height / CamX / CamY，按 's' 一键保存 YAML 配置。

常用运行方式：
  # 方式 A：直接从正在运行的 ROS2 话题抓帧（默认 /camera1/image_raw）
  python3 calibrate_bev_homography.py --topic /camera1/image_raw --height 1.15 --slot-width 2.4

  # 方式 B：从本地保存的静态图片标定
  python3 calibrate_bev_homography.py --image /path/to/rear.jpg --height 1.15 --slot-width 2.4

  # 方式 C：无显示器（SSH）环境下直接输出预览图并保存参数
  python3 calibrate_bev_homography.py --image /path/to/rear.jpg --headless \\
      --height 1.15 --pitch 22.0 --yaw 0.0 --roll 0.0 --preview-out /tmp/bev_preview.jpg

按键说明（GUI 模式）：
  s : 保存标定结果到 YAML（同时保存双视角截图）
  r : 重新从 ROS2 话题抓取一帧（仅 --topic 模式有效）
  q / ESC : 退出
"""

import argparse
import math
import os
import sys
from typing import Dict, Optional, Tuple

import cv2
import numpy as np
import yaml

# 来自 src/calib/intrinsics0518/camera_intrinsics_report.txt 的 2nd-order Kannala-Brandt 鱼眼内参
CAMERA_PRESETS: Dict[str, Dict[str, object]] = {
    "bus9": {
        "desc": "Camera Bus 9 (# id=0 前视, KB Model)",
        "K": [
            [1126.134197, 0.0, 960.367369],
            [0.0, 1126.121327, 602.648625],
            [0.0, 0.0, 1.0],
        ],
        "D": [-0.044067, 0.004050, 0.0, 0.0],
        "P": [
            [1002.010255, 0.0, 960.626682],
            [0.0, 1001.998804, 603.335471],
            [0.0, 0.0, 1.0],
        ],
    },
    "bus10": {
        "desc": "Camera Bus 10 (# id=1 右前, KB Model)",
        "K": [
            [1127.953065, 0.0, 959.450662],
            [0.0, 1127.770137, 599.141262],
            [0.0, 0.0, 1.0],
        ],
        "D": [-0.043404, 0.003349, 0.0, 0.0],
        "P": [
            [1004.016101, 0.0, 959.065059],
            [0.0, 1003.853272, 598.919680],
            [0.0, 0.0, 1.0],
        ],
    },
    "bus11": {
        "desc": "Camera Bus 11 (# id=2 左前, KB Model)",
        "K": [
            [1131.985860, 0.0, 965.791646],
            [0.0, 1131.481233, 603.676144],
            [0.0, 0.0, 1.0],
        ],
        "D": [-0.044678, 0.004657, 0.0, 0.0],
        "P": [
            [1007.814212, 0.0, 969.794584],
            [0.0, 1007.364940, 604.616891],
            [0.0, 0.0, 1.0],
        ],
    },
    "bus12": {
        "desc": "Camera Bus 12 (# id=3 后视, KB Model)",
        "K": [
            [1122.216397, 0.0, 961.126443],
            [0.0, 1121.736537, 603.444996],
            [0.0, 0.0, 1.0],
        ],
        "D": [-0.044650, 0.003806, 0.0, 0.0],
        "P": [
            [996.869656, 0.0, 961.936093],
            [0.0, 996.443394, 604.350487],
            [0.0, 0.0, 1.0],
        ],
    },
}


def compute_ground_homographies(
    P: np.ndarray,
    height_m: float,
    pitch_deg: float,
    yaw_deg: float,
    roll_deg: float,
    cam_x_m: float = 0.0,
    cam_y_m: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    计算地平面 (Z_g = 0) 与去畸变相机图像平面之间的单应矩阵。

    地面坐标系 G（以车尾保险杠正中地面投影为原点，右手系，面向车后方）：
      - X_g : 面向车后方的右侧（与后视图像向右 +u 一致），单位：米
      - Y_g : 远离车尾向正后方的距离（Y_g = 0 在车尾，Y_g > 0 越远），单位：米
      - Z_g : 垂直地面向上，单位：米

    角度定义：
      - pitch_deg > 0 : 相机向下俯仰（俯视地面）
      - yaw_deg   > 0 : 相机水平向右偏（朝向 +X_g）
      - roll_deg  > 0 : 相机绕光轴顺时针滚转

    返回：
      H_g2img : 3x3, [X_g, Y_g, 1]^T -> [u, v, 1]^T (去畸变图像像素)
      H_img2g : 3x3, [u, v, 1]^T -> [X_g, Y_g, 1]^T (地面米坐标)
      R_g2c   : 3x3, G -> Camera Optical Frame 旋转矩阵
      t_g2c   : 3x1, G -> Camera Optical Frame 平移向量
    """
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)
    r = math.radians(roll_deg)

    # 基础旋转：pitch=yaw=roll=0 时，X_c=+X_g, Y_c=-Z_g, Z_c=+Y_g
    R_base = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, 0.0, -1.0],
            [0.0, 1.0, 0.0],
        ],
        dtype=np.float64,
    )

    R_yaw_g = np.array(
        [
            [math.cos(y), -math.sin(y), 0.0],
            [math.sin(y), math.cos(y), 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )

    R_pitch = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, math.cos(p), -math.sin(p)],
            [0.0, math.sin(p), math.cos(p)],
        ],
        dtype=np.float64,
    )

    R_roll = np.array(
        [
            [math.cos(r), math.sin(r), 0.0],
            [-math.sin(r), math.cos(r), 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )

    R_g2c = R_roll @ R_pitch @ R_base @ R_yaw_g
    C_g = np.array([[cam_x_m], [cam_y_m], [height_m]], dtype=np.float64)
    t_g2c = -R_g2c @ C_g

    # 地面 Z_g = 0: p_c = [r1, r2, t] @ [X_g, Y_g, 1]^T
    ext_ground = np.hstack([R_g2c[:, 0:2], t_g2c])
    H_g2img = P @ ext_ground
    H_g2img /= H_g2img[2, 2] if abs(H_g2img[2, 2]) > 1e-12 else 1.0

    H_img2g = np.linalg.inv(H_g2img)
    H_img2g /= H_img2g[2, 2] if abs(H_img2g[2, 2]) > 1e-12 else 1.0
    return H_g2img, H_img2g, R_g2c, t_g2c


def project_ground_pts_to_undist_img(
    pts_xy: np.ndarray, R_g2c: np.ndarray, t_g2c: np.ndarray, P: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """将地面点 (N, 2) [X_g, Y_g] 投影到去畸变图像，并返回有效掩码 (Z_c > 0.1m)。"""
    n = pts_xy.shape[0]
    pts_3d = np.hstack([pts_xy, np.zeros((n, 1), dtype=np.float64)])  # (N, 3)
    pts_c = (R_g2c @ pts_3d.T + t_g2c).T  # (N, 3)
    valid = pts_c[:, 2] > 0.1
    uv = np.zeros((n, 2), dtype=np.float64)
    if np.any(valid):
        proj = (P @ pts_c[valid].T).T
        uv[valid, 0] = proj[:, 0] / proj[:, 2]
        uv[valid, 1] = proj[:, 1] / proj[:, 2]
    return uv, valid


def project_ground_pts_to_raw_fisheye(
    pts_xy: np.ndarray,
    R_g2c: np.ndarray,
    t_g2c: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """将地面点 (N, 2) 投影到原始未去畸变鱼眼图像像素坐标（便于兼容原始多边形配置）。"""
    n = pts_xy.shape[0]
    pts_3d = np.hstack([pts_xy, np.zeros((n, 1), dtype=np.float64)])
    pts_c = (R_g2c @ pts_3d.T + t_g2c).T
    valid = pts_c[:, 2] > 0.1
    uv = np.zeros((n, 2), dtype=np.float64)
    if np.any(valid):
        obj_pts = pts_c[valid].reshape(-1, 1, 3).astype(np.float64)
        rvec = np.zeros((3, 1), dtype=np.float64)
        tvec = np.zeros((3, 1), dtype=np.float64)
        img_pts, _ = cv2.fisheye.projectPoints(obj_pts, rvec, tvec, K, D)
        uv[valid] = img_pts.reshape(-1, 2)
    return uv, valid


def draw_dashed_line(
    img: np.ndarray,
    pt1: Tuple[int, int],
    pt2: Tuple[int, int],
    color: Tuple[int, int, int],
    thickness: int = 2,
    dash_len: int = 12,
    gap_len: int = 8,
) -> None:
    p1 = np.array(pt1, dtype=np.float64)
    p2 = np.array(pt2, dtype=np.float64)
    dist = float(np.linalg.norm(p2 - p1))
    if dist < 1e-3:
        return
    direction = (p2 - p1) / dist
    pos = 0.0
    while pos < dist:
        end = min(pos + dash_len, dist)
        a = tuple(np.round(p1 + direction * pos).astype(int))
        b = tuple(np.round(p1 + direction * end).astype(int))
        cv2.line(img, a, b, color, thickness, cv2.LINE_AA)
        pos += dash_len + gap_len


def render_dual_view(
    undist_img: np.ndarray,
    P: np.ndarray,
    params: Dict[str, float],
    bev_cfg: Dict[str, float],
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """渲染左右双视角图像（左：去畸变后视+贴地引导线；右：BEV 泊车俯视图）。"""
    H_g2img, H_img2g, R_g2c, t_g2c = compute_ground_homographies(
        P=P,
        height_m=params["height_m"],
        pitch_deg=params["pitch_deg"],
        yaw_deg=params["yaw_deg"],
        roll_deg=params["roll_deg"],
        cam_x_m=params["cam_x_m"],
        cam_y_m=params["cam_y_m"],
    )

    bev_w = int(bev_cfg["bev_width_px"])
    bev_h = int(bev_cfg["bev_height_px"])
    px_per_m = float(bev_cfg["px_per_m"])
    bumper_margin_px = int(bev_cfg["bumper_margin_px"])
    cx_bev = bev_w * 0.5
    cy_bev = bev_h - bumper_margin_px

    # 地面米坐标 (X_g, Y_g) -> BEV 画布像素 (u_bev, v_bev)
    M_g2bev = np.array(
        [
            [px_per_m, 0.0, cx_bev],
            [0.0, -px_per_m, cy_bev],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    H_img2bev = M_g2bev @ H_img2g

    # 为避免相机后方的地面点发生逆透视折叠，仅对 Y_g >= max(0.05, cam_y + 0.05) 的区域做渲染
    bev_img = cv2.warpPerspective(
        undist_img,
        H_img2bev,
        (bev_w, bev_h),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=(25, 25, 25),
    )

    # 遮掉车尾保险杠下方区域（代表自车车尾位置）
    min_valid_y = max(0.0, params["cam_y_m"] + 0.05)
    min_valid_v = int(round(cy_bev - min_valid_y * px_per_m))
    if 0 <= min_valid_v < bev_h:
        bev_img[min_valid_v:, :] = (30, 30, 30)

    def g2bev_pt(x_m: float, y_m: float) -> Tuple[int, int]:
        return (int(round(cx_bev + x_m * px_per_m)), int(round(cy_bev - y_m * px_per_m)))

    # 预警区物理参数
    half_corridor = params["veh_width_m"] * 0.5 + params["lateral_margin_m"]
    half_slot = params["slot_width_m"] * 0.5
    d_stop = params["stop_max_dist_m"]
    d_caution = params["caution_max_dist_m"]
    d_warn = params["warning_max_dist_m"]

    zones = [
        ("WARNING", d_caution, d_warn, (0, 255, 255)),
        ("CAUTION", d_stop, d_caution, (0, 165, 255)),
        ("STOP", 0.0, d_stop, (0, 0, 255)),
    ]

    # ---------- 1. 绘制右图：BEV 泊车俯视图 ----------
    bev_overlay = bev_img.copy()
    for _, y0, y1, color in zones:
        pts_bev = np.array(
            [
                g2bev_pt(-half_corridor, y0),
                g2bev_pt(-half_corridor, y1),
                g2bev_pt(+half_corridor, y1),
                g2bev_pt(+half_corridor, y0),
            ],
            dtype=np.int32,
        )
        cv2.fillPoly(bev_overlay, [pts_bev], color)
    cv2.addWeighted(bev_overlay, 0.22, bev_img, 0.78, 0.0, bev_img)

    # 1m 物理网格线
    max_y_m = int(math.ceil(cy_bev / px_per_m))
    max_x_m = int(math.ceil(cx_bev / px_per_m))
    for ym in range(0, max_y_m + 1):
        p_l = g2bev_pt(-max_x_m, float(ym))
        p_r = g2bev_pt(+max_x_m, float(ym))
        cv2.line(bev_img, p_l, p_r, (90, 90, 90), 1, cv2.LINE_AA)
        if ym > 0:
            cv2.putText(
                bev_img,
                f"{ym}m",
                (8, p_l[1] - 4),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (200, 200, 200),
                1,
                cv2.LINE_AA,
            )
    for xm in range(-max_x_m, max_x_m + 1):
        p_b = g2bev_pt(float(xm), 0.0)
        p_t = g2bev_pt(float(xm), float(max_y_m))
        col = (140, 140, 140) if xm == 0 else (75, 75, 75)
        cv2.line(bev_img, p_b, p_t, col, 1, cv2.LINE_AA)

    # 绘制预警区边框
    for name, y0, y1, color in zones:
        pts_bev = np.array(
            [
                g2bev_pt(-half_corridor, y0),
                g2bev_pt(-half_corridor, y1),
                g2bev_pt(+half_corridor, y1),
                g2bev_pt(+half_corridor, y0),
            ],
            dtype=np.int32,
        )
        cv2.polylines(bev_img, [pts_bev], True, color, 2, cv2.LINE_AA)
        lbl_pt = g2bev_pt(-half_corridor + 0.08, (y0 + y1) * 0.5)
        cv2.putText(
            bev_img,
            f"{name} ({y1:.1f}m)",
            lbl_pt,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            color,
            1,
            cv2.LINE_AA,
        )

    # 青色虚线：车位宽度参考线（专门用于对齐地面真实车位线/平行线）
    for side in (-1.0, 1.0):
        draw_dashed_line(
            bev_img,
            g2bev_pt(side * half_slot, 0.0),
            g2bev_pt(side * half_slot, float(max_y_m)),
            (255, 255, 0),
            thickness=2,
            dash_len=14,
            gap_len=8,
        )

    # 绘制自车车尾轮廓
    ego_half_w = params["veh_width_m"] * 0.5
    ego_tl = g2bev_pt(-ego_half_w, 0.0)
    ego_br = (g2bev_pt(+ego_half_w, 0.0)[0], bev_h - 4)
    cv2.rectangle(bev_img, ego_tl, ego_br, (220, 220, 220), 2)
    cv2.putText(
        bev_img,
        f"EGO REAR (W={params['veh_width_m']:.2f}m)",
        (ego_tl[0] + 6, min(bev_h - 12, ego_tl[1] + 24)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (230, 230, 230),
        1,
        cv2.LINE_AA,
    )

    # BEV 顶部文字说明
    cv2.putText(
        bev_img,
        f"BEV Parking View | Cyan dashed = Slot W {params['slot_width_m']:.2f}m",
        (10, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (255, 255, 0),
        1,
        cv2.LINE_AA,
    )

    # ---------- 2. 绘制左图：去畸变相机视角 + 贴地泊车引导线 ----------
    cam_vis = undist_img.copy()
    cam_overlay = cam_vis.copy()

    for _, y0, y1, color in zones:
        y0_safe = max(y0, min_valid_y)
        if y1 <= y0_safe:
            continue
        # 沿纵边细分几个点，保证渲染平滑
        ys = np.linspace(y0_safe, y1, 8)
        poly_g = np.vstack(
            [
                np.column_stack([-np.full_like(ys, half_corridor), ys]),
                np.column_stack([np.full_like(ys, half_corridor), ys[::-1]]),
            ]
        )
        uv, valid = project_ground_pts_to_undist_img(poly_g, R_g2c, t_g2c, P)
        if np.all(valid):
            pts_px = np.round(uv).astype(np.int32)
            cv2.fillPoly(cam_overlay, [pts_px], color)
            cv2.polylines(cam_vis, [pts_px], True, color, 2, cv2.LINE_AA)

    cv2.addWeighted(cam_overlay, 0.22, cam_vis, 0.78, 0.0, cam_vis)

    # 反投影车位参考线（青色）回相机图像，便于双向核对
    for side in (-1.0, 1.0):
        ys = np.linspace(max(0.3, min_valid_y), d_warn + 2.0, 30)
        line_g = np.column_stack([np.full_like(ys, side * half_slot), ys])
        uv, valid = project_ground_pts_to_undist_img(line_g, R_g2c, t_g2c, P)
        if np.sum(valid) >= 2:
            pts_px = np.round(uv[valid]).astype(np.int32)
            cv2.polylines(cam_vis, [pts_px], False, (255, 255, 0), 2, cv2.LINE_AA)

    # 反投影每 1m 的距离横线刻度
    for ym in range(1, int(d_warn) + 1):
        seg_g = np.array([[-half_corridor, float(ym)], [+half_corridor, float(ym)]], dtype=np.float64)
        uv, valid = project_ground_pts_to_undist_img(seg_g, R_g2c, t_g2c, P)
        if np.all(valid):
            p1 = tuple(np.round(uv[0]).astype(int))
            p2 = tuple(np.round(uv[1]).astype(int))
            cv2.line(cam_vis, p1, p2, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(
                cam_vis,
                f"{ym}m",
                (p2[0] + 8, p2[1] + 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )

    # 参数 HUD 叠加
    hud_lines = [
        f"Pitch: {params['pitch_deg']:.1f} deg | Yaw: {params['yaw_deg']:.1f} deg | Roll: {params['roll_deg']:.1f} deg",
        f"Height: {params['height_m']:.2f} m | CamX: {params['cam_x_m']:+.2f} m | CamY: {params['cam_y_m']:+.2f} m",
        f"Corridor W: {2 * half_corridor:.2f} m (Veh {params['veh_width_m']:.2f}m + 2x{params['lateral_margin_m']:.2f}m) | [s]=Save [r]=Refresh [q]=Quit",
    ]
    cv2.rectangle(cam_vis, (15, 15), (1260, 125), (0, 0, 0), -1)
    for idx, text in enumerate(hud_lines):
        cv2.putText(
            cam_vis,
            text,
            (28, 45 + idx * 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.78,
            (0, 255, 180) if idx < 2 else (255, 255, 255),
            2,
            cv2.LINE_AA,
        )

    # ---------- 3. 拼合为左右双视角（统一高度便于屏幕展示） ----------
    target_h = bev_h
    scale = target_h / float(cam_vis.shape[0])
    cam_resized = cv2.resize(
        cam_vis, (int(round(cam_vis.shape[1] * scale)), target_h), interpolation=cv2.INTER_AREA
    )
    combined = np.hstack([cam_resized, bev_img])
    return combined, H_g2img, H_img2g


def save_calibration_yaml(
    output_path: str,
    camera_key: str,
    K: np.ndarray,
    D: np.ndarray,
    P: np.ndarray,
    params: Dict[str, float],
    img_shape: Tuple[int, int],
) -> None:
    """保存 BEV 单应标定参数，同时生成兼容旧节点的原始图像 2D 梯形坐标。"""
    H_g2img, H_img2g, R_g2c, t_g2c = compute_ground_homographies(
        P=P,
        height_m=params["height_m"],
        pitch_deg=params["pitch_deg"],
        yaw_deg=params["yaw_deg"],
        roll_deg=params["roll_deg"],
        cam_x_m=params["cam_x_m"],
        cam_y_m=params["cam_y_m"],
    )

    h_img, w_img = img_shape
    half_corridor = params["veh_width_m"] * 0.5 + params["lateral_margin_m"]
    min_y = max(0.3, params["cam_y_m"] + 0.15)

    def zone_to_raw_polygon(y0: float, y1: float) -> list:
        y0_c = max(y0, min_y)

        def find_visible_near_uv(x_side: float) -> Tuple[float, float]:
            # 在 [y0_c, y1] 上采样，找到刚好落在图像底边以内的最近点，避免直接 clamp(v) 造成底角偏移
            ys_sample = np.linspace(y0_c, y1, 200)
            pts = np.column_stack([np.full_like(ys_sample, x_side), ys_sample])
            uvs, valids = project_ground_pts_to_raw_fisheye(pts, R_g2c, t_g2c, K, D)
            for idx in range(len(ys_sample)):
                if valids[idx] and uvs[idx, 1] <= float(h_img):
                    return float(uvs[idx, 0]), float(uvs[idx, 1])
            return float(uvs[-1, 0]), float(uvs[-1, 1])

        bl_u, bl_v = find_visible_near_uv(-half_corridor)
        br_u, br_v = find_visible_near_uv(+half_corridor)
        far_pts = np.array([[-half_corridor, y1], [+half_corridor, y1]], dtype=np.float64)
        far_uv, _ = project_ground_pts_to_raw_fisheye(far_pts, R_g2c, t_g2c, K, D)

        ordered = [
            (bl_u, bl_v),                          # 左下（近）
            (float(far_uv[0, 0]), float(far_uv[0, 1])),  # 左上（远）
            (float(far_uv[1, 0]), float(far_uv[1, 1])),  # 右上（远）
            (br_u, br_v),                          # 右下（近）
        ]
        coords = []
        for u, v in ordered:
            u_c = int(round(max(0.0, min(float(w_img), u))))
            v_c = int(round(max(0.0, min(float(h_img), v))))
            coords.extend([u_c, v_c])
        return coords

    data = {
        "/**": {
            "ros__parameters": {
                "camera_preset": camera_key,
                "image_width": int(w_img),
                "image_height": int(h_img),
                # 鱼眼内参 (2nd-order Kannala-Brandt, cv::fisheye)
                "camera_K": [float(v) for v in K.reshape(-1)],
                "camera_D": [float(v) for v in D.reshape(-1)],
                "camera_P": [float(v) for v in P.reshape(-1)],
                # 标定后的安装姿态（相对车尾保险杠正中地面）
                "camera_height_m": round(float(params["height_m"]), 4),
                "camera_pitch_deg": round(float(params["pitch_deg"]), 3),
                "camera_yaw_deg": round(float(params["yaw_deg"]), 3),
                "camera_roll_deg": round(float(params["roll_deg"]), 3),
                "camera_x_offset_m": round(float(params["cam_x_m"]), 4),
                "camera_y_offset_m": round(float(params["cam_y_m"]), 4),
                # 地面单应矩阵（去畸变图像像素 <-> 地面米坐标 [X_g(右+), Y_g(后+)]）
                "H_img_to_ground": [float(v) for v in H_img2g.reshape(-1)],
                "H_ground_to_img": [float(v) for v in H_g2img.reshape(-1)],
                # 真实物理尺寸预警通道（米）
                "vehicle_width_m": round(float(params["veh_width_m"]), 3),
                "lateral_margin_m": round(float(params["lateral_margin_m"]), 3),
                "stop_max_dist_m": round(float(params["stop_max_dist_m"]), 3),
                "caution_max_dist_m": round(float(params["caution_max_dist_m"]), 3),
                "warning_max_dist_m": round(float(params["warning_max_dist_m"]), 3),
                # 同步导出的原始图 2D 梯形像素坐标（兼容现有 bounds.param.yaml 格式）
                "stop_zone_coords": zone_to_raw_polygon(0.0, params["stop_max_dist_m"]),
                "caution_zone_coords": zone_to_raw_polygon(
                    params["stop_max_dist_m"], params["caution_max_dist_m"]
                ),
                "warning_zone_coords": zone_to_raw_polygon(
                    params["caution_max_dist_m"], params["warning_max_dist_m"]
                ),
                # 默认运行时过滤与防抖参数
                "use_bev_mode": True,
                "enable_class_filter": False,
                "allowed_labels": [0, 1, 2, 3, 5],
                "min_confidence": 0.40,
                "min_box_width_px": 20,
                "min_box_height_px": 25,
                "bottom_edge_trim_ratio": 0.15,
                "bottom_inner_trim_ratio": 0.0,
                "bottom_sample_points": 5,
                "bottom_truncation_margin_px": 30,
                "bottom_truncated_extra_margin_m": 0.25,
                "min_corridor_overlap_m": 0.05,
                "trigger_confirm_frames": 2,
                "clear_confirm_frames": 5,
                "publish_debug_image": True,
                "show_bev_dual_view": True,
                "bev_width_px": 520,
                "bev_height_px": 720,
                "bev_px_per_m": 80.0,
                "bev_bumper_margin_px": 64,
                "input_timeout_sec": 3.0,
                "warn_interval_sec": 5.0,
                "sync_diff_warn_sec": 0.2,
                "use_sensor_qos_for_image": True,
            }
        }
    }

    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        f.write("# 由 scripts/calibrate_bev_homography.py 自动生成的泊车 BEV 标定参数\n")
        f.write("# 地面坐标系 G: 原点在车尾保险杠正中地面，X_g 向右(图像+u)，Y_g 向正后方(米)\n")
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)

    print(f"[INFO] 标定参数已保存至: {output_path}")


def ros_image_msg_to_bgr(msg) -> np.ndarray:
    """不依赖 cv_bridge，将常见 ROS2 sensor_msgs/Image 编码转为 OpenCV BGR8。"""
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)

    if enc in ("bgr8", "8uc3"):
        return buf.reshape(h, step)[:, : w * 3].reshape(h, w, 3).copy()
    if enc == "rgb8":
        rgb = buf.reshape(h, step)[:, : w * 3].reshape(h, w, 3)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if enc == "bgra8":
        bgra = buf.reshape(h, step)[:, : w * 4].reshape(h, w, 4)
        return cv2.cvtColor(bgra, cv2.COLOR_BGRA2BGR)
    if enc == "rgba8":
        rgba = buf.reshape(h, step)[:, : w * 4].reshape(h, w, 4)
        return cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
    if enc in ("uyvy", "yuv422"):
        yuv = buf.reshape(h, step)[:, : w * 2].reshape(h, w, 2)
        return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_UYVY)
    if enc in ("yuyv", "yuv422_yuy2"):
        yuv = buf.reshape(h, step)[:, : w * 2].reshape(h, w, 2)
        return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_YUY2)
    if enc in ("mono8", "8uc1"):
        gray = buf.reshape(h, step)[:, :w]
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    raise ValueError(f"不支持的图像编码格式: {msg.encoding}")


def grab_frame_from_ros_topic(topic: str, timeout_sec: float = 8.0) -> Optional[np.ndarray]:
    """从 ROS2 图像话题抓取单帧 BGR 图像（使用独立 Context，支持多次刷新）。"""
    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
    except ImportError as exc:
        print(f"[ERROR] 无法导入 rclpy，请先 source ROS2 环境或改用 --image 指定本地图片: {exc}")
        return None

    ctx = Context()
    ctx.init(args=None)
    result = {"frame": None}

    class OneShotGrabber(Node):
        def __init__(self) -> None:
            super().__init__("bev_homography_frame_grabber", context=ctx)
            self.sub = self.create_subscription(
                Image, topic, self._cb, qos_profile_sensor_data
            )

        def _cb(self, msg: Image) -> None:
            if result["frame"] is None:
                try:
                    result["frame"] = ros_image_msg_to_bgr(msg)
                except Exception as err:
                    self.get_logger().error(f"图像解码失败: {err}")

    node = OneShotGrabber()
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    print(f"[INFO] 正在从 ROS2 话题 [{topic}] 抓取一帧图像（超时 {timeout_sec:.1f}s）...")
    import time

    deadline = time.monotonic() + timeout_sec
    try:
        while result["frame"] is None and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        ctx.shutdown()

    if result["frame"] is None:
        print(f"[ERROR] 等待 {timeout_sec:.1f}s 未收到 [{topic}] 图像，请检查相机是否启动。")
    else:
        h, w = result["frame"].shape[:2]
        print(f"[INFO] 成功抓取图像: {w}x{h}")
    return result["frame"]


def run_pyqt_gui(
    raw_img: np.ndarray,
    build_undistort_maps,
    D: np.ndarray,
    params: Dict[str, float],
    bev_cfg: Dict[str, float],
    args,
) -> int:
    """基于 PyQt5 的交互式滑块调参界面（兼容无 GTK 的 opencv-python-headless 环境）。"""
    from PyQt5.QtCore import Qt
    from PyQt5.QtGui import QImage, QKeySequence, QPixmap
    from PyQt5.QtWidgets import (
        QApplication,
        QDoubleSpinBox,
        QGridLayout,
        QHBoxLayout,
        QLabel,
        QMainWindow,
        QPushButton,
        QShortcut,
        QSizePolicy,
        QSlider,
        QStatusBar,
        QVBoxLayout,
        QWidget,
    )

    state = {
        "raw_img": raw_img,
        "init_params": dict(params),
        "last_combined": None,
    }
    state["K_use"], state["P_use"], map1, map2 = build_undistort_maps(raw_img)
    state["undist_img"] = cv2.remap(
        raw_img, map1, map2, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT
    )

    class CalibratorWindow(QMainWindow):
        def __init__(self) -> None:
            super().__init__()
            self.setWindowTitle("后视相机 BEV 泊车俯视标定工具 (PyQt5)")
            self.resize(1520, 920)
            self._updating_controls = False

            central = QWidget(self)
            self.setCentralWidget(central)
            root_layout = QVBoxLayout(central)
            root_layout.setContentsMargins(8, 8, 8, 8)
            root_layout.setSpacing(8)

            # 顶部双视角图像预览区
            self.image_label = QLabel(self)
            self.image_label.setAlignment(Qt.AlignCenter)
            self.image_label.setMinimumSize(960, 480)
            self.image_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
            self.image_label.setStyleSheet("background-color: #1a1a1a;")
            root_layout.addWidget(self.image_label, stretch=1)

            # 中部滑块 + 精确数字框网格（4行 x 2列）
            slider_specs = [
                ("pitch_deg", "Pitch 俯仰角 (°)", 0.0, 88.0, 0.1, 1),
                ("height_m", "Height 镜头高度 (m)", 0.20, 3.50, 0.01, 2),
                ("yaw_deg", "Yaw 偏航角 (°)", -30.0, 30.0, 0.1, 1),
                ("cam_x_m", "CamX 横向偏移 (m)", -1.50, 1.50, 0.01, 2),
                ("roll_deg", "Roll 滚转角 (°)", -20.0, 20.0, 0.1, 1),
                ("cam_y_m", "CamY 纵向偏移 (m)", -1.50, 1.50, 0.01, 2),
                ("veh_width_m", "VehW 车宽 (m)", 0.60, 3.00, 0.01, 2),
                ("slot_width_m", "SlotW 车位线宽 (m)", 0.80, 4.00, 0.01, 2),
            ]

            grid = QGridLayout()
            grid.setHorizontalSpacing(14)
            grid.setVerticalSpacing(6)
            self.controls = {}

            for idx, (key, title, vmin, vmax, step, decimals) in enumerate(slider_specs):
                row = idx // 2
                col_base = (idx % 2) * 3

                lbl = QLabel(title, self)
                lbl.setMinimumWidth(135)

                slider = QSlider(Qt.Horizontal, self)
                steps = int(round((vmax - vmin) / step))
                slider.setRange(0, steps)

                spin = QDoubleSpinBox(self)
                spin.setRange(vmin, vmax)
                spin.setSingleStep(step)
                spin.setDecimals(decimals)
                spin.setMinimumWidth(82)

                init_val = float(np.clip(params[key], vmin, vmax))
                params[key] = init_val
                slider.setValue(int(round((init_val - vmin) / step)))
                spin.setValue(init_val)

                def make_slider_cb(k=key, lo=vmin, st=step, sp=spin):
                    def _on_slider(ival: int) -> None:
                        if self._updating_controls:
                            return
                        val = lo + ival * st
                        self._updating_controls = True
                        sp.setValue(val)
                        self._updating_controls = False
                        params[k] = val
                        self.update_preview()
                    return _on_slider

                def make_spin_cb(k=key, lo=vmin, st=step, sl=slider):
                    def _on_spin(val: float) -> None:
                        if self._updating_controls:
                            return
                        self._updating_controls = True
                        sl.setValue(int(round((val - lo) / st)))
                        self._updating_controls = False
                        params[k] = float(val)
                        self.update_preview()
                    return _on_spin

                slider.valueChanged.connect(make_slider_cb())
                spin.valueChanged.connect(make_spin_cb())

                grid.addWidget(lbl, row, col_base)
                grid.addWidget(slider, row, col_base + 1)
                grid.addWidget(spin, row, col_base + 2)
                self.controls[key] = (slider, spin, vmin, step)

            root_layout.addLayout(grid)

            # 底部操作按钮行
            btn_row = QHBoxLayout()
            btn_save = QPushButton("保存标定 YAML & 预览图 (S)", self)
            btn_save.setStyleSheet(
                "QPushButton { background-color: #2e7d32; color: white; font-weight: bold; padding: 8px 18px; }"
            )
            btn_save.clicked.connect(self.on_save)
            btn_row.addWidget(btn_save)

            btn_refresh = QPushButton(f"刷新相机帧 [{args.topic}] (R)", self)
            btn_refresh.setEnabled(not bool(args.image))
            btn_refresh.setStyleSheet("QPushButton { padding: 8px 14px; }")
            btn_refresh.clicked.connect(self.on_refresh)
            btn_row.addWidget(btn_refresh)

            btn_reset = QPushButton("重置初始参数", self)
            btn_reset.setStyleSheet("QPushButton { padding: 8px 14px; }")
            btn_reset.clicked.connect(self.on_reset)
            btn_row.addWidget(btn_reset)

            btn_row.addStretch(1)

            btn_quit = QPushButton("退出 (Q)", self)
            btn_quit.setStyleSheet("QPushButton { padding: 8px 14px; }")
            btn_quit.clicked.connect(self.close)
            btn_row.addWidget(btn_quit)
            root_layout.addLayout(btn_row)

            self.status = QStatusBar(self)
            self.setStatusBar(self.status)
            self.status.showMessage(
                "调参提示：先拖 Pitch/Yaw/Roll 使右图两条白线竖直且平行，再对照青色虚线核对 Height/CamX，最后点【保存】"
            )

            # 快捷键
            QShortcut(QKeySequence("S"), self, activated=self.on_save)
            QShortcut(QKeySequence("R"), self, activated=self.on_refresh)
            QShortcut(QKeySequence("Q"), self, activated=self.close)
            QShortcut(QKeySequence(Qt.Key_Escape), self, activated=self.close)

            self.update_preview()

        def _display_bgr(self, bgr: np.ndarray) -> None:
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb.shape
            qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888).copy()
            pix = QPixmap.fromImage(qimg)
            scaled = pix.scaled(
                self.image_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
            self.image_label.setPixmap(scaled)

        def resizeEvent(self, event) -> None:
            super().resizeEvent(event)
            if state["last_combined"] is not None:
                self._display_bgr(state["last_combined"])

        def update_preview(self) -> None:
            combined, _, _ = render_dual_view(
                state["undist_img"], state["P_use"], params, bev_cfg
            )
            state["last_combined"] = combined
            self._display_bgr(combined)

        def on_save(self) -> None:
            save_calibration_yaml(
                args.output,
                args.camera,
                state["K_use"],
                D,
                state["P_use"],
                params,
                state["raw_img"].shape[:2],
            )
            preview_path = args.preview_out or os.path.splitext(args.output)[0] + "_preview.jpg"
            if state["last_combined"] is not None:
                cv2.imwrite(preview_path, state["last_combined"])
                print(f"[INFO] 双视角预览图已保存至: {preview_path}")
            self.status.showMessage(f"已保存 YAML: {args.output}  |  预览图: {preview_path}", 8000)

        def on_refresh(self) -> None:
            if args.image:
                return
            self.status.showMessage(f"正在从 {args.topic} 抓取新帧...")
            QApplication.processEvents()
            new_frame = grab_frame_from_ros_topic(args.topic)
            if new_frame is not None:
                state["raw_img"] = new_frame
                state["K_use"], state["P_use"], m1, m2 = build_undistort_maps(new_frame)
                state["undist_img"] = cv2.remap(
                    new_frame, m1, m2, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT
                )
                self.update_preview()
                self.status.showMessage("已刷新最新相机画面！", 4000)
            else:
                self.status.showMessage("刷新失败：未收到相机图像，请检查话题。", 5000)

        def on_reset(self) -> None:
            self._updating_controls = True
            for k, (sl, sp, lo, st) in self.controls.items():
                val = state["init_params"][k]
                params[k] = val
                sp.setValue(val)
                sl.setValue(int(round((val - lo) / st)))
            self._updating_controls = False
            self.update_preview()
            self.status.showMessage("已重置为初始参数。", 3000)

    app = QApplication.instance() or QApplication(sys.argv[:1])
    win = CalibratorWindow()
    win.show()
    return int(app.exec_())


def main() -> int:
    default_out = os.path.normpath(
        os.path.join(os.path.dirname(__file__), "..", "config", "bev_homography.param.yaml")
    )

    parser = argparse.ArgumentParser(
        description="后视相机 BEV 泊车俯视单应矩阵交互标定工具（高度 + 滑块对齐平行线）"
    )
    parser.add_argument("--image", type=str, default="", help="本地后视图像路径（为空则从 --topic 抓帧）")
    parser.add_argument("--topic", type=str, default="/camera1/image_raw", help="ROS2 后视相机图像话题")
    parser.add_argument(
        "--camera",
        type=str,
        default="bus12",
        choices=list(CAMERA_PRESETS.keys()),
        help="相机内参预设（默认 bus12=#id3 后视；可选 bus10=#id1 右前）",
    )
    parser.add_argument("--height", type=float, default=1.10, help="镜头中心离地高度（米）")
    parser.add_argument("--pitch", type=float, default=20.0, help="初始下倾俯仰角（度，向下为正）")
    parser.add_argument("--yaw", type=float, default=0.0, help="初始水平偏航角（度，向右为正）")
    parser.add_argument("--roll", type=float, default=0.0, help="初始滚转角（度）")
    parser.add_argument("--cam-x", type=float, default=0.0, help="镜头相对车尾中心横向偏移（米，向右为正）")
    parser.add_argument("--cam-y", type=float, default=0.0, help="镜头相对车尾纵向偏移（米，向车后为正）")
    parser.add_argument("--veh-width", type=float, default=1.80, help="自车宽度（米）")
    parser.add_argument("--lateral-margin", type=float, default=0.25, help="走廊单侧安全余量（米）")
    parser.add_argument("--slot-width", type=float, default=2.40, help="参考车位宽度（米，青色虚线）")
    parser.add_argument("--stop-dist", type=float, default=1.50, help="STOP 停车区最远距离（米）")
    parser.add_argument("--caution-dist", type=float, default=3.50, help="CAUTION 减速区最远距离（米）")
    parser.add_argument("--warning-dist", type=float, default=6.00, help="WARNING 预警区最远距离（米）")
    parser.add_argument("--output", type=str, default=default_out, help="标定参数输出 YAML 路径")
    parser.add_argument("--preview-out", type=str, default="", help="保存双视角预览图路径（可选）")
    parser.add_argument("--headless", action="store_true", help="无 GUI 模式：直接生成预览图和 YAML 并退出")
    args = parser.parse_args()

    preset = CAMERA_PRESETS[args.camera]
    K = np.array(preset["K"], dtype=np.float64)
    D = np.array(preset["D"], dtype=np.float64)
    P = np.array(preset["P"], dtype=np.float64)
    print(f"[INFO] 使用内参预设: {args.camera} - {preset['desc']}")

    if args.image:
        raw_img = cv2.imread(args.image)
        if raw_img is None:
            print(f"[ERROR] 无法读取图像文件: {args.image}")
            return 1
        print(f"[INFO] 已加载本地图像: {args.image} ({raw_img.shape[1]}x{raw_img.shape[0]})")
    else:
        raw_img = grab_frame_from_ros_topic(args.topic)
        if raw_img is None:
            return 1

    def build_undistort_maps(img: np.ndarray):
        h, w = img.shape[:2]
        # 若图像分辨率不是 1920x1200，按比例缩放内参
        sx, sy = w / 1920.0, h / 1200.0
        K_s = K.copy()
        P_s = P.copy()
        K_s[0, :] *= sx
        K_s[1, :] *= sy
        P_s[0, :] *= sx
        P_s[1, :] *= sy
        map1, map2 = cv2.fisheye.initUndistortRectifyMap(
            K_s, D, np.eye(3), P_s, (w, h), cv2.CV_32FC1
        )
        return K_s, P_s, map1, map2

    K_use, P_use, map1, map2 = build_undistort_maps(raw_img)
    undist_img = cv2.remap(raw_img, map1, map2, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)

    params = {
        "height_m": args.height,
        "pitch_deg": args.pitch,
        "yaw_deg": args.yaw,
        "roll_deg": args.roll,
        "cam_x_m": args.cam_x,
        "cam_y_m": args.cam_y,
        "veh_width_m": args.veh_width,
        "lateral_margin_m": args.lateral_margin,
        "slot_width_m": args.slot_width,
        "stop_max_dist_m": args.stop_dist,
        "caution_max_dist_m": args.caution_dist,
        "warning_max_dist_m": args.warning_dist,
    }
    bev_cfg = {
        "bev_width_px": 560,
        "bev_height_px": 760,
        "px_per_m": 80.0,  # 80 px/m => 横向约 ±3.5m，纵向约 0~8.5m
        "bumper_margin_px": 70,
    }

    if args.headless:
        combined, _, _ = render_dual_view(undist_img, P_use, params, bev_cfg)
        save_calibration_yaml(args.output, args.camera, K_use, D, P_use, params, raw_img.shape[:2])
        preview_path = args.preview_out or os.path.splitext(args.output)[0] + "_preview.jpg"
        cv2.imwrite(preview_path, combined)
        print(f"[INFO] 预览图已保存至: {preview_path}")
        return 0

    print("[INFO] 启动 PyQt5 交互式标定界面...")
    return run_pyqt_gui(raw_img, build_undistort_maps, D, params, bev_cfg, args)


if __name__ == "__main__":
    sys.exit(main())
