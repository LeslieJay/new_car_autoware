#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
analyze_repeat_localization.py
================================================================================
重复定位精度测试数据分析与散点图绘制脚本。

读取 record_repeat_localization.py 生成的 CSV，按 point_id 分组统计：
1. map 坐标系下的 XY/Z 重复性指标（均值、标准差、RMS 径向误差、CEP50、R95、最大偏差、极差）。
2. 车身坐标系（沿该点平均航向角分解）下的纵向/横向重复性指标。
3. 航向角 Yaw 的圆均值、标准差、最大偏差、极差。
4. 为每个点位分别绘制独立的散点图 PNG（含图注、单位、坐标系、样本范围与分组）。
5. 导出汇总 CSV、逐样本偏差 CSV 与 Markdown 分析报告。

用法：
  python3 /home/nvidia/autoware/src/byd/scripts/analyze_repeat_localization.py \
      /home/nvidia/autoware/log/repeat_localization/repeat_localization_20261201_143841.csv \
      -o /home/nvidia/autoware/analysis/20261201_repeat_localization
================================================================================
"""

import argparse
import csv
import math
import os
from collections import defaultdict

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Droid Sans Fallback", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def wrap_deg_180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def circular_mean_deg(angles_deg):
    rads = np.radians(angles_deg)
    return float(np.degrees(np.arctan2(np.mean(np.sin(rads)), np.mean(np.cos(rads)))))


def analyze_group(pid: str, rows: list):
    xs = np.array([float(r["x"]) for r in rows])
    ys = np.array([float(r["y"]) for r in rows])
    zs = np.array([float(r["z"]) for r in rows])
    yaws = np.array([float(r["yaw_deg"]) for r in rows])
    cov_xy = np.array([float(r["std_xy_m"]) for r in rows])
    cov_yaw = np.array([float(r["std_yaw_deg"]) for r in rows])
    speeds = np.array([float(r["speed_mps"]) for r in rows])
    ages = np.array([float(r["msg_age_sec"]) for r in rows])

    mean_x = float(np.mean(xs))
    mean_y = float(np.mean(ys))
    mean_z = float(np.mean(zs))
    mean_yaw = circular_mean_deg(yaws)
    mean_yaw_rad = math.radians(mean_yaw)

    dxs = xs - mean_x
    dys = ys - mean_y
    dzs = zs - mean_z
    radials = np.hypot(dxs, dys)
    dyaws = np.array([wrap_deg_180(y - mean_yaw) for y in yaws])

    # 车身坐标系分解：x_body 为车头纵向 (+前/-后)，y_body 为车体横向 (+左/-右)
    cos_y = math.cos(mean_yaw_rad)
    sin_y = math.sin(mean_yaw_rad)
    d_long = dxs * cos_y + dys * sin_y
    d_lat = -dxs * sin_y + dys * cos_y

    n = len(rows)
    ddof = 1 if n > 1 else 0

    enriched_rows = []
    for i, r in enumerate(rows):
        enriched_rows.append({
            "record_seq": r["record_seq"],
            "point_id": pid,
            "point_repeat_idx": r["point_repeat_idx"],
            "local_time": r["local_time"],
            "x_m": f"{xs[i]:.6f}",
            "y_m": f"{ys[i]:.6f}",
            "z_m": f"{zs[i]:.6f}",
            "yaw_deg": f"{yaws[i]:.4f}",
            "dx_cm": f"{dxs[i] * 100:.3f}",
            "dy_cm": f"{dys[i] * 100:.3f}",
            "dz_cm": f"{dzs[i] * 100:.3f}",
            "radial_cm": f"{radials[i] * 100:.3f}",
            "d_long_cm": f"{d_long[i] * 100:.3f}",
            "d_lat_cm": f"{d_lat[i] * 100:.3f}",
            "d_yaw_deg": f"{dyaws[i]:.4f}",
            "speed_mps": f"{speeds[i]:.4f}",
            "msg_age_sec": f"{ages[i]:.3f}",
        })

    summary = {
        "point_id": pid,
        "count": n,
        "time_start": rows[0]["local_time"],
        "time_end": rows[-1]["local_time"],
        "frame_id": rows[0]["frame_id"],
        "child_frame_id": rows[0]["child_frame_id"],
        "mean_x_m": mean_x,
        "mean_y_m": mean_y,
        "mean_z_m": mean_z,
        "mean_yaw_deg": mean_yaw,
        "std_x_cm": float(np.std(dxs, ddof=ddof) * 100),
        "std_y_cm": float(np.std(dys, ddof=ddof) * 100),
        "std_z_cm": float(np.std(dzs, ddof=ddof) * 100),
        "rms_xy_cm": float(np.sqrt(np.mean(radials ** 2)) * 100),
        "cep50_cm": float(np.percentile(radials, 50) * 100),
        "r95_cm": float(np.percentile(radials, 95) * 100),
        "max_radial_cm": float(np.max(radials) * 100),
        "range_x_cm": float((np.max(xs) - np.min(xs)) * 100),
        "range_y_cm": float((np.max(ys) - np.min(ys)) * 100),
        "range_z_cm": float((np.max(zs) - np.min(zs)) * 100),
        "std_long_cm": float(np.std(d_long, ddof=ddof) * 100),
        "std_lat_cm": float(np.std(d_lat, ddof=ddof) * 100),
        "max_abs_long_cm": float(np.max(np.abs(d_long)) * 100),
        "max_abs_lat_cm": float(np.max(np.abs(d_lat)) * 100),
        "range_long_cm": float((np.max(d_long) - np.min(d_long)) * 100),
        "range_lat_cm": float((np.max(d_lat) - np.min(d_lat)) * 100),
        "std_yaw_deg": float(np.std(dyaws, ddof=ddof)),
        "max_abs_yaw_deg": float(np.max(np.abs(dyaws))),
        "range_yaw_deg": float(np.max(dyaws) - np.min(dyaws)),
        "mean_ekf_std_xy_cm": float(np.mean(cov_xy) * 100),
        "mean_ekf_std_yaw_deg": float(np.mean(cov_yaw)),
        "max_speed_mps": float(np.max(speeds)),
        "max_msg_age_sec": float(np.max(ages)),
    }
    return summary, enriched_rows, {
        "dxs_cm": dxs * 100,
        "dys_cm": dys * 100,
        "dzs_cm": dzs * 100,
        "radials_cm": radials * 100,
        "d_long_cm": d_long * 100,
        "d_lat_cm": d_lat * 100,
        "dyaws_deg": dyaws,
        "repeat_idx": np.array([int(r["point_repeat_idx"]) for r in rows]),
    }


def plot_point_scatter(pid: str, summary: dict, arrays: dict, out_png: str):
    dxs = arrays["dxs_cm"]
    dys = arrays["dys_cm"]
    d_long = arrays["d_long_cm"]
    d_lat = arrays["d_lat_cm"]
    radials = arrays["radials_cm"]
    dyaws = arrays["dyaws_deg"]
    idxs = arrays["repeat_idx"]

    fig, axes = plt.subplots(1, 2, figsize=(13.5, 6.2), dpi=160)
    fig.suptitle(
        f"点位 {pid} 重复定位精度散点分析 (n={summary['count']}, 坐标系: {summary['frame_id']} -> {summary['child_frame_id']})\n"
        f"均值位姿: X={summary['mean_x_m']:.4f} m, Y={summary['mean_y_m']:.4f} m, "
        f"Z={summary['mean_z_m']:.4f} m, Yaw={summary['mean_yaw_deg']:.2f}° | "
        f"采集时段: {summary['time_start'][:19]} ~ {summary['time_end'][11:19]} (Asia/Shanghai)",
        fontsize=11,
        fontweight="bold",
        y=0.98,
    )

    # 左图：map 坐标系 XY 相对均值偏差散点图 (单位: cm)
    ax1 = axes[0]
    lim = max(3.5, float(np.max(np.abs(np.concatenate([dxs, dys])))) * 1.35)
    for r_cm, ls, lbl in [
        (1.0, ":", "R = 1 cm"),
        (2.0, "--", "R = 2 cm"),
        (summary["max_radial_cm"], "-.", f"最大径向 = {summary['max_radial_cm']:.2f} cm"),
    ]:
        if r_cm <= lim * 1.15:
            ax1.add_patch(Circle((0, 0), r_cm, fill=False, linestyle=ls, linewidth=1.1, edgecolor="#666666", label=lbl))

    sc = ax1.scatter(dxs, dys, c=idxs, cmap="viridis", s=95, edgecolors="black", linewidths=0.9, zorder=4)
    ax1.scatter([0], [0], marker="+", s=180, color="red", linewidths=2.0, zorder=5, label="样本均值中心 (0, 0)")

    # 在均值中心画车头朝向箭头
    yaw_rad = math.radians(summary["mean_yaw_deg"])
    arrow_len = lim * 0.28
    ax1.annotate(
        "",
        xy=(arrow_len * math.cos(yaw_rad), arrow_len * math.sin(yaw_rad)),
        xytext=(0, 0),
        arrowprops=dict(arrowstyle="->", color="crimson", lw=2.0),
        zorder=6,
    )
    ax1.text(
        arrow_len * 1.12 * math.cos(yaw_rad),
        arrow_len * 1.12 * math.sin(yaw_rad),
        "车头朝向",
        color="crimson",
        fontsize=9,
        ha="center",
        va="center",
        fontweight="bold",
    )

    for i, idx in enumerate(idxs):
        ax1.annotate(
            f"#{idx}",
            (dxs[i], dys[i]),
            textcoords="offset points",
            xytext=(6, 5),
            fontsize=8.5,
            fontweight="bold",
            color="#222222",
        )

    ax1.axhline(0, color="#bbbbbb", linewidth=0.8)
    ax1.axvline(0, color="#bbbbbb", linewidth=0.8)
    ax1.set_xlim(-lim, lim)
    ax1.set_ylim(-lim, lim)
    ax1.set_aspect("equal", adjustable="box")
    ax1.grid(True, linestyle=":", alpha=0.5)
    ax1.set_xlabel("ΔX 相对均值偏差 (cm, map 坐标系)", fontsize=10)
    ax1.set_ylabel("ΔY 相对均值偏差 (cm, map 坐标系)", fontsize=10)
    ax1.set_title("map 坐标系二维位置散点图 (单位: cm)", fontsize=10.5, pad=8)
    ax1.legend(loc="upper right", fontsize=8.2, framealpha=0.9)

    cbar = fig.colorbar(sc, ax=ax1, fraction=0.046, pad=0.04)
    cbar.set_label("重复次序 (#)", fontsize=9)

    stats_text = (
        f"RMS 径向: {summary['rms_xy_cm']:.2f} cm\n"
        f"CEP50: {summary['cep50_cm']:.2f} cm | R95: {summary['r95_cm']:.2f} cm\n"
        f"X 极差: {summary['range_x_cm']:.2f} cm (σ={summary['std_x_cm']:.2f})\n"
        f"Y 极差: {summary['range_y_cm']:.2f} cm (σ={summary['std_y_cm']:.2f})\n"
        f"纵向极差: {summary['range_long_cm']:.2f} cm (σ={summary['std_long_cm']:.2f})\n"
        f"横向极差: {summary['range_lat_cm']:.2f} cm (σ={summary['std_lat_cm']:.2f})\n"
        f"Yaw 极差: {summary['range_yaw_deg']:.3f}° (σ={summary['std_yaw_deg']:.3f}°)"
    )
    ax1.text(
        0.02,
        0.02,
        stats_text,
        transform=ax1.transAxes,
        fontsize=8.2,
        va="bottom",
        ha="left",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#f8f9fa", edgecolor="#cccccc", alpha=0.92),
    )

    # 右图：各次重复的车身纵向/横向/径向偏差及 Yaw 偏差趋势
    ax2 = axes[1]
    ax2.plot(idxs, d_long, marker="o", linewidth=1.6, color="#1f77b4", label="纵向偏差 ΔLong (cm, +前/-后)")
    ax2.plot(idxs, d_lat, marker="s", linewidth=1.6, color="#2ca02c", label="横向偏差 ΔLat (cm, +左/-右)")
    ax2.plot(idxs, radials, marker="^", linewidth=1.3, linestyle="--", color="#ff7f0e", label="径向偏差 Radial (cm)")
    ax2.axhline(0, color="#999999", linewidth=0.8)
    ax2.set_xticks(idxs)
    ax2.set_xlabel("重复次序 (#)", fontsize=10)
    ax2.set_ylabel("位置偏差 (cm)", fontsize=10)
    ax2.set_title("各次重复偏差变化趋势 (车身坐标系 & 航向)", fontsize=10.5, pad=8)
    ax2.grid(True, linestyle=":", alpha=0.5)

    ax2_yaw = ax2.twinx()
    ax2_yaw.plot(idxs, dyaws, marker="D", linewidth=1.3, linestyle=":", color="#d62728", label="航向偏差 ΔYaw (deg)")
    ax2_yaw.set_ylabel("航向角偏差 ΔYaw (deg)", fontsize=10, color="#d62728")
    ax2_yaw.tick_params(axis="y", labelcolor="#d62728")

    lines1, labels1 = ax2.get_legend_handles_labels()
    lines2, labels2 = ax2_yaw.get_legend_handles_labels()
    ax2.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=8.2, framealpha=0.9)

    plt.tight_layout(rect=[0, 0, 1, 0.91])
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="重复定位精度数据分析与散点图绘制")
    parser.add_argument("input_csv", help="record_repeat_localization.py 生成的 CSV 文件路径")
    parser.add_argument("-o", "--output-dir", required=True, help="分析结果输出目录")
    args = parser.parse_args()

    os.makedirs(args.output_dir, exist_ok=True)

    with open(args.input_csv, "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    grouped = defaultdict(list)
    for r in rows:
        grouped[r["point_id"]].append(r)

    summaries = []
    all_enriched = []

    # 按点位编号自然排序
    for pid in sorted(grouped.keys(), key=lambda s: (not s.isdigit(), int(s) if s.isdigit() else s)):
        summary, enriched, arrays = analyze_group(pid, grouped[pid])
        summaries.append(summary)
        all_enriched.extend(enriched)
        out_png = os.path.join(args.output_dir, f"point_{pid}_scatter.png")
        plot_point_scatter(pid, summary, arrays, out_png)
        print(f"[OK] 已生成散点图: {out_png}")

    summary_csv = os.path.join(args.output_dir, "summary_by_point.csv")
    if summaries:
        with open(summary_csv, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(summaries[0].keys()))
            writer.writeheader()
            writer.writerows(summaries)

    samples_csv = os.path.join(args.output_dir, "samples_with_errors.csv")
    if all_enriched:
        with open(samples_csv, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(all_enriched[0].keys()))
            writer.writeheader()
            writer.writerows(all_enriched)

    print(f"[OK] 已保存汇总 CSV: {summary_csv}")
    print(f"[OK] 已保存逐样本偏差 CSV: {samples_csv}")

    print("\n=== 统计汇总 ===")
    for s in summaries:
        print(
            f"点位 {s['point_id']} (n={s['count']}): "
            f"RMS_XY={s['rms_xy_cm']:.2f} cm, CEP50={s['cep50_cm']:.2f} cm, R95={s['r95_cm']:.2f} cm, "
            f"MaxRadial={s['max_radial_cm']:.2f} cm | "
            f"纵向σ={s['std_long_cm']:.2f} cm (极差 {s['range_long_cm']:.2f} cm), "
            f"横向σ={s['std_lat_cm']:.2f} cm (极差 {s['range_lat_cm']:.2f} cm) | "
            f"Z极差={s['range_z_cm']:.2f} cm | "
            f"Yawσ={s['std_yaw_deg']:.3f}° (极差 {s['range_yaw_deg']:.3f}°)"
        )


if __name__ == "__main__":
    main()
