#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
=============================================================================
脚本名称: test_network_latency.py
功能描述:
    测试访问 agv.byd.com (MQTT服务端默认端口1883) 与 www.baidu.com (Web默认端口80)
    的网络延迟，支持测量 TCP 建连延迟 (三次握手 RTT) 和 ICMP Ping 延迟，
    并将测试结果绘制为高清对比折线图，生成详细的统计指标报表。

背景说明:
    在 ROS2_DEV_MQTT-3-23 代码中:
    - 配置文件: agv_config.yaml 中配置了 mqtt_broker_host: "agv.byd.com", mqtt_broker_port: 1883
    - 代码实现: mqtt_client.cpp 使用 Eclipse Paho MQTT C++ 异步客户端，
      通过底层 TCP 协议直连 "tcp://agv.byd.com:1883"。
    - 本脚本专门模拟和测量该访问链路的底层网络延迟，不修改任何现有项目代码。

使用方式:
    1. 默认测试模式 (TCP握手延迟，30次采样，间隔1秒):
       python3 test_network_latency.py

    2. ICMP Ping 模式:
       python3 test_network_latency.py --mode ping

    3. 双模同时测试 (TCP 建连 + ICMP Ping, 生成双子图):
       python3 test_network_latency.py --mode both -c 30 -i 1.0

    4. 自定义采样次数、间隔及输出图片名称:
       python3 test_network_latency.py -c 50 -i 0.5 -o my_latency_chart.png

    5. 保存原始数据为 CSV 文件:
       python3 test_network_latency.py --csv latency_data.csv
=============================================================================
"""

import os
import sys
import re
import time
import socket
import argparse
import subprocess
import statistics
from typing import List, Optional, Tuple, Dict

# 配置 Matplotlib 临时目录避免权限警告
os.environ['MPLCONFIGDIR'] = '/tmp/matplotlib'
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager


def setup_matplotlib_font() -> bool:
    """配置 Matplotlib 支持中文字符渲染，若无可降级为英文以防乱码"""
    cjk_fonts = [
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',
        '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc',
        '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
    ]
    font_loaded = False
    for font_path in cjk_fonts:
        if os.path.exists(font_path):
            try:
                font_manager.fontManager.addfont(font_path)
                prop = font_manager.FontProperties(fname=font_path)
                plt.rcParams['font.sans-serif'] = [prop.get_name(), 'DejaVu Sans', 'sans-serif']
                font_loaded = True
                break
            except Exception:
                continue

    if not font_loaded:
        plt.rcParams['font.sans-serif'] = ['DejaVu Sans', 'Arial', 'sans-serif']

    plt.rcParams['axes.unicode_minus'] = False
    return font_loaded


def resolve_domain(host: str) -> Tuple[Optional[str], float]:
    """解析域名获取 IP 地址及 DNS 解析耗时(ms)"""
    t0 = time.perf_counter()
    try:
        ip = socket.gethostbyname(host)
        t1 = time.perf_counter()
        return ip, (t1 - t0) * 1000.0
    except Exception:
        return None, 0.0


def measure_tcp_connect_latency(target_ip: str, port: int, timeout: float = 2.0) -> Optional[float]:
    """
    测量 TCP 三次握手建连延迟 (单位: ms)
    通过底层 socket 发起 SYN 并等待 SYN-ACK，直接反映 MQTT/HTTP 等协议的传输层连通延迟。
    不需要 root/raw-socket 权限，防火墙穿透性好。
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(timeout)
    t0 = time.perf_counter()
    try:
        sock.connect((target_ip, port))
        t1 = time.perf_counter()
        return (t1 - t0) * 1000.0
    except Exception:
        return None
    finally:
        try:
            sock.close()
        except Exception:
            pass


def measure_icmp_ping_latency(host: str, timeout: float = 2.0) -> Optional[float]:
    """
    调用系统 ping 命令测量 ICMP 往返延时 RTT (单位: ms)
    """
    cmd = ["ping", "-c", "1", "-W", str(max(1, int(timeout))), host]
    try:
        res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=timeout + 1.0)
        if res.returncode == 0:
            # 优先匹配 time=xx.xx ms
            match = re.search(r"time=([\d\.]+)\s*ms", res.stdout)
            if match:
                return float(match.group(1))
            # 备用匹配 rtt min/avg/max/mdev
            match = re.search(r"rtt [^=]+=\s*[\d\.]+/([\d\.]+)/", res.stdout)
            if match:
                return float(match.group(1))
    except Exception:
        pass
    return None


def calculate_stats(latencies: List[Optional[float]]) -> Dict[str, float]:
    """计算样本延迟的各项统计指标"""
    total = len(latencies)
    valid = [v for v in latencies if v is not None]
    valid_count = len(valid)
    loss_count = total - valid_count
    loss_rate = (loss_count / total * 100.0) if total > 0 else 0.0

    if valid_count > 0:
        return {
            "total": total,
            "valid": valid_count,
            "loss_count": loss_count,
            "loss_rate": loss_rate,
            "min": min(valid),
            "max": max(valid),
            "avg": statistics.mean(valid),
            "median": statistics.median(valid),
            "stddev": statistics.stdev(valid) if valid_count > 1 else 0.0,
        }
    else:
        return {
            "total": total,
            "valid": 0,
            "loss_count": loss_count,
            "loss_rate": 100.0,
            "min": 0.0,
            "max": 0.0,
            "avg": 0.0,
            "median": 0.0,
            "stddev": 0.0,
        }


def format_stats_text(label: str, s: Dict[str, float]) -> str:
    """生成用于折线图注记卡片的格式化文本"""
    if s["valid"] > 0:
        return (
            f"【{label}】\n"
            f"  • 发送/有效/丢包: {s['total']}/{s['valid']}/{s['loss_count']} (丢包率: {s['loss_rate']:.1f}%)\n"
            f"  • 平均延时: {s['avg']:.2f} ms\n"
            f"  • 最小/最大: {s['min']:.2f} / {s['max']:.2f} ms\n"
            f"  • 中位数: {s['median']:.2f} ms | 抖动(Std): {s['stddev']:.2f} ms"
        )
    else:
        return f"【{label}】\n  • 全部超时/失败 (丢包率: 100.0%)"


def plot_single_latency(
    rounds: List[int],
    data1: List[Optional[float]],
    data2: List[Optional[float]],
    stats1: Dict[str, float],
    stats2: Dict[str, float],
    label1: str,
    label2: str,
    title: str,
    output_path: str,
    has_cjk: bool
):
    """绘制单指标对比折线图"""
    fig, ax = plt.subplots(figsize=(12, 6.5), dpi=150)

    # 颜色与样式配置
    c1 = "#D32F2F"  # BYD Red
    c2 = "#1976D2"  # Baidu Blue

    # 替换 None 为有效值用于连线，并在超时点绘制 X 标记
    valid_rounds1 = [r for r, val in zip(rounds, data1) if val is not None]
    valid_vals1 = [val for val in data1 if val is not None]

    valid_rounds2 = [r for r, val in zip(rounds, data2) if val is not None]
    valid_vals2 = [val for val in data2 if val is not None]

    # 折线绘制
    leg1 = f"{label1} (Avg: {stats1['avg']:.2f}ms, Loss: {stats1['loss_rate']:.1f}%)" if stats1['valid'] > 0 else f"{label1} (100% Timeout)"
    leg2 = f"{label2} (Avg: {stats2['avg']:.2f}ms, Loss: {stats2['loss_rate']:.1f}%)" if stats2['valid'] > 0 else f"{label2} (100% Timeout)"

    if valid_rounds1:
        ax.plot(valid_rounds1, valid_vals1, color=c1, marker='o', markersize=4.5,
                linewidth=1.8, label=leg1, alpha=0.9)
    if valid_rounds2:
        ax.plot(valid_rounds2, valid_vals2, color=c2, marker='s', markersize=4.5,
                linewidth=1.8, label=leg2, alpha=0.9)

    # 标记超时点 (如果有)
    all_valid = valid_vals1 + valid_vals2
    max_y = max(all_valid) if all_valid else 100.0
    timeout_y = max_y * 1.08

    loss_rounds1 = [r for r, val in zip(rounds, data1) if val is None]
    if loss_rounds1:
        ax.scatter(loss_rounds1, [timeout_y] * len(loss_rounds1), color=c1, marker='x',
                   s=60, linewidths=1.8, label=f"{label1} 超时/丢失")

    loss_rounds2 = [r for r, val in zip(rounds, data2) if val is None]
    if loss_rounds2:
        ax.scatter(loss_rounds2, [timeout_y] * len(loss_rounds2), color=c2, marker='x',
                   s=60, linewidths=1.8, label=f"{label2} 超时/丢失")

    # 坐标轴与网格设置
    ax.set_title(title, fontsize=14, fontweight='bold', pad=12)
    ax.set_xlabel("测试采样轮次 (Round Index)", fontsize=11, labelpad=8)
    ax.set_ylabel("网络延迟 (ms)", fontsize=11, labelpad=8)
    ax.grid(True, linestyle='--', alpha=0.55, which='both')
    ax.set_axisbelow(True)

    # 统计卡片信息框
    stats_text = (
        format_stats_text(label1, stats1) + "\n\n" +
        format_stats_text(label2, stats2)
    )
    props = dict(boxstyle='round,pad=0.6', facecolor='#F8F9FA', edgecolor='#CFD8DC', alpha=0.92)
    ax.text(0.02, 0.96, stats_text, transform=ax.transAxes, fontsize=9.5,
            verticalalignment='top', bbox=props, fontfamily='monospace' if not has_cjk else None)

    # 图例配置
    ax.legend(loc='upper right', framealpha=0.9, edgecolor='#CFD8DC', fontsize=9.5)

    plt.tight_layout()
    plt.savefig(output_path, dpi=200)
    plt.close()
    print(f"\n[OK] 对比折线图已保存至: {os.path.abspath(output_path)}")


def plot_dual_subfigures(
    rounds: List[int],
    tcp_data1: List[Optional[float]],
    tcp_data2: List[Optional[float]],
    icmp_data1: List[Optional[float]],
    icmp_data2: List[Optional[float]],
    tcp_stats1: Dict[str, float],
    tcp_stats2: Dict[str, float],
    icmp_stats1: Dict[str, float],
    icmp_stats2: Dict[str, float],
    label1: str,
    label2: str,
    output_path: str,
    has_cjk: bool
):
    """双子图对比 (上图: TCP建连延迟, 下图: ICMP Ping延迟)"""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13, 9.5), dpi=150, sharex=True)

    c1 = "#D32F2F"
    c2 = "#1976D2"

    # 子图1: TCP 建连
    v_r1 = [r for r, val in zip(rounds, tcp_data1) if val is not None]
    v_v1 = [val for val in tcp_data1 if val is not None]
    v_r2 = [r for r, val in zip(rounds, tcp_data2) if val is not None]
    v_v2 = [val for val in tcp_data2 if val is not None]

    if v_r1:
        ax1.plot(v_r1, v_v1, color=c1, marker='o', markersize=4, label=f"{label1} (Avg: {tcp_stats1['avg']:.2f}ms)", alpha=0.9)
    if v_r2:
        ax1.plot(v_r2, v_v2, color=c2, marker='s', markersize=4, label=f"{label2} (Avg: {tcp_stats2['avg']:.2f}ms)", alpha=0.9)

    ax1.set_title("传输层测试: TCP 握手建连延迟对比 (TCP Handshake RTT)", fontsize=12, fontweight='bold')
    ax1.set_ylabel("延迟 (ms)", fontsize=10)
    ax1.grid(True, linestyle='--', alpha=0.5)
    ax1.legend(loc='upper right', fontsize=9)

    s_text1 = (format_stats_text(label1, tcp_stats1) + "\n\n" + format_stats_text(label2, tcp_stats2))
    ax1.text(0.02, 0.95, s_text1, transform=ax1.transAxes, fontsize=8.5, verticalalignment='top',
             bbox=dict(boxstyle='round,pad=0.5', facecolor='#F8F9FA', edgecolor='#CFD8DC', alpha=0.9))

    # 子图2: ICMP Ping
    iv_r1 = [r for r, val in zip(rounds, icmp_data1) if val is not None]
    iv_v1 = [val for val in icmp_data1 if val is not None]
    iv_r2 = [r for r, val in zip(rounds, icmp_data2) if val is not None]
    iv_v2 = [val for val in icmp_data2 if val is not None]

    if iv_r1:
        ax2.plot(iv_r1, iv_v1, color=c1, marker='o', markersize=4, label=f"{label1} (Avg: {icmp_stats1['avg']:.2f}ms)", alpha=0.9)
    if iv_r2:
        ax2.plot(iv_r2, iv_v2, color=c2, marker='s', markersize=4, label=f"{label2} (Avg: {icmp_stats2['avg']:.2f}ms)", alpha=0.9)

    ax2.set_title("网络层测试: ICMP Ping 延迟对比 (ICMP Round-Trip Time)", fontsize=12, fontweight='bold')
    ax2.set_xlabel("测试采样轮次 (Round Index)", fontsize=10)
    ax2.set_ylabel("延迟 (ms)", fontsize=10)
    ax2.grid(True, linestyle='--', alpha=0.5)
    ax2.legend(loc='upper right', fontsize=9)

    s_text2 = (format_stats_text(label1, icmp_stats1) + "\n\n" + format_stats_text(label2, icmp_stats2))
    ax2.text(0.02, 0.95, s_text2, transform=ax2.transAxes, fontsize=8.5, verticalalignment='top',
             bbox=dict(boxstyle='round,pad=0.5', facecolor='#F8F9FA', edgecolor='#CFD8DC', alpha=0.9))

    plt.tight_layout()
    plt.savefig(output_path, dpi=200)
    plt.close()
    print(f"\n[OK] 双子图对比折线图已保存至: {os.path.abspath(output_path)}")


def save_to_csv(csv_path: str, rounds: List[int], host1: str, host2: str,
                mode: str, data: Dict[str, List[Optional[float]]]):
    """保存测试原始数据至 CSV 文件"""
    with open(csv_path, 'w', encoding='utf-8') as f:
        headers = ["Round"]
        cols = []
        for key in data.keys():
            headers.append(key)
            cols.append(data[key])
        f.write(",".join(headers) + "\n")
        for i, r in enumerate(rounds):
            row = [str(r)]
            for col in cols:
                val = col[i]
                row.append(f"{val:.2f}" if val is not None else "TIMEOUT")
            f.write(",".join(row) + "\n")
    print(f"[OK] 原始数据已成功导出至 CSV: {os.path.abspath(csv_path)}")


def print_cli_summary(label1: str, s1: Dict[str, float], label2: str, s2: Dict[str, float], test_type: str):
    """在终端输出漂亮的对齐统计表格"""
    print("\n" + "=" * 70)
    print(f"               网络延迟测试统计报表 [{test_type}]")
    print("=" * 70)
    print(f"{'指标项':<16} | {label1:<24} | {label2:<24}")
    print("-" * 70)
    print(f"{'发送请求数':<16} | {s1['total']:<24} | {s2['total']:<24}")
    print(f"{'有效响应数':<16} | {s1['valid']:<24} | {s2['valid']:<24}")
    print(f"{'丢包/超时数':<16} | {s1['loss_count']:<24} | {s2['loss_count']:<24}")
    print(f"{'丢包率 (%)':<16} | {s1['loss_rate']:.2f}%{'':<18} | {s2['loss_rate']:.2f}%{'':<18}")
    if s1['valid'] > 0 and s2['valid'] > 0:
        print(f"{'最小延迟 (ms)':<16} | {s1['min']:<24.2f} | {s2['min']:<24.2f}")
        print(f"{'最大延迟 (ms)':<16} | {s1['max']:<24.2f} | {s2['max']:<24.2f}")
        print(f"{'平均延迟 (ms)':<16} | {s1['avg']:<24.2f} | {s2['avg']:<24.2f}")
        print(f"{'中位数 (ms)':<16} | {s1['median']:<24.2f} | {s2['median']:<24.2f}")
        print(f"{'抖动 StdDev':<16} | {s1['stddev']:<24.2f} | {s2['stddev']:<24.2f}")
    print("=" * 70)


def main():
    parser = argparse.ArgumentParser(
        description="测试 agv.byd.com 与 www.baidu.com 的网络延迟并生成对比折线图",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
  python3 test_network_latency.py
  python3 test_network_latency.py --mode tcp -c 50 -i 0.5
  python3 test_network_latency.py --mode both -o dual_latency.png --csv data.csv
        """
    )
    parser.add_argument("--host1", default="agv.byd.com", help="目标主机1 (默认: agv.byd.com)")
    parser.add_argument("--port1", type=int, default=1883, help="目标主机1端口 (默认: 1883, MQTT端口)")
    parser.add_argument("--host2", default="www.baidu.com", help="目标主机2 (默认: www.baidu.com)")
    parser.add_argument("--port2", type=int, default=80, help="目标主机2端口 (默认: 80, HTTP端口)")
    parser.add_argument("-c", "--count", type=int, default=30, help="测试采样总轮次 (默认: 30)")
    parser.add_argument("-i", "--interval", type=float, default=1.0, help="采样间隔时间秒数 (默认: 1.0)")
    parser.add_argument("-t", "--timeout", type=float, default=2.0, help="单次连接超时秒数 (默认: 2.0)")
    parser.add_argument("-m", "--mode", choices=["tcp", "ping", "both"], default="tcp",
                        help="测试模式: tcp (三次握手延迟), ping (ICMP延迟), both (两者同时测试) (默认: tcp)")
    parser.add_argument("-o", "--output", default="network_latency_comparison.png", help="生成的折线图文件路径 (默认: network_latency_comparison.png)")
    parser.add_argument("--csv", default=None, help="导出原始数据的 CSV 路径 (可选)")
    parser.add_argument("--no-dns-cache", action="store_true", help="每轮测试重新进行 DNS 解析 (默认启动时解析一次以测试纯网络延迟)")
    parser.add_argument("--mock-dry-run", action="store_true", help=argparse.SUPPRESS) # 内部校验用

    args = parser.parse_args()

    has_cjk = setup_matplotlib_font()

    print("=================================================================")
    print("           网络延迟对比测试工具 (Network Latency Benchmark)        ")
    print("=================================================================")
    print(f"目标1: {args.host1} (TCP端口: {args.port1}) [ROS2_DEV_MQTT 目标]")
    print(f"目标2: {args.host2} (TCP端口: {args.port2}) [公网基准 目标]")
    print(f"采样轮次: {args.count} 轮 | 采样间隔: {args.interval} 秒 | 超时时间: {args.timeout} 秒")
    print(f"测试模式: {args.mode.upper()}")
    print("-----------------------------------------------------------------")

    # 预先解析 DNS (模拟真实客户端连接已解析 IP 的纯网络耗时)
    ip1, dns_t1 = resolve_domain(args.host1)
    ip2, dns_t2 = resolve_domain(args.host2)

    if ip1:
        print(f"[DNS解析成功] {args.host1} -> {ip1} (耗时: {dns_t1:.2f} ms)")
    else:
        print(f"[DNS解析警告] 无法解析 {args.host1}，将直接尝试按原域名请求")
        ip1 = args.host1

    if ip2:
        print(f"[DNS解析成功] {args.host2} -> {ip2} (耗时: {dns_t2:.2f} ms)")
    else:
        print(f"[DNS解析警告] 无法解析 {args.host2}，将直接尝试按原域名请求")
        ip2 = args.host2
    print("-----------------------------------------------------------------")

    label1 = f"{args.host1}:{args.port1}"
    label2 = f"{args.host2}:{args.port2}"

    rounds: List[int] = []
    tcp_res1: List[Optional[float]] = []
    tcp_res2: List[Optional[float]] = []
    icmp_res1: List[Optional[float]] = []
    icmp_res2: List[Optional[float]] = []

    print("[开始采集网络延迟数据... 按 Ctrl+C 可提前中断并出图]\n")

    try:
        for r in range(1, args.count + 1):
            rounds.append(r)
            cur_ip1 = ip1 if not args.no_dns_cache else (resolve_domain(args.host1)[0] or args.host1)
            cur_ip2 = ip2 if not args.no_dns_cache else (resolve_domain(args.host2)[0] or args.host2)

            msg_parts = [f"[{r:03d}/{args.count:03d}]"]

            # Mock 模式支持用于内部无网环境单元测试
            if args.mock_dry_run:
                import random
                t1 = random.uniform(12.0, 18.0)
                t2 = random.uniform(28.0, 36.0)
                tcp_res1.append(t1)
                tcp_res2.append(t2)
                icmp_res1.append(t1 - 1.5)
                icmp_res2.append(t2 - 2.0)
                msg_parts.append(f"{label1}: {t1:6.2f} ms | {label2}: {t2:6.2f} ms")
                print(" ".join(msg_parts))
                time.sleep(0.05)
                continue

            # 测试 TCP
            if args.mode in ("tcp", "both"):
                lat1 = measure_tcp_connect_latency(cur_ip1, args.port1, args.timeout)
                lat2 = measure_tcp_connect_latency(cur_ip2, args.port2, args.timeout)
                tcp_res1.append(lat1)
                tcp_res2.append(lat2)

                str1 = f"{lat1:6.2f} ms" if lat1 is not None else " TIMEOUT "
                str2 = f"{lat2:6.2f} ms" if lat2 is not None else " TIMEOUT "
                msg_parts.append(f"TCP [ {label1}: {str1} | {label2}: {str2} ]")

            # 测试 ICMP Ping
            if args.mode in ("ping", "both"):
                ilat1 = measure_icmp_ping_latency(args.host1, args.timeout)
                ilat2 = measure_icmp_ping_latency(args.host2, args.timeout)
                icmp_res1.append(ilat1)
                icmp_res2.append(ilat2)

                istr1 = f"{ilat1:6.2f} ms" if ilat1 is not None else " TIMEOUT "
                istr2 = f"{ilat2:6.2f} ms" if ilat2 is not None else " TIMEOUT "
                msg_parts.append(f"ICMP [ {args.host1}: {istr1} | {args.host2}: {istr2} ]")

            print(" ".join(msg_parts))

            if r < args.count:
                time.sleep(args.interval)

    except KeyboardInterrupt:
        print("\n[用户中断测试] 正在根据已采集的数据生成统计报表与图表...")

    if not rounds:
        print("[错误] 未收集到任何测试数据。")
        sys.exit(1)

    # 统计数据
    tcp_stats1 = calculate_stats(tcp_res1) if tcp_res1 else {}
    tcp_stats2 = calculate_stats(tcp_res2) if tcp_res2 else {}
    icmp_stats1 = calculate_stats(icmp_res1) if icmp_res1 else {}
    icmp_stats2 = calculate_stats(icmp_res2) if icmp_res2 else {}

    # 输出命令行表格
    if args.mode in ("tcp", "both"):
        print_cli_summary(label1, tcp_stats1, label2, tcp_stats2, "TCP 建连握手延迟")

    if args.mode in ("ping", "both"):
        print_cli_summary(args.host1, icmp_stats1, args.host2, icmp_stats2, "ICMP Ping 延迟")

    # 导出 CSV
    if args.csv:
        csv_data = {}
        if args.mode in ("tcp", "both"):
            csv_data[f"TCP_{label1}_ms"] = tcp_res1
            csv_data[f"TCP_{label2}_ms"] = tcp_res2
        if args.mode in ("ping", "both"):
            csv_data[f"ICMP_{args.host1}_ms"] = icmp_res1
            csv_data[f"ICMP_{args.host2}_ms"] = icmp_res2
        save_to_csv(args.csv, rounds, args.host1, args.host2, args.mode, csv_data)

    # 绘制折线图
    if args.mode == "both":
        plot_dual_subfigures(
            rounds, tcp_res1, tcp_res2, icmp_res1, icmp_res2,
            tcp_stats1, tcp_stats2, icmp_stats1, icmp_stats2,
            label1, label2, args.output, has_cjk
        )
    elif args.mode == "tcp":
        plot_single_latency(
            rounds, tcp_res1, tcp_res2, tcp_stats1, tcp_stats2,
            label1, label2,
            f"网络延迟对比: {label1} vs {label2} (TCP 建连握手 RTT)",
            args.output, has_cjk
        )
    else:  # ping
        plot_single_latency(
            rounds, icmp_res1, icmp_res2, icmp_stats1, icmp_stats2,
            args.host1, args.host2,
            f"网络延迟对比: {args.host1} vs {args.host2} (ICMP Ping RTT)",
            args.output, has_cjk
        )


if __name__ == "__main__":
    main()
