"""階段二實驗 04：自動產出專題簡報高清圖表（300 DPI PNG）。

讀取 `experiments/data/` 中最新的基準測試 CSV，自動輸出 3 張論文／簡報級圖表至 `docs/figures/`：
    1. 01_step_response_6joints.png : 六關節階躍響應曲線＋大拇指 vs 四指均速對比
    2. 02_latency_breakdown.png     : 76.4 ms 折返延遲來源拆解（CAN / 背隙 / 內部啟動）
    3. 03_speed_vs_latency.png      : 不同速度檔位（255 / 180 / 120）之速度與延遲對比

執行方式（在專案根目錄）：
    python experiments/04_plot_reports.py
"""

from __future__ import annotations

import csv
import os
import statistics
import tempfile
from collections import defaultdict
from pathlib import Path

# 避免受限環境寫入系統 matplotlib cache 失敗
os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "mpl_cache_o6"))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
DATA_DIR = ROOT_DIR / "experiments" / "data"
FIG_DIR = ROOT_DIR / "docs" / "figures"

# 設定支援繁體中文的字型與高清排版樣式
plt.rcParams["font.sans-serif"] = ["Microsoft JhengHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["figure.dpi"] = 150
plt.rcParams["savefig.dpi"] = 300


def latest_csv(prefix: str) -> Path:
    matches = sorted(DATA_DIR.glob(f"{prefix}_*.csv"))
    if not matches:
        raise FileNotFoundError(f"在 {DATA_DIR} 找不到 {prefix}_*.csv")
    return matches[-1]


def plot_step_response(step_csv: Path, out_path: Path) -> None:
    """圖 1：六關節閉合階躍響應曲線 + 大拇指 vs 四指速度對比。"""
    curves: dict[int, tuple[str, list[float], list[float]]] = {}
    speeds_by_joint: dict[int, list[float]] = defaultdict(list)

    rows_by_joint_dir: dict[tuple[int, str], list[dict[str, str]]] = defaultdict(list)
    with step_csv.open("r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            j = int(row["joint"])
            d = row["direction"]
            rows_by_joint_dir[(j, d)].append(row)

    joint_labels: dict[int, str] = {}
    for (j, d), rows in sorted(rows_by_joint_dir.items()):
        name = rows[0]["joint_name"]
        joint_labels[j] = f"[{j}] {name}"
        ts = [float(r["t_ms"]) for r in rows]
        angs = [float(r["actual_angle"]) for r in rows]
        start_a = float(rows[0]["start_angle"])
        target_a = float(rows[0]["target_angle"])
        delta = abs(target_a - start_a)

        if d == "close":
            curves[j] = (name, ts, angs)

        lat = next((t for t, a in zip(ts, angs) if abs(a - start_a) >= 3.0), None)
        r90 = next((t for t, a in zip(ts, angs) if abs(a - start_a) >= 0.9 * delta), None)
        if lat is not None and r90 is not None and r90 > lat:
            spd = (0.9 * delta) / ((r90 - lat) / 1000.0)
            speeds_by_joint[j].append(spd)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2), gridspec_kw={"width_ratios": [1.35, 1.0]})
    fig.patch.set_facecolor("white")

    colors = {
        0: "#E63946",  # thumb_flex (紅)
        1: "#F4A261",  # thumb_yaw (橘)
        2: "#1D3557",  # index (深藍)
        3: "#2A9D8F",  # middle (青綠)
        4: "#457B9D",  # ring (藍)
        5: "#6C757D",  # pinky (灰)
    }

    for j in range(6):
        if j not in curves:
            continue
        name, ts, angs = curves[j]
        lw = 2.6 if j in (0, 1) else 1.9
        ls = "-" if j in (0, 1) else "--"
        ax1.plot(ts, angs, label=f"[{j}] {name}", color=colors[j], linewidth=lw, linestyle=ls)

    ax1.axhline(100, color="#333333", linestyle=":", linewidth=1.2, label="目標角度 (100)")
    ax1.axvspan(0, 65, color="#FFE5E5", alpha=0.55, label="反應延遲區 (~60–80 ms)")
    ax1.set_xlim(0, 1000)
    ax1.set_ylim(85, 265)
    ax1.set_xlabel("時間 Time (ms)", fontsize=11)
    ax1.set_ylabel("實測關節角度 Raw Angle (0–255)", fontsize=11)
    ax1.set_title("六關節閉合階躍響應曲線（254 → 100）", fontsize=12.5, fontweight="bold", pad=10)
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.legend(loc="upper right", fontsize=8.8, framealpha=0.92)

    # 右圖：各關節平均速度橫條圖
    joints = sorted(speeds_by_joint.keys())
    avg_spds = [statistics.mean(speeds_by_joint[j]) for j in joints]
    y_pos = np.arange(len(joints))
    bar_colors = [colors[j] for j in joints]

    bars = ax2.barh(y_pos, avg_spds, color=bar_colors, height=0.62, edgecolor="#222222", linewidth=0.5)
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels([joint_labels[j] for j in joints], fontsize=10)
    ax2.invert_yaxis()
    ax2.set_xlim(0, 355)
    ax2.set_xlabel("平均角速度 Average Speed (raw units/s)", fontsize=11)
    ax2.set_title("大拇指 vs 四指平均速度對比", fontsize=12.5, fontweight="bold", pad=10)
    ax2.grid(True, axis="x", linestyle="--", alpha=0.35)

    for bar, spd in zip(bars, avg_spds):
        ax2.text(spd + 6, bar.get_y() + bar.get_height() / 2, f"{spd:.1f} u/s", va="center", fontsize=9.5, fontweight="bold")

    ax2.annotate(
        "大拇指比四指快約 30~40%\n四指速度高度一致 (~210 u/s)",
        xy=(212, 3.2),
        xytext=(150, 4.75),
        fontsize=9,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#FFF8E1", edgecolor="#E0A800"),
    )

    fig.suptitle("Linker Hand O6 基準量測（一）：六關節階躍響應與速度分析", fontsize=14, fontweight="bold", y=0.99)
    plt.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(out_path)
    plt.close(fig)


def plot_latency_breakdown(latency_csv: Path, can_csv: Path, out_path: Path) -> None:
    """圖 2：76.4 ms 折返延遲拆解圖（CAN RTT / 機械背隙 / 內部啟動）與同向 vs 反向對比。"""
    # 計算 CAN 平均 RTT
    rtts: list[float] = []
    with can_csv.open("r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row["direction"] == "RX" and row["rtt_ms"]:
                rtts.append(float(row["rtt_ms"]))
    can_rtt_ms = statistics.mean(rtts) if rtts else 1.6

    # 讀取背隙實驗數據
    same_lats: list[float] = []
    rev_lats: list[float] = []
    with latency_csv.open("r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row["experiment"] != "exp_B_backlash" or not row["latency_ms"]:
                continue
            val = float(row["latency_ms"])
            if row["condition"] == "same_direction_close":
                same_lats.append(val)
            elif row["condition"] == "reverse_direction_open":
                rev_lats.append(val)

    same_mean = statistics.mean(same_lats)
    rev_mean = statistics.mean(rev_lats)
    backlash_ms = max(0.0, rev_mean - same_mean)
    internal_ms = max(0.0, same_mean - can_rtt_ms)
    total_ms = can_rtt_ms + backlash_ms + internal_ms

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.0, 5.0), gridspec_kw={"width_ratios": [1.15, 1.0]})
    fig.patch.set_facecolor("white")

    # 左圖：延遲組成圓餅／甜甜圈圖
    parts = [internal_ms, backlash_ms, can_rtt_ms]
    labels = [
        f"內部 MCU / 馬達啟動\n{internal_ms:.1f} ms ({internal_ms/total_ms*100:.1f}%)",
        f"機械傳動背隙 (Backlash)\n{backlash_ms:.1f} ms ({backlash_ms/total_ms*100:.1f}%)",
        f"CAN 總線往返 (RTT)\n{can_rtt_ms:.2f} ms ({can_rtt_ms/total_ms*100:.1f}%)",
    ]
    pie_colors = ["#E76F51", "#F4A261", "#2A9D8F"]

    wedges, _ = ax1.pie(
        parts,
        colors=pie_colors,
        startangle=130,
        wedgeprops=dict(width=0.45, edgecolor="white", linewidth=2),
    )
    ax1.text(0, 0.05, f"總折返延遲\n{total_ms:.1f} ms", ha="center", va="center", fontsize=12.5, fontweight="bold")
    ax1.legend(wedges, labels, loc="lower center", bbox_to_anchor=(0.5, -0.18), fontsize=9.5, frameon=True)
    ax1.set_title("食指折返反應延遲組成佔比（speed=255）", fontsize=12.5, fontweight="bold", pad=12)

    # 右圖：同向步進 vs 反向折返對比（標出背隙差）
    categories = ["同向連續步進\n(無背隙)", "反向折返步進\n(含機械背隙)"]
    means = [same_mean, rev_mean]
    stds = [
        statistics.stdev(same_lats) if len(same_lats) > 1 else 0.0,
        statistics.stdev(rev_lats) if len(rev_lats) > 1 else 0.0,
    ]
    bars = ax2.bar(categories, means, yerr=stds, capsize=6, color=["#457B9D", "#E76F51"], width=0.48, edgecolor="#222222")
    ax2.set_ylim(0, (rev_mean + max(stds)) * 1.28)
    ax2.set_ylabel("反應延遲 Dead-Time Latency (ms)", fontsize=11)
    ax2.set_title("同向步進 vs 反向折返延遲實測（3 輪平均）", fontsize=12.5, fontweight="bold", pad=12)
    ax2.grid(True, axis="y", linestyle="--", alpha=0.35)

    for bar, m, s in zip(bars, means, stds):
        ax2.text(bar.get_x() + bar.get_width() / 2, m + s + 2.5, f"{m:.1f} ms", ha="center", fontsize=11, fontweight="bold")

    ax2.annotate(
        f"機械背隙差：+{backlash_ms:.1f} ms",
        xy=(1, rev_mean + stds[1] + 7.5),
        xytext=(0.45, (rev_mean + max(stds)) * 1.15),
        ha="center",
        fontsize=10,
        fontweight="bold",
        color="#B22222",
        arrowprops=dict(arrowstyle="->", color="#B22222", lw=1.5),
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#FFF0F0", edgecolor="#E76F51"),
    )

    fig.suptitle("Linker Hand O6 基準量測（二）：76.4 ms 反應延遲來源拆解分析", fontsize=14, fontweight="bold", y=0.99)
    plt.tight_layout(rect=[0, 0.04, 1, 0.94])
    fig.savefig(out_path)
    plt.close(fig)


def plot_speed_vs_latency(latency_csv: Path, out_path: Path) -> None:
    """圖 3：不同速度檔位（255 / 180 / 120）的均速與延遲對比。"""
    order = ["speed_255_max", "speed_180_high", "speed_120_mid"]
    display = {
        "speed_255_max": "Speed = 255\n(滿速檔)",
        "speed_180_high": "Speed = 180\n(中高速檔)",
        "speed_120_mid": "Speed = 120\n(中速檔)",
    }
    lats: dict[str, list[float]] = defaultdict(list)
    spds: dict[str, list[float]] = defaultdict(list)

    with latency_csv.open("r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row["experiment"] != "exp_A_firmware":
                continue
            cond = row["condition"]
            if row["latency_ms"]:
                lats[cond].append(float(row["latency_ms"]))
            if row["speed_ups"]:
                spds[cond].append(float(row["speed_ups"]))

    valid = [c for c in order if lats[c] and spds[c]]
    x = np.arange(len(valid))
    mean_spd = [statistics.mean(spds[c]) for c in valid]
    mean_lat = [statistics.mean(lats[c]) for c in valid]

    fig, ax1 = plt.subplots(figsize=(9.5, 5.2))
    fig.patch.set_facecolor("white")

    w = 0.34
    bars1 = ax1.bar(x - w / 2, mean_spd, width=w, color="#2A9D8F", edgecolor="#222222", label="平均角速度 (raw units/s)")
    ax1.set_ylabel("平均角速度 Average Speed (raw units/s)", color="#1E7469", fontsize=11, fontweight="bold")
    ax1.set_ylim(0, max(mean_spd) * 1.28)
    ax1.tick_params(axis="y", labelcolor="#1E7469")
    ax1.set_xticks(x)
    ax1.set_xticklabels([display[c] for c in valid], fontsize=10.5)
    ax1.grid(True, axis="y", linestyle="--", alpha=0.35)

    ax2 = ax1.twinx()
    bars2 = ax2.bar(x + w / 2, mean_lat, width=w, color="#E76F51", edgecolor="#222222", label="反應延遲 (ms)")
    ax2.set_ylabel("反應延遲 Dead-Time Latency (ms)", color="#B84428", fontsize=11, fontweight="bold")
    ax2.set_ylim(0, max(mean_lat) * 1.32)
    ax2.tick_params(axis="y", labelcolor="#B84428")

    for b, v in zip(bars1, mean_spd):
        ax1.text(b.get_x() + b.get_width() / 2, v + 5, f"{v:.1f}", ha="center", fontsize=10, fontweight="bold", color="#1E7469")
    for b, v in zip(bars2, mean_lat):
        ax2.text(b.get_x() + b.get_width() / 2, v + 1.8, f"{v:.1f} ms", ha="center", fontsize=10, fontweight="bold", color="#B84428")

    # 標註關鍵發現
    if len(valid) >= 2:
        diff_lat = mean_lat[0] - mean_lat[1]
        ax2.annotate(
            f"關鍵發現：Speed=180 啟動延遲\n比滿速 255 少了 {diff_lat:.1f} ms！",
            xy=(1 + w / 2, mean_lat[1] + 5.8),
            xytext=(1.15, max(mean_lat) * 1.05),
            fontsize=9.5,
            fontweight="bold",
            arrowprops=dict(arrowstyle="->", color="#B84428", lw=1.5),
            bbox=dict(boxstyle="round,pad=0.4", facecolor="#FFF5EE", edgecolor="#E76F51"),
        )

    h1, l1 = ax1.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=9.5, framealpha=0.92)
    ax1.set_title("Linker Hand O6 基準量測（三）：不同速度檔位（0x05）之速度與延遲對比", fontsize=13, fontweight="bold", pad=12)

    plt.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def main() -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    step_csv = latest_csv("step_response")
    latency_csv = latest_csv("latency_breakdown")
    can_csv = latest_csv("can_capture")

    f1 = FIG_DIR / "01_step_response_6joints.png"
    f2 = FIG_DIR / "02_latency_breakdown.png"
    f3 = FIG_DIR / "03_speed_vs_latency.png"

    plot_step_response(step_csv, f1)
    plot_latency_breakdown(latency_csv, can_csv, f2)
    plot_speed_vs_latency(latency_csv, f3)

    print("已成功產出 3 張高清簡報圖表 (300 DPI)：")
    for p in (f1, f2, f3):
        print(f"  - {p} ({p.stat().st_size // 1024} KB)")


if __name__ == "__main__":
    main()
