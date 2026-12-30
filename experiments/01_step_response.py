"""階段二實驗 01：關節階躍響應（Step Response）速度與延遲基準量測。

功能：
    針對指定關節（或全部 6 個關節）下發階躍角度指令，以高頻率記錄回傳角度，
    計算並輸出：
      - 反應延遲 (Dead Time / Latency, ms)：下發指令到開始移動的時間
      - 90% 到達時間 (Rise Time 90%, ms)：從開始移動到達成 90% 行程的時間
      - 平均速度 (raw units/s)
      - 穩態誤差 (Steady-State Error)
    所有原始時間序列都會存成 CSV 放進 `experiments/data/`，作為拆解前的 Baseline。

執行方式（在專案根目錄）：
    python experiments/01_step_response.py                 # 測試全部 6 個關節
    python experiments/01_step_response.py --joint 2       # 只測試食指 (joint 2)
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from config.hand_config import JOINT_COUNT, JOINT_NAMES
from linker_o6.control import O6Controller
from linker_o6.driver import O6Driver
from linker_o6.utils import CSVExperimentLogger, make_experiment_csv_path


@dataclass
class StepMetrics:
    joint: int
    name: str
    direction: str
    start_angle: int
    target_angle: int
    latency_ms: float | None
    rise_90_ms: float | None
    avg_speed_ups: float | None
    final_angle: int
    steady_error: int


def run_single_step(
    driver: O6Driver,
    controller: O6Controller,
    logger: CSVExperimentLogger,
    joint_idx: int,
    target_angle: int,
    direction_label: str,
    window_sec: float = 1.5,
    poll_interval_sec: float = 0.01,
) -> StepMetrics:
    """執行單次階躍測試並記錄時間序列。"""
    before = driver.get_angles()
    start_angle = before[joint_idx]
    delta = target_angle - start_angle

    t0 = time.perf_counter()
    controller.move_single_joint(joint_idx, target_angle)

    latency_ms: float | None = None
    rise_90_ms: float | None = None
    final_angle = start_angle

    threshold_start = 3
    threshold_90 = abs(delta) * 0.9

    while True:
        now = time.perf_counter()
        elapsed_ms = (now - t0) * 1000.0
        angles = driver.get_angles()
        actual = angles[joint_idx]
        final_angle = actual

        logger.write_row(
            {
                "joint": joint_idx,
                "joint_name": JOINT_NAMES[joint_idx],
                "direction": direction_label,
                "t_ms": f"{elapsed_ms:.2f}",
                "start_angle": start_angle,
                "target_angle": target_angle,
                "actual_angle": actual,
                "error": actual - target_angle,
            }
        )

        moved = abs(actual - start_angle)
        if latency_ms is None and moved >= threshold_start:
            latency_ms = elapsed_ms
        if rise_90_ms is None and threshold_90 > 0 and moved >= threshold_90:
            rise_90_ms = elapsed_ms

        if elapsed_ms >= window_sec * 1000.0:
            break
        time.sleep(poll_interval_sec)

    avg_speed: float | None = None
    if latency_ms is not None and rise_90_ms is not None and rise_90_ms > latency_ms:
        move_time_s = (rise_90_ms - latency_ms) / 1000.0
        avg_speed = (abs(delta) * 0.9) / move_time_s

    return StepMetrics(
        joint=joint_idx,
        name=JOINT_NAMES[joint_idx],
        direction=direction_label,
        start_angle=start_angle,
        target_angle=target_angle,
        latency_ms=latency_ms,
        rise_90_ms=rise_90_ms,
        avg_speed_ups=avg_speed,
        final_angle=final_angle,
        steady_error=final_angle - target_angle,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Linker Hand O6 階躍響應速度與延遲量測")
    parser.add_argument(
        "--joint",
        type=int,
        choices=range(JOINT_COUNT),
        help="只測試單一關節 (0~5)；省略則依序測試全部 6 個關節",
    )
    parser.add_argument("--bend-angle", type=int, default=100, help="彎曲目標角度（預設 100）")
    parser.add_argument("--open-angle", type=int, default=250, help="張開目標角度（預設 250）")
    args = parser.parse_args()

    joints = [args.joint] if args.joint is not None else list(range(JOINT_COUNT))
    csv_path = make_experiment_csv_path("step_response")
    fieldnames = [
        "joint",
        "joint_name",
        "direction",
        "t_ms",
        "start_angle",
        "target_angle",
        "actual_angle",
        "error",
    ]

    results: list[StepMetrics] = []
    print(f"開始階躍響應基準量測，數據將儲存至：{csv_path}")

    with O6Driver() as driver, CSVExperimentLogger(csv_path, fieldnames) as logger:
        controller = O6Controller(driver)
        controller.home()
        time.sleep(0.8)

        for idx in joints:
            print(f"  量測關節 [{idx}] {JOINT_NAMES[idx]} (彎曲 -> 張開)...", flush=True)
            m_close = run_single_step(driver, controller, logger, idx, args.bend_angle, "close")
            results.append(m_close)
            m_open = run_single_step(driver, controller, logger, idx, args.open_angle, "open")
            results.append(m_open)

        controller.home()

    print("\n=== 階段二：階躍響應基準量測結果 ===")
    header = f"{'關節':<14} {'方向':<6} {'起->終':<10} {'延遲(ms)':>9} {'90%時間(ms)':>11} {'均速(u/s)':>10} {'穩態誤差':>8}"
    print(header)
    print("-" * len(header))
    for r in results:
        lat = f"{r.latency_ms:.1f}" if r.latency_ms is not None else "N/A"
        r90 = f"{r.rise_90_ms:.1f}" if r.rise_90_ms is not None else "N/A"
        spd = f"{r.avg_speed_ups:.1f}" if r.avg_speed_ups is not None else "N/A"
        print(
            f"[{r.joint}] {r.name:<10} {r.direction:<6} "
            f"{r.start_angle:3d}->{r.target_angle:3d}   "
            f"{lat:>9} {r90:>11} {spd:>10} {r.steady_error:>+8d}"
        )

    print(f"\n完整時間序列已存檔：{csv_path}")


if __name__ == "__main__":
    main()
