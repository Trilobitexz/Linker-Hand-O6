"""步驟 05：連續動作與平滑軌跡展示（波浪手指 + 剪刀石頭布）。

執行方式（在專案根目錄）：
    python scripts/05_demo_smooth_motions.py              # 全部展示（波浪 + 剪刀石頭布）
    python scripts/05_demo_smooth_motions.py --mode wave  # 只跑波浪手指
    python scripts/05_demo_smooth_motions.py --mode rps   # 只跑剪刀石頭布
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from linker_o6.control import O6Controller
from linker_o6.driver import O6Driver


def demo_finger_wave(controller: O6Controller, cycles: int = 2, rate_hz: float = 30.0) -> None:
    """波浪手指：使用相位差正弦波連續驅動食指、中指、無名指、小指。"""
    print("\n=== 1. 波浪手指（平滑正弦波軌跡）===")
    controller.perform_gesture_smooth("open", duration_sec=0.8)

    # 讓四根手指（index=2, middle=3, ring=4, pinky=5）依序產生波浪
    duration_per_cycle = 2.0
    total_time = cycles * duration_per_cycle
    dt = 1.0 / rate_hz
    steps = int(total_time * rate_hz)

    phase_offsets = (0.0, 0.7, 1.4, 2.1)  # 四指相位差（弧度）
    min_val, max_val = 70, 250
    mid = 0.5 * (min_val + max_val)
    amp = 0.5 * (max_val - min_val)

    for step in range(steps):
        t = step * dt
        omega = 2.0 * math.pi * (t / duration_per_cycle)
        fingers = [
            round(mid + amp * math.cos(omega - phi))
            for phi in phase_offsets
        ]
        # 大拇指保持張開 [255, 255]，後面四指做波浪
        controller.move_all([255, 255, *fingers])
        time.sleep(dt)

    controller.perform_gesture_smooth("open", duration_sec=0.8)
    print("波浪手指完成！")


def demo_rock_paper_scissors(controller: O6Controller) -> None:
    """剪刀、石頭、布平滑切換展示。"""
    print("\n=== 2. 剪刀・石頭・布（餘弦緩入緩出平滑切換）===")
    sequence = (
        ("剪刀 (scissors)", "scissors"),
        ("石頭 (rock)", "rock"),
        ("布 (paper)", "paper"),
        ("剪刀 (scissors)", "scissors"),
        ("布 (paper / open)", "open"),
    )
    for label, gesture in sequence:
        print(f"  -> {label}")
        controller.perform_gesture_smooth(gesture, duration_sec=0.7, rate_hz=30.0)
        time.sleep(0.8)

    print("剪刀石頭布展示完成！")


def main() -> None:
    parser = argparse.ArgumentParser(description="Linker Hand O6 平滑軌跡與連續動作展示")
    parser.add_argument(
        "--mode",
        choices=("all", "wave", "rps"),
        default="all",
        help="選擇展示項目：all (全部)、wave (波浪手指)、rps (剪刀石頭布)",
    )
    args = parser.parse_args()

    with O6Driver() as driver:
        controller = O6Controller(driver)
        if args.mode in ("all", "wave"):
            demo_finger_wave(controller)
        if args.mode in ("all", "rps"):
            demo_rock_paper_scissors(controller)

    print("\n所有連續動作展示完成！")


if __name__ == "__main__":
    main()
