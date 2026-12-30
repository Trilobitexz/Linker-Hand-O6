"""步驟 07：觸覺自適應輕抓（Gentle Grasp）。

功能：
    手指緩慢閉合，每根手指獨立監控自己的指尖觸覺感測器：
    一旦某根手指偵測到法向力超過門檻（碰到紙杯、雞蛋或手掌），
    該手指會立刻鎖定在目前角度不再加壓，避免捏扁易碎物體或產生過度干涉。

執行方式（在專案根目錄）：
    python scripts/07_gentle_grasp.py
    python scripts/07_gentle_grasp.py --threshold 20 --hold 3.0
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from config.hand_config import TACTILE_CONFIG
from linker_o6.control import O6Controller
from linker_o6.driver import O6Driver


def main() -> None:
    parser = argparse.ArgumentParser(description="Linker Hand O6 觸覺自適應輕抓展示")
    parser.add_argument(
        "--threshold",
        type=int,
        default=TACTILE_CONFIG.contact_threshold,
        help=f"接觸判定門檻（預設 {TACTILE_CONFIG.contact_threshold}，越小越靈敏）",
    )
    parser.add_argument(
        "--step",
        type=int,
        default=TACTILE_CONFIG.gentle_step,
        help=f"每次閉合步進角度（預設 {TACTILE_CONFIG.gentle_step}）",
    )
    parser.add_argument(
        "--hold",
        type=float,
        default=3.0,
        help="抓穩後保持幾秒再張開（預設 3.0 秒）",
    )
    parser.add_argument(
        "--no-wait",
        action="store_true",
        help="不等待按 Enter，張開後停 1 秒直接開始輕抓",
    )
    args = parser.parse_args()

    with O6Driver() as driver:
        controller = O6Controller(driver)

        print("1. 回到全張開姿態 (open)...")
        controller.perform_gesture_smooth("open", duration_sec=0.8)

        if args.no_wait:
            print("2. 1 秒後開始觸覺輕抓...")
            time.sleep(1.0)
        else:
            input("2. 請將紙杯／物體放進掌心（或準備用手輕觸指尖），按 Enter 開始輕抓...")

        print(f"3. 開始輕抓（接觸門檻={args.threshold}, 步進={args.step}）...")

        def on_tick(angles: list[int], tactile: dict[str, list[int]], locked: set[int]) -> None:
            peaks = {k: max(v) for k, v in tactile.items()}
            print(
                f"   角度={angles} | 壓力Max={list(peaks.values())} | 已鎖定關節={sorted(locked)}",
                flush=True,
            )

        result = controller.gentle_grasp(
            contact_threshold=args.threshold,
            step=args.step,
            on_tick=on_tick,
        )

        print("\n=== 輕抓完成（已鎖定所有手指）===")
        print(f"  最終角度：{result['final_angles']}")
        print(f"  各指峰值壓力：{result['peak_forces']}")
        print(f"4. 保持抓取 {args.hold:.1f} 秒...")
        time.sleep(args.hold)

        print("5. 緩慢張開釋放物體...")
        controller.perform_gesture_smooth("open", duration_sec=0.8)

    print("觸覺自適應輕抓完成！")


if __name__ == "__main__":
    main()
