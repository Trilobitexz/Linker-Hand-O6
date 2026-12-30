"""步驟 11：觸覺防滑抓取（輕抓接觸 + 10x4 壓力重心滑動偵測自動補力）。

功能：
    1. 先執行觸覺自適應輕抓，各指輕觸物體即鎖定。
    2. 進入握持防滑監控（預設 8 秒）：持續追蹤各接觸指尖的 10x4 壓力重心 (CoP) 與總壓力。
       當你輕輕往下拉動物體（模擬滑落），系統一偵測到重心偏移或壓力驟降，
       就會自動微幅加壓防滑！

執行方式（在專案根目錄）：
    python scripts/11_anti_slip_grasp.py
    python scripts/11_anti_slip_grasp.py --threshold 25 --hold 10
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
    parser = argparse.ArgumentParser(description="Linker Hand O6 觸覺防滑抓取展示")
    parser.add_argument("--threshold", type=int, default=TACTILE_CONFIG.contact_threshold, help="初始輕抓接觸門檻")
    parser.add_argument("--hold", type=float, default=8.0, help="防滑監控握持秒數（預設 8 秒）")
    parser.add_argument("--no-wait", action="store_true", help="不等待按 Enter，直接開始")
    args = parser.parse_args()

    with O6Driver() as driver:
        controller = O6Controller(driver, enable_collision_guard=True)

        print("1. 回到全張開姿態 (open)...")
        controller.perform_gesture_smooth("open", duration_sec=0.8)

        if args.no_wait:
            time.sleep(1.0)
        else:
            input("2. 請將紙杯／水瓶放入掌心，按 Enter 開始輕抓與防滑監控...")

        print("3. 執行觸覺自適應輕抓...")
        grasp_res = controller.gentle_grasp(contact_threshold=args.threshold)
        print(f"   輕抓完成！角度={grasp_res['final_angles']} | 峰值壓力={grasp_res['peak_forces']}")

        print(f"\n4. 進入防滑監控（{args.hold:.1f} 秒）—— 可試著輕輕往下拉動物體測試自動補力！")

        def on_slip(angles: list[int], events: list[str]) -> None:
            print(f"   [偵測滑動 -> 自動補力!] {', '.join(events)} -> 新角度={angles}", flush=True)

        slip_res = controller.hold_with_anti_slip(
            initial_angles=grasp_res["final_angles"],
            hold_sec=args.hold,
            on_slip=on_slip,
        )

        print(f"\n=== 防滑監控結束：共觸發 {slip_res['slip_events']} 次防滑補力 ===")
        print("5. 緩慢張開釋放物體...")
        controller.perform_gesture_smooth("open", duration_sec=0.8)

    print("觸覺防滑抓取完成！")


if __name__ == "__main__":
    main()
