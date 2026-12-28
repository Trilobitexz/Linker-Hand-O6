"""步驟 02：單指獨立測試（逐一驗證 6 個關節的編號與方向）。

執行方式（在專案根目錄）：
    python scripts/02_test_single_finger.py --joint 2 --angle 120
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from config.hand_config import CONNECTION_CONFIG, JOINT_COUNT, JOINT_NAMES
from linker_o6.control import O6Controller
from linker_o6.driver import O6Driver


def main() -> None:
    parser = argparse.ArgumentParser(description="測試單一關節移動")
    parser.add_argument(
        "--joint",
        type=int,
        required=True,
        choices=range(JOINT_COUNT),
        help=f"關節編號 (0~{JOINT_COUNT - 1})",
    )
    parser.add_argument(
        "--angle",
        type=int,
        default=120,
        help="目標角度 (0~255，預設 120)",
    )
    args = parser.parse_args()

    joint_name = JOINT_NAMES[args.joint]
    with O6Driver() as driver:
        controller = O6Controller(driver)

        print("1. 先回到安全張開姿態 (open)...")
        controller.home()
        time.sleep(CONNECTION_CONFIG.step_delay_sec)

        print(f"2. 移動關節 [{args.joint}] {joint_name} -> {args.angle}")
        controller.move_single_joint(args.joint, args.angle)
        time.sleep(CONNECTION_CONFIG.step_delay_sec)
        print("   目前角度：", driver.get_angles())

        print("3. 回到安全張開姿態 (open)...")
        controller.home()
        time.sleep(CONNECTION_CONFIG.step_delay_sec)

    print("單指測試完成！")


if __name__ == "__main__":
    main()
