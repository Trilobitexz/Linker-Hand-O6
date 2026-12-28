"""步驟 03：預設手勢展示（張開 -> 半握 -> 捏取 -> 握拳 -> 張開）。

執行方式（在專案根目錄）：
    python scripts/03_demo_gestures.py
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from config.hand_config import CONNECTION_CONFIG
from linker_o6.control import O6Controller
from linker_o6.driver import O6Driver


DEMO_SEQUENCE = ("open", "half", "pinch", "fist", "open")


def main() -> None:
    with O6Driver() as driver:
        controller = O6Controller(driver)
        for gesture in DEMO_SEQUENCE:
            print(f"執行手勢：{gesture}")
            sent = controller.perform_gesture(gesture)
            print(f"  下發角度：{sent}")
            time.sleep(CONNECTION_CONFIG.step_delay_sec * 1.5)

    print("手勢展示完成！")


if __name__ == "__main__":
    main()
