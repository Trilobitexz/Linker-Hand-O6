"""步驟 01：連線檢查與狀態讀取（不會下發任何移動指令，最安全的第一步）。

執行方式（在專案根目錄）：
    python scripts/01_check_connection.py
"""

from __future__ import annotations

import sys
from pathlib import Path

# 讓腳本直接執行時能找到專案根目錄的 config/ 與 src/
ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from config.hand_config import JOINT_NAMES
from linker_o6.driver import O6Driver


def main() -> None:
    print("正在透過 CAN 搜尋 Linker Hand O6...")
    with O6Driver() as driver:
        info = driver.get_device_info()
        print("\n=== 裝置資訊 ===")
        for key, value in info.items():
            print(f"  {key}: {value}")

        state = driver.read_state()
        print("\n=== 目前關節狀態 ===")
        for idx, (name, angle) in enumerate(zip(JOINT_NAMES, state.angles)):
            print(f"  [{idx}] {name:<12}: angle={angle}")

        print("\n=== 其他遙測數值 ===")
        print(f"  torques     : {state.torques}")
        print(f"  speeds      : {state.speeds}")
        print(f"  temperatures: {state.temperatures}")
        print(f"  faults      : {state.faults}")

    print("\n連線檢查完成！")


if __name__ == "__main__":
    main()
