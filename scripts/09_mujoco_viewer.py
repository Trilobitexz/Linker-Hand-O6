"""步驟 09：MuJoCo 3D 物理模擬器（Level 1：互動式虛擬 Linker Hand O6）。

功能：
    在電腦上啟動官方 O6 右手 MuJoCo 物理模型（純 CPU、不需接實機），
    打開右側 Control 面板即可用滑桿即時操控 6 個虛擬致動器，
    滑鼠左鍵旋轉視角、右鍵平移、滾輪縮放。

執行方式（在專案根目錄）：
    python scripts/09_mujoco_viewer.py
"""

from __future__ import annotations

import os
from pathlib import Path

import mujoco
import mujoco.viewer

ROOT_DIR = Path(__file__).resolve().parent.parent
MODEL_DIR = ROOT_DIR / "assets" / "mujoco_o6"
MODEL_FILE = "o6_right.xml"


def main() -> None:
    xml_path = MODEL_DIR / MODEL_FILE
    if not xml_path.exists():
        raise FileNotFoundError(
            f"找不到 MuJoCo 模型：{xml_path}\n"
            "請確認已從 linker-bot/linker-sim-assets 下載 hands/o6 至 assets/mujoco_o6/。"
        )

    # 切換工作目錄至模型資料夾，讓相對路徑的 mesh 與貼圖可正確載入（亦避免中文路徑問題）
    prev_cwd = os.getcwd()
    try:
        os.chdir(MODEL_DIR)
        model = mujoco.MjModel.from_xml_path(MODEL_FILE)
        data = mujoco.MjData(model)
    finally:
        os.chdir(prev_cwd)

    print("MuJoCo O6 右手 3D 物理視窗已開啟！")
    print("操作提示：打開右側 'Control' 分頁可用滑桿操控 6 顆虛擬馬達；滑鼠左鍵旋轉、右鍵平移、滾輪縮放。")
    mujoco.viewer.launch(model, data)


if __name__ == "__main__":
    main()
