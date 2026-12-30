"""步驟 10：鏡頭手勢 + 3D 手腕移動即時控制 MuJoCo 虛擬 O6 抓舉物體。

功能：
    - 你的手指開合 -> 即時控制虛擬 O6 的 6 根手指
    - 你的手掌在鏡頭裡「上下 / 左右 / 前後」移動 -> 虛擬 O6 手掌同步在 3D 空間移動！
    - 可以直接靠近球／方塊、包住抓取、再把物體「舉到空中」移來移去！

執行方式（在專案根目錄）：
    python scripts/10_vision_mujoco_grasp.py

視窗快捷鍵（在 OpenCV 鏡頭視窗內按鍵）：
    1       : 切換抓取「紅球」並放回托柱
    2       : 切換抓取「藍方塊」並放回托柱
    R       : 重置目前物體回托柱（手腕歸位）
    M       : 開啟 / 鎖定手腕 3D 移動（鎖定時手掌固定不動，只動手指）
    G       : 一鍵標準包絡抓握測試
    Space   : 暫停 / 恢復鏡頭同步
    Q / ESC : 結束模擬
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import cv2
import mujoco.viewer

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from linker_o6.sim import O6MuJoCoEnv
from linker_o6.vision import HandTracker


def open_camera(camera_index: int) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(camera_index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(camera_index)
    if not cap.isOpened():
        raise RuntimeError(f"無法開啟攝影機 {camera_index}。")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def main() -> None:
    parser = argparse.ArgumentParser(description="鏡頭手勢 + 3D 手腕即時控制 MuJoCo 虛擬 O6 抓舉")
    parser.add_argument("--camera", type=int, default=0, help="攝影機編號（預設 0）")
    parser.add_argument("--object", choices=("ball", "cube"), default="ball", help="預設物體：ball 或 cube")
    args = parser.parse_args()

    env = O6MuJoCoEnv()
    env.reset_object(args.object)
    env.set_o6_angles([255, 255, 255, 255, 255, 255])

    cap = open_camera(args.camera)
    sync_enabled = True
    wrist_move_enabled = True
    smooth_xyz = [0.0, 0.0, 0.0]
    prev_t = time.perf_counter()
    fps = 0.0

    print("MuJoCo 可移動手腕抓舉模擬已啟動！")
    print("請在 OpenCV 視窗內按鍵：1=紅球, 2=藍方塊, R=重置, M=鎖定/解鎖手腕移動, G=一鍵抓握, Space=暫停, Q=離開。")

    try:
        with (
            HandTracker(lead_sec=0.0) as tracker,
            mujoco.viewer.launch_passive(env.model, env.data) as viewer,
        ):
            viewer.cam.lookat[:] = (0.04, 0.0, 0.11)
            viewer.cam.distance = 0.42
            viewer.cam.azimuth = 135.0
            viewer.cam.elevation = -18.0

            while viewer.is_running():
                ok, frame = cap.read()
                if not ok:
                    break

                now = time.perf_counter()
                dt = now - prev_t
                prev_t = now
                if dt > 0:
                    fps = 0.8 * fps + 0.2 * (1.0 / dt) if fps > 0 else (1.0 / dt)

                frame = cv2.flip(frame, 1)
                result = tracker.process_bgr(frame)

                if sync_enabled and result.detected and result.angles is not None:
                    env.set_o6_angles(result.angles)

                    if wrist_move_enabled and result.landmarks is not None:
                        # 用手腕 (0) 與中指掌骨 (9) 計算畫面位置與手掌大小（深度）
                        lm0 = result.landmarks[0]
                        lm9 = result.landmarks[9]
                        cx = 0.5 * (lm0.x + lm9.x)  # 畫面左右 0~1（0.5 為正中央）
                        cy = 0.5 * (lm0.y + lm9.y)  # 畫面上下 0~1（越小越上方）
                        palm_size = math.hypot(lm9.x - lm0.x, lm9.y - lm0.y)

                        # 映射到 MuJoCo 3D 座標（公尺）：
                        # 左右 (cx) -> Y 軸；上下 (cy) -> Z 軸（可舉起物體）；遠近 (palm_size) -> X 軸
                        target_y = (0.5 - cx) * 0.30
                        target_z = (0.62 - cy) * 0.32
                        target_x = (palm_size - 0.22) * 0.55

                        # 平滑濾波避免手腕抖動把球彈飛
                        alpha = 0.28
                        smooth_xyz[0] = alpha * target_x + (1.0 - alpha) * smooth_xyz[0]
                        smooth_xyz[1] = alpha * target_y + (1.0 - alpha) * smooth_xyz[1]
                        smooth_xyz[2] = alpha * target_z + (1.0 - alpha) * smooth_xyz[2]
                        env.set_wrist_pos(smooth_xyz[0], smooth_xyz[1], smooth_xyz[2])

                env.step(substeps=8)
                viewer.sync()

                vis = tracker.draw_overlay(
                    frame,
                    result,
                    sync_enabled=sync_enabled,
                    dry_run=False,
                    fps=fps,
                    lead_ms=0.0,
                )
                wrist_tag = "WRIST: MOVE [M]" if wrist_move_enabled else "WRIST: LOCK [M]"
                cv2.putText(
                    vis,
                    f"OBJ: {env.active_object.upper()} | {wrist_tag} | [1]Ball [2]Cube [R]Reset",
                    (10, vis.shape[0] - 36),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.44,
                    (120, 235, 255),
                    1,
                    cv2.LINE_AA,
                )
                cv2.imshow("O6 Vision -> MuJoCo Grasp", vis)

                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), ord("Q"), 27):
                    break
                elif key == ord(" "):
                    sync_enabled = not sync_enabled
                elif key in (ord("m"), ord("M")):
                    wrist_move_enabled = not wrist_move_enabled
                    print("手腕 3D 移動：", "開啟" if wrist_move_enabled else "鎖定")
                elif key in (ord("r"), ord("R")):
                    smooth_xyz = [0.0, 0.0, 0.0]
                    env.set_wrist_pos(0.0, 0.0, 0.0)
                    env.reset_object()
                    print(f"已重置 {env.active_object} 與手腕位置！")
                elif key in (ord("g"), ord("G")):
                    sync_enabled = False
                    env.set_o6_angles([85, 65, 95, 95, 95, 95])
                    print("已執行預設穩固包絡抓握（按 Space 恢復鏡頭同步）！")
                elif key == ord("1"):
                    env.reset_object("ball")
                    print("切換至：紅球 (ball)")
                elif key == ord("2"):
                    env.reset_object("cube")
                    print("切換至：藍方塊 (cube)")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        print("MuJoCo 視覺抓舉模擬已安全結束。")


if __name__ == "__main__":
    main()
