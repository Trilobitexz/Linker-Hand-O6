"""步驟 10：鏡頭手勢即時控制 MuJoCo 虛擬 O6 抓取球／方塊（Level 2）。

功能：
    同時開啟 OpenCV 鏡頭手部追蹤視窗與 MuJoCo 3D 物理模擬視窗，
    用你自己的手在鏡頭前張開、握拳、捏取，即時驅動虛擬 O6 抓取紅球或藍方塊！
    完全不需連接實機即可測試各種抓取姿態與演算法。

執行方式（在專案根目錄）：
    python scripts/10_vision_mujoco_grasp.py

視窗快捷鍵（在 OpenCV 鏡頭視窗內按鍵）：
    1       : 切換抓取「紅球」並放回掌心
    2       : 切換抓取「藍方塊」並放回掌心
    R       : 重置目前物體回到掌心
    Space   : 暫停 / 恢復鏡頭同步
    Q / ESC : 結束模擬
"""

from __future__ import annotations

import argparse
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
    parser = argparse.ArgumentParser(description="鏡頭手勢即時控制 MuJoCo 虛擬 O6 抓物")
    parser.add_argument("--camera", type=int, default=0, help="攝影機編號（預設 0）")
    parser.add_argument("--object", choices=("ball", "cube"), default="ball", help="預設物體：ball 或 cube")
    args = parser.parse_args()

    env = O6MuJoCoEnv()
    env.reset_object(args.object)
    env.set_o6_angles([255, 255, 255, 255, 255, 255])

    cap = open_camera(args.camera)
    sync_enabled = True
    prev_t = time.perf_counter()
    fps = 0.0

    print("MuJoCo + 鏡頭手勢抓物模擬已啟動！")
    print("請在 OpenCV 視窗內按鍵：1=紅球, 2=藍方塊, R=重置物體, Space=暫停同步, Q=離開。")

    try:
        with (
            HandTracker(lead_sec=0.0) as tracker,
            mujoco.viewer.launch_passive(env.model, env.data) as viewer,
        ):
            # 設定較佳的初始觀察視角（斜前方看手掌與物體）
            viewer.cam.lookat[:] = (0.04, 0.0, 0.09)
            viewer.cam.distance = 0.34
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

                # 推進物理引擎（每幀約 ~16ms = 8 個 2.08ms 子步）並更新 3D 畫面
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
                cv2.putText(
                    vis,
                    f"OBJ: {env.active_object.upper()}  [1]Ball [2]Cube [R]Reset",
                    (10, vis.shape[0] - 36),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.50,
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
                elif key in (ord("r"), ord("R")):
                    env.reset_object()
                    print(f"已重置 {env.active_object} 至掌心！")
                elif key == ord("1"):
                    env.reset_object("ball")
                    print("切換至：紅球 (ball)")
                elif key == ord("2"):
                    env.reset_object("cube")
                    print("切換至：藍方塊 (cube)")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        print("MuJoCo 視覺抓物模擬已安全結束。")


if __name__ == "__main__":
    main()
