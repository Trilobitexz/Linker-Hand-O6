"""步驟 08：低延遲視覺手勢即時模仿（OpenCV + MediaPipe -> Linker Hand O6）。

低延遲優化：
    - Windows DirectShow (CAP_DSHOW) + 640x480 + 最小緩衝區 (BUFFERSIZE=1)
    - MediaPipe VIDEO 模式 + 320px 推論縮放
    - 自適應濾波（快動零拖尾、靜止不抖動）
    - 預設 50 Hz CAN 下發（僅在角度有變化時發送）

執行方式（在專案根目錄）：
    python scripts/08_vision_teleop.py              # 實機即時同步控制
    python scripts/08_vision_teleop.py --dry-run    # 只開鏡頭預覽角度（不連機械手）

視窗快捷鍵：
    Space   : 暫停 / 恢復同步傳送給機械手
    H       : 機械手歸零張開
    Q / ESC : 安全退出並讓機械手張開
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from linker_o6.control import O6Controller
from linker_o6.driver import O6Driver
from linker_o6.vision import HandTracker


def open_low_latency_camera(camera_index: int) -> cv2.VideoCapture:
    """以低延遲參數開啟攝影機（Windows 優先使用 DirectShow）。"""
    cap = cv2.VideoCapture(camera_index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(camera_index)
    if not cap.isOpened():
        raise RuntimeError(f"無法開啟攝影機 {camera_index}，請確認鏡頭未被其他程式佔用。")

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def main() -> None:
    parser = argparse.ArgumentParser(description="Linker Hand O6 低延遲視覺手勢即時模仿")
    parser.add_argument("--camera", type=int, default=0, help="攝影機編號（筆電內建鏡頭通常為 0）")
    parser.add_argument("--rate", type=float, default=50.0, help="下發給機械手的最大頻率 Hz（預設 50）")
    parser.add_argument("--lead-ms", type=float, default=65.0, help="速度前饋預測補償時間 ms（預設 65，0 為關閉）")
    parser.add_argument("--dry-run", action="store_true", help="僅開啟鏡頭與骨架預覽，不連線機械手")
    args = parser.parse_args()

    cap = open_low_latency_camera(args.camera)

    driver: O6Driver | None = None
    controller: O6Controller | None = None
    if not args.dry_run:
        print("正在連線至 Linker Hand O6...")
        driver = O6Driver()
        driver.connect()
        controller = O6Controller(driver)
        controller.home()

    sync_enabled = True
    min_send_interval = 1.0 / max(1.0, args.rate)
    last_send_t = 0.0
    last_sent_angles: list[int] | None = None
    prev_frame_t = time.perf_counter()
    fps = 0.0

    print("低延遲視覺手勢同步已啟動！按 Space 暫停/恢復，按 L 開關預測補償，按 H 歸零，按 Q 或 ESC 結束。")

    try:
        with HandTracker(lead_sec=args.lead_ms / 1000.0) as tracker:
            while True:
                ok, frame = cap.read()
                if not ok:
                    print("讀取鏡頭畫面失敗，結束程式。")
                    break

                now = time.perf_counter()
                dt = now - prev_frame_t
                prev_frame_t = now
                if dt > 0:
                    fps = 0.8 * fps + 0.2 * (1.0 / dt) if fps > 0 else (1.0 / dt)

                frame = cv2.flip(frame, 1)
                result = tracker.process_bgr(frame)

                if (
                    controller is not None
                    and sync_enabled
                    and result.detected
                    and result.angles is not None
                    and (now - last_send_t) >= min_send_interval
                    and result.angles != last_sent_angles
                ):
                    controller.move_all(result.angles)
                    last_send_t = now
                    last_sent_angles = list(result.angles)

                active_lead_ms = (tracker.lead_sec * 1000.0) if tracker.lead_enabled else 0.0
                vis = tracker.draw_overlay(
                    frame,
                    result,
                    sync_enabled=sync_enabled,
                    dry_run=args.dry_run,
                    fps=fps,
                    lead_ms=active_lead_ms,
                )
                cv2.imshow("Linker Hand O6 - Vision Teleop", vis)

                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), ord("Q"), 27):
                    break
                elif key == ord(" "):
                    sync_enabled = not sync_enabled
                    print("同步控制：", "開啟" if sync_enabled else "暫停")
                elif key in (ord("l"), ord("L")):
                    tracker.lead_enabled = not tracker.lead_enabled
                    print("預測前饋補償：", f"開啟 ({args.lead_ms:.0f} ms)" if tracker.lead_enabled else "關閉")
                elif key in (ord("h"), ord("H")) and controller is not None:
                    controller.home()
                    last_sent_angles = None
                    print("已回到安全張開姿態。")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        if controller is not None:
            controller.home()
        if driver is not None:
            driver.disconnect()
        print("已安全結束並斷開連線。")


if __name__ == "__main__":
    main()
