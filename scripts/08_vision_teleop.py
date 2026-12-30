"""步驟 08：視覺手勢即時模仿（OpenCV + MediaPipe -> Linker Hand O6）。

功能：
    使用筆電鏡頭即時偵測人手 21 個關鍵點，換算成 6 個關節角度，
    同步驅動 Linker Hand O6 模仿你的手勢！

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


def main() -> None:
    parser = argparse.ArgumentParser(description="Linker Hand O6 視覺手勢即時模仿")
    parser.add_argument("--camera", type=int, default=0, help="攝影機編號（筆電內建鏡頭通常為 0）")
    parser.add_argument("--rate", type=float, default=20.0, help="下發給機械手的最大頻率 Hz（預設 20）")
    parser.add_argument("--dry-run", action="store_true", help="僅開啟鏡頭與骨架預覽，不連線機械手")
    args = parser.parse_args()

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise RuntimeError(f"無法開啟攝影機 {args.camera}，請確認鏡頭未被其他程式佔用。")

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

    print("視覺手勢同步已啟動！按 Space 暫停/恢復，按 H 歸零，按 Q 或 ESC 結束。")

    try:
        with HandTracker() as tracker:
            while True:
                ok, frame = cap.read()
                if not ok:
                    print("讀取鏡頭畫面失敗，結束程式。")
                    break

                # 鏡像翻轉，照鏡子般操作比較直覺
                frame = cv2.flip(frame, 1)
                result = tracker.process_bgr(frame)

                now = time.perf_counter()
                if (
                    controller is not None
                    and sync_enabled
                    and result.detected
                    and result.angles is not None
                    and (now - last_send_t) >= min_send_interval
                ):
                    controller.move_all(result.angles)
                    last_send_t = now

                vis = tracker.draw_overlay(frame, result, sync_enabled=sync_enabled, dry_run=args.dry_run)
                cv2.imshow("Linker Hand O6 - Vision Teleop", vis)

                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), ord("Q"), 27):  # Q or ESC
                    break
                elif key == ord(" "):
                    sync_enabled = not sync_enabled
                    print("同步控制：", "開啟" if sync_enabled else "暫停")
                elif key in (ord("h"), ord("H")) and controller is not None:
                    controller.home()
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
