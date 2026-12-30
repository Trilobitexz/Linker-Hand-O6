"""步驟 08：低延遲視覺手勢即時模仿（含 2 步個人手形校準 + 防干涉保護 + 免切輸入法按鍵）。

低延遲與準度優化：
    - Windows DirectShow (CAP_DSHOW) + 640x480 + BUFFERSIZE=1
    - MediaPipe VIDEO 模式 + 320px 推論縮放
    - 自適應濾波 + 65 ms 速度前饋預測補償
    - 個人化 2 步手形校準（按 C：第一步張開 -> 第二步握拳，自動存檔）
    - 大拇指 × 食指防干涉保護（內建於 O6Controller）
    - Windows 實體按鍵讀取，中文注音輸入法下也能直接按鍵！

執行方式（在專案根目錄）：
    python scripts/08_vision_teleop.py              # 實機即時同步控制
    python scripts/08_vision_teleop.py --dry-run    # 只開鏡頭預覽角度（不連機械手）

快捷鍵：
    C       : 個人手形校準（第 1 次按=記錄張開、第 2 次按=記錄握拳並存檔）
    L       : 開關 65ms 預測前饋補償
    Space   : 暫停 / 恢復同步傳送給機械手
    H       : 機械手歸零張開
    Q / ESC : 安全退出並讓機械手張開
"""

from __future__ import annotations

import argparse
import ctypes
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


class WindowsKeyPoller:
    """直接讀取 Windows 實體按鍵，不受注音輸入法影響。"""

    def __init__(self, vk_codes: dict[str, int]) -> None:
        self._vk_codes = vk_codes
        self._prev: dict[str, bool] = {name: False for name in vk_codes}
        self._user32 = ctypes.windll.user32 if sys.platform == "win32" else None

    def poll_pressed(self) -> set[str]:
        pressed: set[str] = set()
        if self._user32 is None:
            return pressed
        for name, vk in self._vk_codes.items():
            down = bool(self._user32.GetAsyncKeyState(vk) & 0x8000)
            if down and not self._prev[name]:
                pressed.add(name)
            self._prev[name] = down
        return pressed


def open_low_latency_camera(camera_index: int) -> cv2.VideoCapture:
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
    parser.add_argument("--camera", type=int, default=0, help="攝影機編號（預設 0）")
    parser.add_argument("--rate", type=float, default=50.0, help="下發給機械手的最大頻率 Hz（預設 50）")
    parser.add_argument("--lead-ms", type=float, default=65.0, help="速度前饋預測補償 ms（預設 65）")
    parser.add_argument("--dry-run", action="store_true", help="僅開啟鏡頭與骨架預覽，不連線機械手")
    args = parser.parse_args()

    cap = open_low_latency_camera(args.camera)

    driver: O6Driver | None = None
    controller: O6Controller | None = None
    if not args.dry_run:
        print("正在連線至 Linker Hand O6...")
        driver = O6Driver()
        driver.connect()
        controller = O6Controller(driver, enable_collision_guard=True)
        controller.home()

    sync_enabled = True
    min_send_interval = 1.0 / max(1.0, args.rate)
    last_send_t = 0.0
    last_sent_angles: list[int] | None = None
    prev_frame_t = time.perf_counter()
    fps = 0.0
    cal_stage = 0  # 0=正常, 1=已記張開等待握拳
    banner_msg = ""
    banner_until = 0.0

    key_poller = WindowsKeyPoller(
        {
            "C": 0x43,
            "L": 0x4C,
            "H": 0x48,
            "Q": 0x51,
            "ESC": 0x1B,
            "SPACE": 0x20,
        }
    )

    print("低延遲視覺手勢同步已啟動！（支援中文輸入法直接按鍵）")
    print("快捷鍵：C=個人手形校準(張開->握拳), L=預測補償, Space=暫停/恢復, H=歸零, Q/ESC=離開。")

    try:
        with HandTracker(lead_sec=args.lead_ms / 1000.0) as tracker:
            if tracker.is_calibrated:
                print(f"已自動載入個人手形校準檔：{tracker.calibration_path}")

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

                # 顯示個人校準狀態與防干涉保護提示
                cal_tag = "CAL: PERSONAL [C]" if tracker.is_calibrated else "CAL: DEFAULT [C]"
                if cal_stage == 1:
                    cal_tag = "CAL: MAKE FIST & PRESS [C]!"
                cv2.putText(
                    vis,
                    cal_tag,
                    (10, vis.shape[0] - 36),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    (80, 235, 255) if cal_stage == 1 else (180, 240, 180),
                    1,
                    cv2.LINE_AA,
                )

                if controller is not None and controller.last_guard_reason:
                    cv2.putText(
                        vis,
                        "GUARD: THUMB-INDEX SAFE CLAMP",
                        (295, 32),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.50,
                        (60, 140, 255),
                        2,
                        cv2.LINE_AA,
                    )

                if now < banner_until and banner_msg:
                    cv2.putText(
                        vis,
                        banner_msg,
                        (295, 62),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.52,
                        (80, 255, 200),
                        2,
                        cv2.LINE_AA,
                    )

                cv2.imshow("Linker Hand O6 - Vision Teleop", vis)
                cv2.waitKey(1)

                pressed = key_poller.poll_pressed()
                if "Q" in pressed or "ESC" in pressed:
                    break
                if "SPACE" in pressed:
                    sync_enabled = not sync_enabled
                    print("同步控制：", "開啟" if sync_enabled else "暫停")
                if "L" in pressed:
                    tracker.lead_enabled = not tracker.lead_enabled
                    print("預測前饋補償：", f"開啟 ({args.lead_ms:.0f} ms)" if tracker.lead_enabled else "關閉")
                if "H" in pressed and controller is not None:
                    controller.home()
                    last_sent_angles = None
                    print("已回到安全張開姿態。")
                if "C" in pressed:
                    if cal_stage == 0:
                        if tracker.capture_calibration_open():
                            cal_stage = 1
                            banner_msg = "1/2 OPEN SAVED -> MAKE FIST & PRESS [C]"
                            banner_until = now + 4.0
                            print("校準 1/2：已記錄『張開』手形！請握拳後再按一次 C。")
                        else:
                            banner_msg = "NO HAND DETECTED!"
                            banner_until = now + 2.0
                    else:
                        if tracker.capture_calibration_fist():
                            cal_stage = 0
                            banner_msg = "2/2 CALIBRATION SAVED!"
                            banner_until = now + 3.0
                            print(f"校準 2/2 完成！已存檔至 {tracker.calibration_path}")
                        else:
                            banner_msg = "NO HAND DETECTED!"
                            banner_until = now + 2.0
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
