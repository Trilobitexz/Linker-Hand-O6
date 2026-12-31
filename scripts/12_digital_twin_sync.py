"""步驟 12：虛實同步數位雙生（Real Linker Hand O6 <-> MuJoCo 3D 虛擬手即時連動）。

支援三種同步模式：
    1. --mode sim2real (預設)：拉動 MuJoCo 右側 Control 滑桿 -> 實體 O6 同步跟著動！
    2. --mode real2sim        ：即時讀取實體 O6 關節回傳角度 -> MuJoCo 3D 畫面即時鏡像！
    3. --mode vision          ：開啟鏡頭手勢追蹤 -> 實體 O6 與 MuJoCo 虛擬 O6「同時一起動」！

執行方式（在專案根目錄）：
    python scripts/12_digital_twin_sync.py                  # 預設 sim2real（拉 MuJoCo 滑桿帶動實機）
    python scripts/12_digital_twin_sync.py --mode real2sim  # 實機角度即時鏡像到 MuJoCo
    python scripts/12_digital_twin_sync.py --mode vision    # 鏡頭手勢同時驅動「實機 + MuJoCo」

快捷鍵（支援中文注音輸入法直接按鍵）：
    1 / 2 / 3 : 即時切換預設手勢（1=張開, 2=握拳, 3=捏取；在 sim2real/real2sim 皆可用）
    H         : 實機與虛擬手同時歸零張開
    R         : 重置 MuJoCo 場景中的球體
    Q / ESC   : 安全結束並讓實機張開歸位
"""

from __future__ import annotations

import argparse
import ctypes
import sys
import time
from pathlib import Path

import mujoco.viewer

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from config.hand_config import PRESET_GESTURES
from linker_o6.control import O6Controller
from linker_o6.driver import O6Driver
from linker_o6.sim import O6MuJoCoEnv


class WindowsKeyPoller:
    """直接讀取 Windows 實體按鍵，不受中文輸入法或視窗焦點影響。"""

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


def main() -> None:
    parser = argparse.ArgumentParser(description="Linker Hand O6 <-> MuJoCo 虛實同步數位雙生")
    parser.add_argument(
        "--mode",
        choices=("sim2real", "real2sim", "vision"),
        default="sim2real",
        help="同步模式：sim2real（拉 MuJoCo 滑桿控實機）、real2sim（實機鏡像到 MuJoCo）、vision（鏡頭同時控實機與 MuJoCo）",
    )
    parser.add_argument("--camera", type=int, default=0, help="vision 模式的攝影機編號（預設 0）")
    parser.add_argument("--rate", type=float, default=30.0, help="CAN 同步頻率 Hz（預設 30）")
    args = parser.parse_args()

    print(f"正在啟動虛實同步數位雙生（模式：{args.mode}）...")
    env = O6MuJoCoEnv(movable_wrist=False)

    cap = None
    tracker = None
    cv2_mod = None
    if args.mode == "vision":
        import cv2
        from linker_o6.vision import HandTracker

        cv2_mod = cv2
        cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap = cv2.VideoCapture(args.camera)
        if not cap.isOpened():
            raise RuntimeError(f"無法開啟攝影機 {args.camera}。")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        tracker = HandTracker(lead_sec=0.065)

    key_poller = WindowsKeyPoller(
        {
            "1": 0x31,
            "2": 0x32,
            "3": 0x33,
            "H": 0x48,
            "R": 0x52,
            "Q": 0x51,
            "ESC": 0x1B,
        }
    )

    min_sync_dt = 1.0 / max(1.0, args.rate)
    last_sync_t = 0.0
    last_sent_angles: list[int] | None = None

    with O6Driver() as driver:
        controller = O6Controller(driver, enable_collision_guard=True)
        # 啟動時先讀取實機目前角度並同步到 MuJoCo，避免一開始突然跳動
        init_angles = driver.get_angles()
        env.set_o6_angles(init_angles)
        env.step(10)

        print("實機 O6 與 MuJoCo 已連線同步！")
        if args.mode == "sim2real":
            print("提示：展開 MuJoCo 右側 'Control' 面板拉動 6 條滑桿，桌上的實體 O6 會同步跟著動！")
        elif args.mode == "real2sim":
            print("提示：MuJoCo 正在即時鏡像實體 O6 角度；可按 1(張開)/2(握拳)/3(捏取) 讓虛實同步動作！")
        else:
            print("提示：將手舉在鏡頭前，實體 O6 與 MuJoCo 虛擬 O6 會同時跟著你的手動！")
        print("快捷鍵：1=張開, 2=握拳, 3=捏取, H=歸零, R=重置球體, Q/ESC=安全結束。")

        try:
            with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
                viewer.cam.lookat[:] = (0.03, 0.0, 0.09)
                viewer.cam.distance = 0.36
                viewer.cam.azimuth = 135.0
                viewer.cam.elevation = -18.0

                while viewer.is_running():
                    now = time.perf_counter()
                    pressed = key_poller.poll_pressed()

                    if "Q" in pressed or "ESC" in pressed:
                        break
                    if "R" in pressed:
                        env.reset_object()
                    if "H" in pressed or "1" in pressed:
                        sent = controller.perform_gesture("open")
                        env.set_o6_angles(sent)
                        last_sent_angles = list(sent)
                    elif "2" in pressed:
                        sent = controller.perform_gesture("fist")
                        env.set_o6_angles(sent)
                        last_sent_angles = list(sent)
                    elif "3" in pressed:
                        sent = controller.perform_gesture("pinch")
                        env.set_o6_angles(sent)
                        last_sent_angles = list(sent)

                    if args.mode == "sim2real":
                        if (now - last_sync_t) >= min_sync_dt:
                            sim_angles = env.get_o6_angles_from_ctrl()
                            if sim_angles != last_sent_angles:
                                controller.move_all(sim_angles)
                                last_sent_angles = list(sim_angles)
                            last_sync_t = now

                    elif args.mode == "real2sim":
                        if (now - last_sync_t) >= min_sync_dt:
                            real_angles = driver.get_angles()
                            env.set_o6_angles(real_angles)
                            last_sync_t = now

                    elif args.mode == "vision" and cap is not None and tracker is not None and cv2_mod is not None:
                        ok, frame = cap.read()
                        if not ok:
                            break
                        frame = cv2_mod.flip(frame, 1)
                        result = tracker.process_bgr(frame)
                        if result.detected and result.angles is not None:
                            if (now - last_sync_t) >= min_sync_dt and result.angles != last_sent_angles:
                                sent = controller.move_all(result.angles)
                                env.set_o6_angles(sent)
                                last_sent_angles = list(sent)
                                last_sync_t = now
                        vis = tracker.draw_overlay(
                            frame,
                            result,
                            sync_enabled=True,
                            dry_run=False,
                            fps=args.rate,
                            lead_ms=65.0,
                        )
                        cv2_mod.imshow("Digital Twin: Vision -> Real O6 + MuJoCo", vis)
                        cv2_mod.waitKey(1)

                    env.step(substeps=6)
                    viewer.sync()
                    time.sleep(0.005)
        finally:
            if cap is not None:
                cap.release()
            if cv2_mod is not None:
                cv2_mod.destroyAllWindows()
            if tracker is not None:
                tracker.close()
            controller.home()
            print("虛實同步已安全結束，實機已張開歸位。")


if __name__ == "__main__":
    main()
