"""階段二實驗 03：O6 本體延遲來源拆解實驗（韌體速度/加速度極限 + 機械背隙分離）。

包含兩項實驗（預設針對食指 joint 2 進行，避免與其他手指干涉）：
    實驗 A：比較 (speed=0, accel=0)、(speed=255, accel=255)、(speed=120, accel=120)
            下的反應延遲與均速，驗證原廠是否有限速或軟啟動。
    實驗 B：連續做「同向步進」vs「反向折返」各 3 輪，計算兩者反應延遲差，
            量化機械傳動背隙（Backlash）所佔的時間（ms）。

執行方式（在專案根目錄）：
    python experiments/03_latency_breakdown.py
    python experiments/03_latency_breakdown.py --joint 2 --trials 3
"""

from __future__ import annotations

import argparse
import statistics
import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from config.hand_config import JOINT_COUNT, JOINT_NAMES
from linker_o6.control import O6Controller
from linker_o6.driver import O6Driver
from linker_o6.utils import CSVExperimentLogger, make_experiment_csv_path


def measure_step(
    driver: O6Driver,
    controller: O6Controller,
    joint: int,
    target: int,
    window_sec: float = 1.2,
    poll_sec: float = 0.005,
) -> tuple[float | None, float | None, float | None]:
    """量測單次步進的 (反應延遲 ms, 90%到達時間 ms, 均速 u/s)。"""
    start = driver.get_angles()[joint]
    delta = target - start
    t0 = time.perf_counter()
    controller.move_single_joint(joint, target)

    latency_ms: float | None = None
    rise_90_ms: float | None = None
    thresh_90 = abs(delta) * 0.9

    while True:
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        actual = driver.get_angles()[joint]
        moved = abs(actual - start)
        if latency_ms is None and moved >= 3:
            latency_ms = elapsed_ms
        if rise_90_ms is None and thresh_90 > 0 and moved >= thresh_90:
            rise_90_ms = elapsed_ms
            break
        if elapsed_ms >= window_sec * 1000.0:
            break
        time.sleep(poll_sec)

    speed_ups: float | None = None
    if latency_ms is not None and rise_90_ms is not None and rise_90_ms > latency_ms:
        speed_ups = (abs(delta) * 0.9) / ((rise_90_ms - latency_ms) / 1000.0)
    return latency_ms, rise_90_ms, speed_ups


def main() -> None:
    parser = argparse.ArgumentParser(description="O6 延遲來源拆解實驗（韌體參數 + 背隙）")
    parser.add_argument("--joint", type=int, default=2, choices=range(JOINT_COUNT), help="測試關節（預設 2 食指）")
    parser.add_argument("--trials", type=int, default=3, help="每組重複次數（預設 3）")
    args = parser.parse_args()

    joint = args.joint
    csv_path = make_experiment_csv_path("latency_breakdown")
    fieldnames = ["experiment", "condition", "trial", "start", "target", "latency_ms", "rise_90_ms", "speed_ups"]

    print(f"開始針對 [{joint}] {JOINT_NAMES[joint]} 執行延遲來源拆解實驗...")

    with O6Driver() as driver, CSVExperimentLogger(csv_path, fieldnames) as logger:
        controller = O6Controller(driver)
        controller.home()
        time.sleep(0.7)

        # === 實驗 A：韌體速度 (0x05) 參數極限測試 ===
        print("\n=== 實驗 A：韌體速度 (0x05) 參數極限測試 ===")
        configs = [
            ("speed_255_max", 255),
            ("speed_180_high", 180),
            ("speed_120_mid", 120),
        ]
        exp_a_summary: list[tuple[str, float, float]] = []

        for label, spd in configs:
            try:
                driver.set_speeds([spd] * JOINT_COUNT)
            except Exception as exc:
                print(f"  [略過 {label}] 設定失敗：{exc}")
                continue
            time.sleep(0.15)

            lats: list[float] = []
            spds: list[float] = []
            for tr in range(1, args.trials + 1):
                controller.move_single_joint(joint, 250)
                time.sleep(0.9)
                lat, r90, avg_spd = measure_step(driver, controller, joint, 100)
                logger.write_row(
                    {
                        "experiment": "exp_A_firmware",
                        "condition": label,
                        "trial": tr,
                        "start": 250,
                        "target": 100,
                        "latency_ms": f"{lat:.2f}" if lat is not None else "",
                        "rise_90_ms": f"{r90:.2f}" if r90 is not None else "",
                        "speed_ups": f"{avg_spd:.2f}" if avg_spd is not None else "",
                    }
                )
                if lat is not None:
                    lats.append(lat)
                if avg_spd is not None:
                    spds.append(avg_spd)

            mean_lat = statistics.mean(lats) if lats else float("nan")
            mean_spd = statistics.mean(spds) if spds else float("nan")
            exp_a_summary.append((label, mean_lat, mean_spd))
            print(f"  {label:<14} | 平均延遲: {mean_lat:5.1f} ms | 平均速度: {mean_spd:6.1f} u/s")

        # 恢復最大速度 255 再做背隙測試
        driver.set_speeds([255] * JOINT_COUNT)
        time.sleep(0.15)

        # === 實驗 B：同向步進 vs 反向折返（背隙分離測試）===
        print("\n=== 實驗 B：同向步進 vs 反向折返（機械背隙延遲量化）===")
        same_lats: list[float] = []
        rev_lats: list[float] = []

        for tr in range(1, args.trials + 1):
            # 預備：從 250 往 180 閉合（建立閉合方向預載）
            controller.move_single_joint(joint, 250)
            time.sleep(0.7)
            controller.move_single_joint(joint, 180)
            time.sleep(0.5)

            # 同向繼續閉合：180 -> 100
            lat_same, r90_same, spd_same = measure_step(driver, controller, joint, 100)
            logger.write_row(
                {
                    "experiment": "exp_B_backlash",
                    "condition": "same_direction_close",
                    "trial": tr,
                    "start": 180,
                    "target": 100,
                    "latency_ms": f"{lat_same:.2f}" if lat_same is not None else "",
                    "rise_90_ms": f"{r90_same:.2f}" if r90_same is not None else "",
                    "speed_ups": f"{spd_same:.2f}" if spd_same is not None else "",
                }
            )
            if lat_same is not None:
                same_lats.append(lat_same)
            time.sleep(0.4)

            # 反向折返張開：100 -> 180（吃背隙）
            lat_rev, r90_rev, spd_rev = measure_step(driver, controller, joint, 180)
            logger.write_row(
                {
                    "experiment": "exp_B_backlash",
                    "condition": "reverse_direction_open",
                    "trial": tr,
                    "start": 100,
                    "target": 180,
                    "latency_ms": f"{lat_rev:.2f}" if lat_rev is not None else "",
                    "rise_90_ms": f"{r90_rev:.2f}" if r90_rev is not None else "",
                    "speed_ups": f"{spd_rev:.2f}" if spd_rev is not None else "",
                }
            )
            if lat_rev is not None:
                rev_lats.append(lat_rev)
            time.sleep(0.4)

        controller.home()

    mean_same = statistics.mean(same_lats) if same_lats else float("nan")
    mean_rev = statistics.mean(rev_lats) if rev_lats else float("nan")
    backlash_ms = mean_rev - mean_same

    print(f"  同向步進平均延遲 (無背隙) : {mean_same:5.1f} ms")
    print(f"  反向折返平均延遲 (含背隙) : {mean_rev:5.1f} ms")
    print(f"  -> 推估機械背隙延遲差     : {backlash_ms:+5.1f} ms")
    print(f"\n完整實驗數據已存檔：{csv_path}")


if __name__ == "__main__":
    main()
