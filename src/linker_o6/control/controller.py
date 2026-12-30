"""Linker Hand O6 控制邏輯層（中層）。

負責在指令送到硬體之前做安全檢查（夾限在安全範圍內），
並提供好懂的高階動作方法：歸零、單指移動、預設手勢。
"""

from __future__ import annotations

import math
import time
from typing import Any, Sequence

from config.hand_config import JOINT_COUNT, PRESET_GESTURES, SAFETY_LIMITS, TACTILE_CONFIG
from linker_o6.driver import O6Driver
from linker_o6.control.safety import ThumbIndexCollisionGuard


# 各彎曲關節對應的指尖觸覺感測器名稱
JOINT_TO_FINGER: dict[int, str] = {
    0: "thumb",
    2: "index",
    3: "middle",
    4: "ring",
    5: "pinky",
}


def compute_tactile_cop(points: Sequence[int], rows: int = TACTILE_CONFIG.rows, cols: int = TACTILE_CONFIG.cols) -> tuple[float | None, int]:
    """計算單指 10x4 觸覺陣列的縱向壓力重心 (row_cop: 0.0~9.0) 與總壓力。"""
    total = sum(points)
    if total <= 0:
        return None, 0
    weighted_row = 0.0
    for idx, val in enumerate(points):
        if val > 0:
            row = idx // cols
            weighted_row += row * val
    return weighted_row / total, total


class O6Controller:
    """高階手部控制器，建立在 O6Driver 之上，內建大拇指×食指防干涉保護。"""

    def __init__(self, driver: O6Driver, enable_collision_guard: bool = True) -> None:
        self.driver = driver
        self.collision_guard = ThumbIndexCollisionGuard(enabled=enable_collision_guard)
        self.last_guard_reason: str = ""

    @staticmethod
    def _clamp(value: int) -> int:
        """確保角度落在安全上下限內。"""
        return max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, int(value)))

    def move_all(self, angles: Sequence[int]) -> list[int]:
        """安全移動全部 6 個關節（自動經過大拇指×食指防干涉過濾），回傳實際下發的角度。"""
        if len(angles) != JOINT_COUNT:
            raise ValueError(f"需要 {JOINT_COUNT} 個關節角度，但收到 {len(angles)} 個。")
        guard_res = self.collision_guard.filter_angles(angles)
        self.last_guard_reason = guard_res.reason if guard_res.intervened else ""
        self.driver.set_angles(guard_res.angles)
        return guard_res.angles

    def move_single_joint(self, joint_index: int, target_angle: int) -> list[int]:
        """只移動單一關節，其餘關節維持目前角度。"""
        if not 0 <= joint_index < JOINT_COUNT:
            raise ValueError(f"joint_index 必須在 0~{JOINT_COUNT - 1} 之間。")
        current = self.driver.get_angles()
        current[joint_index] = self._clamp(target_angle)
        return self.move_all(current)

    def perform_gesture(self, gesture_name: str) -> list[int]:
        """執行 config/hand_config.py 中定義的預設手勢。"""
        if gesture_name not in PRESET_GESTURES:
            available = ", ".join(PRESET_GESTURES.keys())
            raise ValueError(f"未知手勢 '{gesture_name}'，可用手勢：{available}")
        return self.move_all(PRESET_GESTURES[gesture_name])

    def home(self) -> list[int]:
        """回到安全歸零姿態（五指張開）。"""
        return self.perform_gesture("open")

    def move_smooth(
        self,
        target_angles: Sequence[int],
        duration_sec: float = 1.0,
        rate_hz: float = 30.0,
        start_angles: Sequence[int] | None = None,
    ) -> list[int]:
        """使用餘弦緩入緩出（ease-in-out）平滑移動到目標角度。

        Args:
            target_angles: 6 個關節的目標角度 (0~255)。
            duration_sec: 總移動時間（秒），越長越慢越平順。
            rate_hz: 插值更新頻率（Hz）。
            start_angles: 起始角度；若省略則自動從機械手讀取目前角度。
        """
        if len(target_angles) != JOINT_COUNT:
            raise ValueError(f"需要 {JOINT_COUNT} 個關節角度，但收到 {len(target_angles)} 個。")

        target = [self._clamp(a) for a in target_angles]
        start = (
            [self._clamp(a) for a in start_angles]
            if start_angles is not None
            else self.driver.get_angles()
        )

        if duration_sec <= 0:
            return self.move_all(target)

        steps = max(1, int(duration_sec * rate_hz))
        dt = duration_sec / steps
        for step in range(1, steps + 1):
            t = step / steps
            # Cosine ease-in-out: 起步與煞車都柔和，避免急衝
            alpha = 0.5 * (1.0 - math.cos(math.pi * t))
            interp = [round(s + (e - s) * alpha) for s, e in zip(start, target)]
            self.move_all(interp)
            time.sleep(dt)

        return target

    def perform_gesture_smooth(
        self,
        gesture_name: str,
        duration_sec: float = 0.8,
        rate_hz: float = 30.0,
    ) -> list[int]:
        """以平滑軌跡執行預設手勢。"""
        if gesture_name not in PRESET_GESTURES:
            available = ", ".join(PRESET_GESTURES.keys())
            raise ValueError(f"未知手勢 '{gesture_name}'，可用手勢：{available}")
        return self.move_smooth(
            PRESET_GESTURES[gesture_name],
            duration_sec=duration_sec,
            rate_hz=rate_hz,
        )

    def gentle_grasp(
        self,
        contact_threshold: int = TACTILE_CONFIG.contact_threshold,
        step: int = TACTILE_CONFIG.gentle_step,
        interval_sec: float = TACTILE_CONFIG.gentle_interval_sec,
        min_angle: int = 40,
        thumb_yaw_angle: int = 120,
        active_joints: Sequence[int] = (0, 2, 3, 4, 5),
        on_tick: Any = None,
    ) -> dict[str, Any]:
        """觸覺自適應輕抓：各指緩慢閉合，一旦指尖觸覺超過門檻即單獨停止加壓。

        Returns:
            包含 final_angles、locked_joints、peak_forces 的字典。
        """
        # 先將大拇指對掌移到預備對握位置，避免橫向掃撞食指
        angles = self.driver.get_angles()
        angles[1] = self._clamp(thumb_yaw_angle)
        self.move_smooth(angles, duration_sec=0.5)

        target_angles = self.driver.get_angles()
        locked: set[int] = set()
        peak_forces: dict[str, int] = {f: 0 for f in JOINT_TO_FINGER.values()}

        while len(locked) < len(active_joints):
            tactile = self.driver.get_tactile()
            for j in active_joints:
                if j in locked:
                    continue
                finger = JOINT_TO_FINGER.get(j)
                force_max = max(tactile[finger]) if finger and finger in tactile else 0
                if finger:
                    peak_forces[finger] = max(peak_forces[finger], force_max)

                if force_max >= contact_threshold:
                    # 偵測到接觸！鎖定在目前實測角度，不再繼續加壓
                    actual_now = self.driver.get_angles()
                    target_angles[j] = self._clamp(actual_now[j])
                    locked.add(j)
                elif target_angles[j] <= min_angle:
                    target_angles[j] = self._clamp(min_angle)
                    locked.add(j)
                else:
                    target_angles[j] = self._clamp(target_angles[j] - step)

            self.move_all(target_angles)
            if on_tick is not None:
                on_tick(target_angles, tactile, locked)
            time.sleep(interval_sec)

        return {
            "final_angles": target_angles,
            "locked_joints": sorted(locked),
            "peak_forces": peak_forces,
        }

    def hold_with_anti_slip(
        self,
        initial_angles: Sequence[int],
        hold_sec: float = 8.0,
        poll_sec: float = 0.08,
        min_angle: int = 25,
        cop_threshold: float = TACTILE_CONFIG.slip_cop_threshold,
        drop_ratio: float = TACTILE_CONFIG.slip_drop_ratio,
        tighten_step: int = TACTILE_CONFIG.slip_tighten_step,
        on_slip: Any = None,
    ) -> dict[str, Any]:
        """抓取握持期間的觸覺防滑控制：追蹤 10x4 壓力重心與總壓力，偵測滑動自動補力。"""
        angles = [self._clamp(a) for a in initial_angles]
        baseline_tactile = self.driver.get_tactile()
        base_cop: dict[int, float] = {}
        base_sum: dict[int, int] = {}

        for j, finger in JOINT_TO_FINGER.items():
            pts = baseline_tactile.get(finger, [])
            cop, total = compute_tactile_cop(pts)
            if cop is not None and total >= TACTILE_CONFIG.contact_threshold:
                base_cop[j] = cop
                base_sum[j] = total

        slip_events = 0
        t0 = time.perf_counter()
        while (time.perf_counter() - t0) < hold_sec:
            tactile = self.driver.get_tactile()
            tightened: list[str] = []

            for j, finger in JOINT_TO_FINGER.items():
                if j not in base_cop:
                    continue
                pts = tactile.get(finger, [])
                cop, total = compute_tactile_cop(pts)
                if cop is None or total == 0:
                    continue

                cop_shift = abs(cop - base_cop[j])
                force_drop = (base_sum[j] - total) / max(1, base_sum[j])

                if (cop_shift >= cop_threshold or force_drop >= drop_ratio) and angles[j] > min_angle:
                    angles[j] = self._clamp(angles[j] - tighten_step)
                    base_cop[j] = cop
                    base_sum[j] = max(total, TACTILE_CONFIG.contact_threshold)
                    tightened.append(f"{finger}(shift={cop_shift:.2f},drop={force_drop*100:.0f}%)")
                    slip_events += 1

            if tightened:
                self.move_all(angles)
                if on_slip is not None:
                    on_slip(angles, tightened)

            time.sleep(poll_sec)

        return {
            "final_angles": angles,
            "slip_events": slip_events,
            "monitored_joints": sorted(base_cop.keys()),
        }
