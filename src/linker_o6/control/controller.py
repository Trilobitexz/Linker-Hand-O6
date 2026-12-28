"""Linker Hand O6 控制邏輯層（中層）。

負責在指令送到硬體之前做安全檢查（夾限在安全範圍內），
並提供好懂的高階動作方法：歸零、單指移動、預設手勢。
"""

from __future__ import annotations

from typing import Sequence

from config.hand_config import JOINT_COUNT, PRESET_GESTURES, SAFETY_LIMITS
from linker_o6.driver import O6Driver


class O6Controller:
    """高階手部控制器，建立在 O6Driver 之上。"""

    def __init__(self, driver: O6Driver) -> None:
        self.driver = driver

    @staticmethod
    def _clamp(value: int) -> int:
        """確保角度落在安全上下限內。"""
        return max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, int(value)))

    def move_all(self, angles: Sequence[int]) -> list[int]:
        """安全移動全部 6 個關節，並回傳實際下發的角度。"""
        if len(angles) != JOINT_COUNT:
            raise ValueError(f"需要 {JOINT_COUNT} 個關節角度，但收到 {len(angles)} 個。")
        safe_angles = [self._clamp(a) for a in angles]
        self.driver.set_angles(safe_angles)
        return safe_angles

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
