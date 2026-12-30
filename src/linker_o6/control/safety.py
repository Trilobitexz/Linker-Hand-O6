"""中層安全保護模組：大拇指 × 食指防干涉檢查與堵轉／碰撞偵測。

透過軟體層的幾何禁止區檢查，在指令送到 O6 硬體之前攔截容易導致
大拇指與食指互相硬撞的角度組合，並提供位置誤差受阻偵測。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

from config.hand_config import COLLISION_GUARD_CONFIG, JOINT_COUNT, JOINT_NAMES, SAFETY_LIMITS


@dataclass(frozen=True)
class GuardResult:
    """防干涉檢查結果。"""

    angles: list[int]
    intervened: bool
    reason: str = ""


class ThumbIndexCollisionGuard:
    """大拇指 (0: thumb_flex, 1: thumb_yaw) 與食指 (2: index_flex) 防干涉保護器。"""

    def __init__(self, enabled: bool = COLLISION_GUARD_CONFIG.enabled) -> None:
        self.enabled = enabled

    def filter_angles(self, angles: Sequence[int]) -> GuardResult:
        """檢查並修正可能造成大拇指與食指干涉的目標角度。"""
        if len(angles) != JOINT_COUNT:
            raise ValueError(f"需要 {JOINT_COUNT} 個關節角度，收到 {len(angles)} 個。")

        safe = [
            max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, int(a)))
            for a in angles
        ]
        if not self.enabled:
            return GuardResult(angles=safe, intervened=False)

        thumb_flex, thumb_yaw, index_flex = safe[0], safe[1], safe[2]

        # 當食指與大拇指同時大幅彎曲進入掌心，且大拇指對掌收得太裡面時，
        # 容易在掌心內側發生硬碰，將 thumb_yaw 保護在安全角度以上
        if (
            index_flex < COLLISION_GUARD_CONFIG.index_bend_trigger
            and thumb_flex < COLLISION_GUARD_CONFIG.thumb_flex_trigger
            and thumb_yaw < COLLISION_GUARD_CONFIG.safe_thumb_yaw_min
        ):
            safe[1] = COLLISION_GUARD_CONFIG.safe_thumb_yaw_min
            return GuardResult(
                angles=safe,
                intervened=True,
                reason=(
                    f"防干涉啟動：index({index_flex}) 與 thumb_flex({thumb_flex}) 同時深彎，"
                    f"將 thumb_yaw 由 {thumb_yaw} 保護限制為 {safe[1]}"
                ),
            )

        return GuardResult(angles=safe, intervened=False)

    @staticmethod
    def detect_stalled_joints(
        target_angles: Sequence[int],
        actual_angles: Sequence[int],
        threshold: int = COLLISION_GUARD_CONFIG.stall_error_threshold,
    ) -> list[tuple[int, str, int]]:
        """比對目標與實測角度，回傳疑似受阻／碰撞的關節清單 (index, name, error)。"""
        stalled: list[tuple[int, str, int]] = []
        for idx, (t, a) in enumerate(zip(target_angles, actual_angles)):
            err = int(a) - int(t)
            if abs(err) >= threshold:
                stalled.append((idx, JOINT_NAMES[idx], err))
        return stalled
