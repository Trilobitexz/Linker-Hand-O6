"""Linker Hand O6 統一設定檔（設定層）。

所有硬體連線參數、關節安全上下限與預設手勢都集中在這裡，
方便日後調整與維護，不需要到處修改控制程式碼。
"""

from __future__ import annotations

from dataclasses import dataclass


# Linker Hand O6 共有 6 個主動自由度（DOF）
JOINT_COUNT: int = 6

# 預設關節名稱（實際順序可在階段一執行 02_test_single_finger.py 後確認並微調）
JOINT_NAMES: tuple[str, ...] = (
    "thumb_flex",     # 0: 大拇指彎曲
    "thumb_yaw",      # 1: 大拇指側擺/對掌
    "index_flex",     # 2: 食指彎曲
    "middle_flex",    # 3: 中指彎曲
    "ring_flex",      # 4: 無名指彎曲
    "pinky_flex",     # 5: 小指彎曲
)


@dataclass(frozen=True)
class SafetyLimits:
    """關節角度安全範圍（原廠 raw 數值通常為 0~255）。"""

    min_angle: int = 0
    max_angle: int = 255


@dataclass(frozen=True)
class ConnectionConfig:
    """通訊連線參數。"""

    timeout_sec: float = 2.0
    step_delay_sec: float = 1.0


@dataclass(frozen=True)
class TactileConfig:
    """觸覺感測與自適應輕抓參數。"""

    rows: int = 10
    cols: int = 4
    contact_threshold: int = 25   # 單點法向力超過此值即判定接觸
    max_display_value: int = 220  # 熱力圖滿色階上限
    gentle_step: int = 4          # 輕抓每次逼近步進（越小越柔和）
    gentle_interval_sec: float = 0.05
    slip_cop_threshold: float = 0.75   # 壓力重心位移超過 0.75 格即判定滑動
    slip_drop_ratio: float = 0.25      # 總壓力驟降超過 25% 即判定滑動
    slip_tighten_step: int = 6         # 偵測滑動時自動補力角度步進


@dataclass(frozen=True)
class CollisionGuardConfig:
    """大拇指 × 食指幾何防干涉保護參數。"""

    enabled: bool = True
    index_bend_trigger: int = 115     # 食指彎曲小於此值時啟動防撞檢查
    thumb_flex_trigger: int = 115     # 大拇指同時彎曲小於此值時啟動
    safe_thumb_yaw_min: int = 125     # 干涉風險區內，限制大拇指對掌至少維持在此角度以上
    stall_error_threshold: int = 25   # 目標與實測角度誤差超過此值視為受阻/碰撞


# 預設手勢角度表（raw 0~255；255 通常為完全張開，0 為完全彎曲，實際方向請以實機測試為準）
PRESET_GESTURES: dict[str, tuple[int, ...]] = {
    "open": (255, 255, 255, 255, 255, 255),     # 五指張開（布 / 安全歸零姿態）
    "half": (150, 150, 150, 150, 150, 150),     # 半握
    "fist": (50, 120, 30, 30, 30, 30),          # 握拳（石頭，保留餘裕避免過載）
    "pinch": (120, 100, 100, 255, 255, 255),    # 拇指與食指捏取
    "scissors": (60, 120, 255, 255, 30, 30),    # 剪刀（食指、中指張開）
    "rock": (50, 120, 30, 30, 30, 30),          # 石頭
    "paper": (255, 255, 255, 255, 255, 255),    # 布
}

SAFETY_LIMITS = SafetyLimits()
CONNECTION_CONFIG = ConnectionConfig()
TACTILE_CONFIG = TactileConfig()
COLLISION_GUARD_CONFIG = CollisionGuardConfig()
