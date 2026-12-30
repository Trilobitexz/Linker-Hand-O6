"""Linker Hand O6 硬體驅動封裝（底層）。

這一層是整個專案唯一直接呼叫官方 `linkerbot_hand` SDK 的地方。
未來若要逆向工程並改用自訂 CAN 封包驅動，只需要修改或替換這個檔案，
上層的 controller 與 scripts 都不用改動。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Sequence

from config.hand_config import CONNECTION_CONFIG, JOINT_COUNT


@dataclass
class O6State:
    """從機械手讀回的狀態快照（不支援的欄位會是 None）。"""

    angles: list[int]
    torques: list[int] | None = None
    speeds: list[int] | None = None
    temperatures: list[int] | None = None
    faults: Any = None


class O6Driver:
    """封裝 Linker Hand O6 的連線、狀態讀取與角度下發。"""

    def __init__(self, timeout_sec: float = CONNECTION_CONFIG.timeout_sec) -> None:
        self.timeout_sec = timeout_sec
        self._hand: Any = None

    def connect(self) -> None:
        """自動偵測並開啟單隻 Linker Hand（透過 CAN / USB-to-CAN）。"""
        from linkerbot_hand import discover_hands

        self._hand = discover_hands().require_one().create_hand_device()
        self._hand.open()

    def disconnect(self) -> None:
        """安全關閉連線。"""
        if self._hand is not None:
            self._hand.close()
            self._hand = None

    def __enter__(self) -> "O6Driver":
        self.connect()
        return self

    def __exit__(self, exc_type: Any, exc_val: Any, exc_tb: Any) -> None:
        self.disconnect()

    def _require_connected(self) -> Any:
        if self._hand is None:
            raise RuntimeError("尚未連線至機械手，請先呼叫 connect() 或使用 with 語法。")
        return self._hand

    def get_device_info(self) -> dict[str, Any]:
        """讀取硬體、韌體與機構版本資訊。"""
        hand = self._require_connected()
        info = hand.get_device_info(timeout=self.timeout_sec)
        return {
            "reported_side": getattr(info, "reported_side", None),
            "pcb_version": getattr(info, "pcb_version", None),
            "firmware_version": getattr(info, "firmware_version", None),
            "mechanical_version": getattr(info, "mechanical_version", None),
        }

    def get_angles(self) -> list[int]:
        """讀取 6 個關節目前角度（raw 數值）。"""
        hand = self._require_connected()
        return list(hand.get_angles(timeout=self.timeout_sec).raw)

    def _read_optional(self, fn: Any) -> Any:
        """讀取選配遙測欄位；若硬體型號不支援則回傳 None。"""
        from linkerbot_hand.api.errors import UnsupportedOperationError

        try:
            return fn()
        except UnsupportedOperationError:
            return None

    def read_state(self) -> O6State:
        """一次讀取完整遙測狀態（角度、力矩、速度、溫度、錯誤碼）。"""
        hand = self._require_connected()
        return O6State(
            angles=list(hand.get_angles(timeout=self.timeout_sec).raw),
            torques=self._read_optional(
                lambda: list(hand.get_torques(timeout=self.timeout_sec).raw)
            ),
            speeds=self._read_optional(
                lambda: list(hand.get_speeds(timeout=self.timeout_sec).raw)
            ),
            temperatures=self._read_optional(
                lambda: list(hand.get_temperatures(timeout=self.timeout_sec).raw)
            ),
            faults=self._read_optional(
                lambda: hand.get_faults(timeout=self.timeout_sec).fault_statuses
            ),
        )

    def set_angles(self, angles: Sequence[int]) -> None:
        """下發 6 個關節目標角度。"""
        if len(angles) != JOINT_COUNT:
            raise ValueError(f"O6 需要 {JOINT_COUNT} 個關節角度，但收到 {len(angles)} 個。")
        hand = self._require_connected()
        hand.set_angles(list(angles))

    def set_speeds(self, speeds: Sequence[int]) -> None:
        """設定 6 個關節速度參數 (0~255；0 通常為原廠預設最大速度)。"""
        if len(speeds) != JOINT_COUNT:
            raise ValueError(f"O6 需要 {JOINT_COUNT} 個速度數值，但收到 {len(speeds)} 個。")
        hand = self._require_connected()
        hand.set_speeds(list(speeds))

    def set_accelerations(self, accelerations: Sequence[int]) -> None:
        """設定 6 個關節加速度參數 (0~255；0 通常為原廠預設值)。"""
        if len(accelerations) != JOINT_COUNT:
            raise ValueError(f"O6 需要 {JOINT_COUNT} 個加速度數值，但收到 {len(accelerations)} 個。")
        hand = self._require_connected()
        hand.set_accelerations(list(accelerations))

    def get_tactile(self) -> dict[str, list[int]]:
        """讀取五指指尖的 10x4（每指 40 點）法向力 (fn) 觸覺陣列。"""
        hand = self._require_connected()
        finger_names = ("thumb", "index", "middle", "ring", "pinky")
        raw = hand.get_force("fn", timeout=self.timeout_sec).fn.raw
        return {name: list(points) for name, points in zip(finger_names, raw)}
