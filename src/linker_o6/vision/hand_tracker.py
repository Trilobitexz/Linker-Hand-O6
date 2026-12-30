"""視覺感知層：使用 MediaPipe HandLandmarker 偵測人手 21 關鍵點並映射至 Linker Hand O6 6 軸角度。

映射規則（與手離鏡頭遠近無關，採用三維向量夾角）：
    [0] thumb_flex  : 大拇指彎曲（2-3-4 關節角與拇指尖到小指掌骨距離）
    [1] thumb_yaw   : 大拇指對掌／張開角度（0-2 與 0-5 夾角）
    [2] index_flex  : 食指彎曲（5-6-8 與 0-5-6 夾角）
    [3] middle_flex : 中指彎曲（9-10-12 與 0-9-10 夾角）
    [4] ring_flex   : 無名指彎曲（13-14-16 與 0-13-14 夾角）
    [5] pinky_flex  : 小指彎曲（17-18-20 與 0-17-18 夾角）
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision

from config.hand_config import JOINT_NAMES, SAFETY_LIMITS

# MediaPipe 21 個手部關鍵點的骨架連線定義
HAND_CONNECTIONS: tuple[tuple[int, int], ...] = (
    (0, 1), (1, 2), (2, 3), (3, 4),        # 大拇指
    (0, 5), (5, 6), (6, 7), (7, 8),        # 食指
    (5, 9), (9, 10), (10, 11), (11, 12),   # 中指
    (9, 13), (13, 14), (14, 15), (15, 16), # 無名指
    (13, 17), (0, 17), (17, 18), (18, 19), (19, 20),  # 小指與掌骨
)

DEFAULT_MODEL_PATH = (
    Path(__file__).resolve().parents[3] / "assets" / "models" / "hand_landmarker.task"
)


@dataclass
class HandTrackingResult:
    """單幀手部追蹤與角度換算結果。"""

    detected: bool
    angles: list[int] | None
    landmarks: list[Any] | None
    handedness: str | None


def _angle_deg(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    """計算夾角 ∠ABC（度數 0~180）。"""
    ba = a - b
    bc = c - b
    norm_prod = float(np.linalg.norm(ba) * np.linalg.norm(bc))
    if norm_prod < 1e-6:
        return 180.0
    cos_val = float(np.clip(np.dot(ba, bc) / norm_prod, -1.0, 1.0))
    return math.degrees(math.acos(cos_val))


def _map_range(val: float, in_min: float, in_max: float, out_min: float = 0.0, out_max: float = 255.0) -> int:
    """線性映射到 [out_min, out_max] 並裁切在安全範圍內。"""
    if abs(in_max - in_min) < 1e-6:
        return int(out_max)
    ratio = (val - in_min) / (in_max - in_min)
    ratio = max(0.0, min(1.0, ratio))
    mapped = out_min + ratio * (out_max - out_min)
    return int(max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, round(mapped))))


class HandTracker:
    """封裝 MediaPipe HandLandmarker 與 O6 6 軸角度平滑映射。"""

    def __init__(
        self,
        model_path: Path | str = DEFAULT_MODEL_PATH,
        ema_alpha: float = 0.35,
    ) -> None:
        model_file = Path(model_path)
        if not model_file.exists():
            raise FileNotFoundError(
                f"找不到 MediaPipe 手部模型：{model_file}\n"
                "請確認 assets/models/hand_landmarker.task 已下載。"
            )

        # 使用 model_asset_buffer 載入，避免 Windows 中文路徑導致 MediaPipe C++ 讀檔失敗
        base_options = mp_python.BaseOptions(model_asset_buffer=model_file.read_bytes())
        options = mp_vision.HandLandmarkerOptions(
            base_options=base_options,
            running_mode=mp_vision.RunningMode.IMAGE,
            num_hands=1,
            min_hand_detection_confidence=0.6,
            min_hand_presence_confidence=0.6,
            min_tracking_confidence=0.6,
        )
        self._landmarker = mp_vision.HandLandmarker.create_from_options(options)
        self.ema_alpha = ema_alpha
        self._smoothed: list[float] | None = None

    def close(self) -> None:
        self._landmarker.close()

    def __enter__(self) -> "HandTracker":
        return self

    def __exit__(self, exc_type: Any, exc_val: Any, exc_tb: Any) -> None:
        self.close()

    def _landmarks_to_o6_angles(self, landmarks: list[Any]) -> list[int]:
        """將 MediaPipe 21 點座標換算為 O6 6 個關節角度（0=彎曲, 255=張開）。"""
        pts = np.array([[lm.x, lm.y, lm.z] for lm in landmarks], dtype=np.float64)

        # 四指（食、中、無名、小指）：用 PIP 夾角 + MCP 夾角平均，穩定度高
        def finger_openness(mcp: int, pip: int, dip: int, tip: int) -> int:
            ang1 = _angle_deg(pts[0], pts[mcp], pts[pip])
            ang2 = _angle_deg(pts[mcp], pts[pip], pts[dip])
            ang3 = _angle_deg(pts[pip], pts[dip], pts[tip])
            avg_ang = 0.25 * ang1 + 0.50 * ang2 + 0.25 * ang3
            # 握拳約 70~85 度，全張開約 168~178 度
            return _map_range(avg_ang, 80.0, 170.0, 30.0, 255.0)

        # 大拇指彎曲：結合 IP 夾角與拇指尖到小指掌骨(17)的歸一化距離
        thumb_ip_ang = _angle_deg(pts[2], pts[3], pts[4])
        palm_scale = float(np.linalg.norm(pts[0] - pts[9])) + 1e-6
        thumb_reach = float(np.linalg.norm(pts[4] - pts[17])) / palm_scale
        thumb_flex_a = _map_range(thumb_ip_ang, 115.0, 172.0, 40.0, 255.0)
        thumb_flex_b = _map_range(thumb_reach, 0.55, 1.35, 40.0, 255.0)
        thumb_flex = round(0.5 * thumb_flex_a + 0.5 * thumb_flex_b)

        # 大拇指對掌 / 側擺：以拇指掌骨(0-2)與食指掌骨(0-5)夾角估算
        thumb_yaw_ang = _angle_deg(pts[2], pts[0], pts[5])
        thumb_yaw = _map_range(thumb_yaw_ang, 18.0, 48.0, 90.0, 255.0)

        raw = [
            thumb_flex,
            thumb_yaw,
            finger_openness(5, 6, 7, 8),     # index
            finger_openness(9, 10, 11, 12),  # middle
            finger_openness(13, 14, 15, 16), # ring
            finger_openness(17, 18, 19, 20), # pinky
        ]

        # EMA 低通濾波，避免鏡頭抖動讓機械手抽動
        if self._smoothed is None:
            self._smoothed = [float(v) for v in raw]
        else:
            a = self.ema_alpha
            self._smoothed = [a * r + (1.0 - a) * s for r, s in zip(raw, self._smoothed)]

        return [
            max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, round(v)))
            for v in self._smoothed
        ]

    def process_bgr(self, frame_bgr: np.ndarray) -> HandTrackingResult:
        """輸入 OpenCV BGR 畫面，回傳追蹤結果與 O6 角度。"""
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        result = self._landmarker.detect(mp_image)

        if not result.hand_landmarks:
            return HandTrackingResult(detected=False, angles=None, landmarks=None, handedness=None)

        landmarks = result.hand_landmarks[0]
        handedness = (
            result.handedness[0][0].category_name
            if result.handedness and result.handedness[0]
            else None
        )
        angles = self._landmarks_to_o6_angles(landmarks)
        return HandTrackingResult(
            detected=True,
            angles=angles,
            landmarks=landmarks,
            handedness=handedness,
        )

    @staticmethod
    def draw_overlay(
        frame_bgr: np.ndarray,
        result: HandTrackingResult,
        sync_enabled: bool,
        dry_run: bool,
    ) -> np.ndarray:
        """在 OpenCV 畫面上繪製手部骨架與 6 關節即時角度條。"""
        h, w = frame_bgr.shape[:2]

        if result.detected and result.landmarks is not None:
            pts = [(int(lm.x * w), int(lm.y * h)) for lm in result.landmarks]
            for i, j in HAND_CONNECTIONS:
                cv2.line(frame_bgr, pts[i], pts[j], (0, 220, 120), 2)
            for idx, (x, y) in enumerate(pts):
                color = (0, 120, 255) if idx in (4, 8, 12, 16, 20) else (255, 255, 255)
                cv2.circle(frame_bgr, (x, y), 4, color, -1)

        # 左上角半透明資訊欄
        overlay = frame_bgr.copy()
        cv2.rectangle(overlay, (10, 10), (265, 215), (20, 24, 34), -1)
        cv2.addWeighted(overlay, 0.72, frame_bgr, 0.28, 0, frame_bgr)

        if dry_run:
            mode_text = "MODE: DRY-RUN (Camera Only)"
            mode_color = (0, 220, 255)
        elif sync_enabled:
            mode_text = "SYNC: ON  [Space=Pause]"
            mode_color = (80, 255, 120)
        else:
            mode_text = "SYNC: PAUSED [Space=Resume]"
            mode_color = (80, 180, 255)

        cv2.putText(frame_bgr, mode_text, (20, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.5, mode_color, 1, cv2.LINE_AA)

        angles = result.angles if result.angles is not None else [0] * 6
        for idx, (name, val) in enumerate(zip(JOINT_NAMES, angles)):
            y = 62 + idx * 24
            cv2.putText(frame_bgr, f"{idx}:{name[:9]:<9}", (20, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
            bar_x = 132
            bar_w = int((val / 255.0) * 85)
            cv2.rectangle(frame_bgr, (bar_x, y - 10), (bar_x + 85, y + 2), (60, 65, 80), -1)
            cv2.rectangle(frame_bgr, (bar_x, y - 10), (bar_x + bar_w, y + 2), (0, 210, 255), -1)
            cv2.putText(frame_bgr, f"{val:3d}", (224, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

        cv2.putText(
            frame_bgr,
            "[Space] Sync  [H] Open  [Q] Quit",
            (10, h - 14),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (240, 240, 240),
            1,
            cv2.LINE_AA,
        )
        return frame_bgr
