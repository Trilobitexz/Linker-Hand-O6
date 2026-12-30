"""視覺感知層：低延遲 MediaPipe HandLandmarker 追蹤與 O6 6 軸角度映射。

低延遲優化設計：
    1. 使用 RunningMode.VIDEO（跨幀追蹤，免每幀重偵測）。
    2. 推論前縮小畫面寬度至 320px，大幅降低 CPU 耗時。
    3. 自適應濾波（Adaptive EMA）：快速動作時高響應（alpha=0.80），
       靜止微抖時低通平滑（alpha=0.25）＋ 死區抑制，兼顧「跟手」與「不抖」。
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision

from config.hand_config import JOINT_NAMES, SAFETY_LIMITS

HAND_CONNECTIONS: tuple[tuple[int, int], ...] = (
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (0, 17), (17, 18), (18, 19), (19, 20),
)

DEFAULT_MODEL_PATH = (
    Path(__file__).resolve().parents[3] / "assets" / "models" / "hand_landmarker.task"
)
DEFAULT_CALIBRATION_PATH = (
    Path(__file__).resolve().parents[3] / "config" / "vision_calibration.json"
)


@dataclass
class HandTrackingResult:
    """單幀手部追蹤與角度換算結果。"""

    detected: bool
    angles: list[int] | None
    landmarks: list[Any] | None
    handedness: str | None
    infer_ms: float = 0.0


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
    """低延遲 MediaPipe VIDEO 模式手部追蹤器。"""

    def __init__(
        self,
        model_path: Path | str = DEFAULT_MODEL_PATH,
        infer_width: int = 320,
        min_alpha: float = 0.25,
        max_alpha: float = 0.85,
        deadband: float = 2.5,
        lead_sec: float = 0.065,
        max_lead_offset: float = 45.0,
    ) -> None:
        model_file = Path(model_path)
        if not model_file.exists():
            raise FileNotFoundError(
                f"找不到 MediaPipe 手部模型：{model_file}\n"
                "請確認 assets/models/hand_landmarker.task 已下載。"
            )

        # 使用 model_asset_buffer 避免 Windows 中文路徑讀檔問題
        base_options = mp_python.BaseOptions(model_asset_buffer=model_file.read_bytes())
        options = mp_vision.HandLandmarkerOptions(
            base_options=base_options,
            running_mode=mp_vision.RunningMode.VIDEO,
            num_hands=1,
            min_hand_detection_confidence=0.55,
            min_hand_presence_confidence=0.55,
            min_tracking_confidence=0.55,
        )
        self._landmarker = mp_vision.HandLandmarker.create_from_options(options)
        self.infer_width = infer_width
        self.min_alpha = min_alpha
        self.max_alpha = max_alpha
        self.deadband = deadband
        self.lead_sec = lead_sec
        self.max_lead_offset = max_lead_offset
        self.lead_enabled = lead_sec > 0.0
        self._smoothed: list[float] | None = None
        self._vel: list[float] = [0.0] * 6
        self._last_filter_t: float | None = None
        self._last_ts_ms: int = 0
        self._last_raw_features: list[float] | None = None
        self._cal_open: list[float] | None = None
        self._cal_fist: list[float] | None = None
        self.calibration_path = DEFAULT_CALIBRATION_PATH
        self.load_calibration()

    def load_calibration(self) -> bool:
        """若存在個人手形校準檔則自動載入。"""
        if not self.calibration_path.exists():
            return False
        try:
            data = json.loads(self.calibration_path.read_text(encoding="utf-8"))
            if len(data.get("open", [])) == 6 and len(data.get("fist", [])) == 6:
                self._cal_open = [float(x) for x in data["open"]]
                self._cal_fist = [float(x) for x in data["fist"]]
                return True
        except Exception:
            pass
        return False

    def save_calibration(self) -> None:
        """將目前的個人張開／握拳校準數值存檔。"""
        if self._cal_open is None or self._cal_fist is None:
            return
        self.calibration_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {"open": self._cal_open, "fist": self._cal_fist}
        self.calibration_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    def capture_calibration_open(self) -> bool:
        """記錄目前畫面中的『全張開』手形特徵。"""
        if self._last_raw_features is None:
            return False
        self._cal_open = list(self._last_raw_features)
        return True

    def capture_calibration_fist(self) -> bool:
        """記錄目前畫面中的『握拳』手形特徵並自動存檔。"""
        if self._last_raw_features is None:
            return False
        self._cal_fist = list(self._last_raw_features)
        self.save_calibration()
        return True

    def clear_calibration(self) -> None:
        """清除個人校準，回到預設通用映射。"""
        self._cal_open = None
        self._cal_fist = None
        if self.calibration_path.exists():
            self.calibration_path.unlink()

    @property
    def is_calibrated(self) -> bool:
        return self._cal_open is not None and self._cal_fist is not None

    def close(self) -> None:
        self._landmarker.close()

    def __enter__(self) -> "HandTracker":
        return self

    def __exit__(self, exc_type: Any, exc_val: Any, exc_tb: Any) -> None:
        self.close()

    def _landmarks_to_o6_angles(self, landmarks: list[Any]) -> list[int]:
        """將 MediaPipe 21 點換算為 O6 6 個關節角度（0=彎曲, 255=張開）。"""
        pts = np.array([[lm.x, lm.y, lm.z] for lm in landmarks], dtype=np.float64)

        def finger_avg_angle(mcp: int, pip: int, dip: int, tip: int) -> float:
            ang1 = _angle_deg(pts[0], pts[mcp], pts[pip])
            ang2 = _angle_deg(pts[mcp], pts[pip], pts[dip])
            ang3 = _angle_deg(pts[pip], pts[dip], pts[tip])
            return 0.25 * ang1 + 0.50 * ang2 + 0.25 * ang3

        thumb_ip_ang = _angle_deg(pts[2], pts[3], pts[4])
        palm_scale = float(np.linalg.norm(pts[0] - pts[9])) + 1e-6
        thumb_reach = float(np.linalg.norm(pts[4] - pts[17])) / palm_scale
        thumb_flex_feat = 0.5 * thumb_ip_ang + 0.5 * (thumb_reach * 100.0)
        thumb_yaw_ang = _angle_deg(pts[2], pts[0], pts[5])

        features = [
            thumb_flex_feat,
            thumb_yaw_ang,
            finger_avg_angle(5, 6, 7, 8),
            finger_avg_angle(9, 10, 11, 12),
            finger_avg_angle(13, 14, 15, 16),
            finger_avg_angle(17, 18, 19, 20),
        ]
        self._last_raw_features = features

        if self._cal_open is not None and self._cal_fist is not None:
            # 使用個人化 2 步校準區間（fist -> 30, open -> 255；thumb_yaw 保底 95）
            mins_out = (35.0, 95.0, 30.0, 30.0, 30.0, 30.0)
            raw = [
                _map_range(feat, f_min, f_max, out_min, 255.0)
                for feat, f_min, f_max, out_min in zip(features, self._cal_fist, self._cal_open, mins_out)
            ]
        else:
            thumb_flex_a = _map_range(thumb_ip_ang, 115.0, 172.0, 40.0, 255.0)
            thumb_flex_b = _map_range(thumb_reach, 0.55, 1.35, 40.0, 255.0)
            raw = [
                round(0.5 * thumb_flex_a + 0.5 * thumb_flex_b),
                _map_range(thumb_yaw_ang, 18.0, 48.0, 95.0, 255.0),
                _map_range(features[2], 82.0, 168.0, 30.0, 255.0),
                _map_range(features[3], 82.0, 168.0, 30.0, 255.0),
                _map_range(features[4], 82.0, 168.0, 30.0, 255.0),
                _map_range(features[5], 82.0, 168.0, 30.0, 255.0),
            ]

        # 自適應濾波：動作快時 alpha 自動拉高（零拖尾），靜止微抖時自動壓低
        now = time.perf_counter()
        if self._smoothed is None:
            self._smoothed = [float(v) for v in raw]
            self._vel = [0.0] * 6
            self._last_filter_t = now
        else:
            prev = list(self._smoothed)
            next_vals: list[float] = []
            for r, s in zip(raw, prev):
                diff = abs(r - s)
                if diff < self.deadband:
                    next_vals.append(s)
                else:
                    t = min(1.0, (diff - self.deadband) / 35.0)
                    alpha = self.min_alpha + t * (self.max_alpha - self.min_alpha)
                    next_vals.append(alpha * r + (1.0 - alpha) * s)
            self._smoothed = next_vals

            # 估算各關節角速度（低通濾波避免微分雜訊）
            dt = max(1e-3, now - (self._last_filter_t or now))
            self._last_filter_t = now
            self._vel = [
                0.5 * ((cur - old) / dt) + 0.5 * v_old
                for cur, old, v_old in zip(self._smoothed, prev, self._vel)
            ]

        # 預測前饋補償（Lead Compensation）：抵銷 O6 硬體約 65ms 反應延遲
        output_vals: list[float] = []
        for pos, vel in zip(self._smoothed, self._vel):
            if self.lead_enabled and self.lead_sec > 0.0:
                lead_offset = max(-self.max_lead_offset, min(self.max_lead_offset, vel * self.lead_sec))
                output_vals.append(pos + lead_offset)
            else:
                output_vals.append(pos)

        return [
            max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, round(v)))
            for v in output_vals
        ]

    def process_bgr(self, frame_bgr: np.ndarray) -> HandTrackingResult:
        """輸入 OpenCV BGR 畫面，以 VIDEO 模式低延遲推論並回傳 O6 角度。"""
        t0 = time.perf_counter()

        # 縮小推論影像尺寸以加速 CPU 運算（歸一化座標不受尺寸影響）
        h, w = frame_bgr.shape[:2]
        if w > self.infer_width:
            scale = self.infer_width / float(w)
            small = cv2.resize(frame_bgr, (self.infer_width, int(h * scale)), interpolation=cv2.INTER_LINEAR)
        else:
            small = frame_bgr

        rgb = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

        ts_ms = int(time.perf_counter() * 1000.0)
        if ts_ms <= self._last_ts_ms:
            ts_ms = self._last_ts_ms + 1
        self._last_ts_ms = ts_ms

        result = self._landmarker.detect_for_video(mp_image, ts_ms)
        infer_ms = (time.perf_counter() - t0) * 1000.0

        if not result.hand_landmarks:
            return HandTrackingResult(
                detected=False,
                angles=None,
                landmarks=None,
                handedness=None,
                infer_ms=infer_ms,
            )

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
            infer_ms=infer_ms,
        )

    @staticmethod
    def draw_overlay(
        frame_bgr: np.ndarray,
        result: HandTrackingResult,
        sync_enabled: bool,
        dry_run: bool,
        fps: float = 0.0,
        lead_ms: float = 0.0,
    ) -> np.ndarray:
        """在 OpenCV 畫面上繪製手部骨架、即時 FPS、推論耗時、預測補償與 6 關節角度條。"""
        h, w = frame_bgr.shape[:2]

        if result.detected and result.landmarks is not None:
            pts = [(int(lm.x * w), int(lm.y * h)) for lm in result.landmarks]
            for i, j in HAND_CONNECTIONS:
                cv2.line(frame_bgr, pts[i], pts[j], (0, 220, 120), 2)
            for idx, (x, y) in enumerate(pts):
                color = (0, 120, 255) if idx in (4, 8, 12, 16, 20) else (255, 255, 255)
                cv2.circle(frame_bgr, (x, y), 4, color, -1)

        overlay = frame_bgr.copy()
        cv2.rectangle(overlay, (10, 10), (285, 256), (20, 24, 34), -1)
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

        cv2.putText(frame_bgr, mode_text, (20, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.48, mode_color, 1, cv2.LINE_AA)
        cv2.putText(
            frame_bgr,
            f"FPS: {fps:4.1f} | Infer: {result.infer_ms:4.1f} ms",
            (20, 52),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            (180, 220, 255),
            1,
            cv2.LINE_AA,
        )
        lead_text = f"LEAD COMP: ON ({lead_ms:.0f} ms) [L]" if lead_ms > 0 else "LEAD COMP: OFF [L]"
        lead_color = (100, 255, 200) if lead_ms > 0 else (160, 160, 175)
        cv2.putText(frame_bgr, lead_text, (20, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.44, lead_color, 1, cv2.LINE_AA)

        angles = result.angles if result.angles is not None else [0] * 6
        for idx, (name, val) in enumerate(zip(JOINT_NAMES, angles)):
            y = 98 + idx * 24
            cv2.putText(frame_bgr, f"{idx}:{name[:9]:<9}", (20, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
            bar_x = 136
            bar_w = int((val / 255.0) * 92)
            cv2.rectangle(frame_bgr, (bar_x, y - 10), (bar_x + 92, y + 2), (60, 65, 80), -1)
            cv2.rectangle(frame_bgr, (bar_x, y - 10), (bar_x + bar_w, y + 2), (0, 210, 255), -1)
            cv2.putText(frame_bgr, f"{val:3d}", (236, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

        cv2.putText(
            frame_bgr,
            "[Space] Sync  [L] Lead  [H] Open  [Q] Quit",
            (10, h - 14),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.50,
            (240, 240, 240),
            1,
            cv2.LINE_AA,
        )
        return frame_bgr
