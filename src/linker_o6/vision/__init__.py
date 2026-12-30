"""視覺感知層：透過 OpenCV + MediaPipe 追蹤人手並轉換為 O6 關節角度。"""

from .hand_tracker import HandTracker, HandTrackingResult

__all__ = ["HandTracker", "HandTrackingResult"]
