"""模擬層：封裝 Linker Hand O6 MuJoCo 抓取場景與 O6 角度映射。

將實機 O6 6 軸 raw 角度 (0=彎曲, 255=張開) 精準映射至 MuJoCo 6 顆致動器：
    O6 [0] thumb_flex  -> MuJoCo ctrl[1] rh_thumb_cmc_pitch (0.00 ~ 0.58 rad)
    O6 [1] thumb_yaw   -> MuJoCo ctrl[0] rh_thumb_cmc_yaw   (0.00 ~ 1.36 rad)
    O6 [2] index_flex  -> MuJoCo ctrl[2] rh_index_mcp_pitch (0.00 ~ 1.60 rad)
    O6 [3] middle_flex -> MuJoCo ctrl[3] rh_middle_mcp_pitch(0.00 ~ 1.60 rad)
    O6 [4] ring_flex   -> MuJoCo ctrl[4] rh_ring_mcp_pitch  (0.00 ~ 1.60 rad)
    O6 [5] pinky_flex  -> MuJoCo ctrl[5] rh_pinky_mcp_pitch (0.00 ~ 1.60 rad)
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Sequence

import mujoco

from config.hand_config import JOINT_COUNT, SAFETY_LIMITS

DEFAULT_SCENE_DIR = Path(__file__).resolve().parents[3] / "assets" / "mujoco_o6"
DEFAULT_SCENE_FILE = "grasp_scene.xml"

# MuJoCo 致動器最大彎曲弧度（對應 raw = 0；raw = 255 為 0.0 rad 張開）
ACTUATOR_MAX_RAD: tuple[float, ...] = (
    1.36,  # ctrl[0]: thumb_yaw
    0.58,  # ctrl[1]: thumb_pitch (flex)
    1.60,  # ctrl[2]: index
    1.60,  # ctrl[3]: middle
    1.60,  # ctrl[4]: ring
    1.60,  # ctrl[5]: pinky
)


class O6MuJoCoEnv:
    """Linker Hand O6 MuJoCo 物理模擬環境。"""

    PALM_BALL_POS = (0.052, 0.002, 0.092)
    PALM_CUBE_POS = (0.052, 0.002, 0.088)
    PARK_BALL_POS = (0.22, -0.08, 0.008)
    PARK_CUBE_POS = (0.22, 0.08, 0.005)

    def __init__(
        self,
        scene_dir: Path | str = DEFAULT_SCENE_DIR,
        scene_file: str = DEFAULT_SCENE_FILE,
    ) -> None:
        self.scene_dir = Path(scene_dir)
        self.scene_file = scene_file
        xml_path = self.scene_dir / self.scene_file
        if not xml_path.exists():
            raise FileNotFoundError(f"找不到 MuJoCo 場景檔：{xml_path}")

        prev_cwd = os.getcwd()
        try:
            os.chdir(self.scene_dir)
            self.model = mujoco.MjModel.from_xml_path(self.scene_file)
            self.data = mujoco.MjData(self.model)
        finally:
            os.chdir(prev_cwd)

        self._ball_qpos_adr = self._get_freejoint_qpos_adr("ball_freejoint")
        self._ball_qvel_adr = self._get_freejoint_qvel_adr("ball_freejoint")
        self._cube_qpos_adr = self._get_freejoint_qpos_adr("cube_freejoint")
        self._cube_qvel_adr = self._get_freejoint_qvel_adr("cube_freejoint")
        self.active_object = "ball"
        self.reset_object("ball")

    def _get_freejoint_qpos_adr(self, name: str) -> int:
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        return int(self.model.jnt_qposadr[jid])

    def _get_freejoint_qvel_adr(self, name: str) -> int:
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        return int(self.model.jnt_dofadr[jid])

    def _place_body(self, qpos_adr: int, qvel_adr: int, pos: tuple[float, float, float]) -> None:
        self.data.qpos[qpos_adr : qpos_adr + 3] = pos
        self.data.qpos[qpos_adr + 3 : qpos_adr + 7] = (1.0, 0.0, 0.0, 0.0)
        self.data.qvel[qvel_adr : qvel_adr + 6] = 0.0

    def reset_object(self, obj: str | None = None) -> None:
        """將球或方塊重置到掌心正前方。"""
        if obj is not None:
            self.active_object = obj
        if self.active_object == "cube":
            self._place_body(self._cube_qpos_adr, self._cube_qvel_adr, self.PALM_CUBE_POS)
            self._place_body(self._ball_qpos_adr, self._ball_qvel_adr, self.PARK_BALL_POS)
        else:
            self._place_body(self._ball_qpos_adr, self._ball_qvel_adr, self.PALM_BALL_POS)
            self._place_body(self._cube_qpos_adr, self._cube_qvel_adr, self.PARK_CUBE_POS)
        mujoco.mj_forward(self.model, self.data)

    def set_o6_angles(self, angles: Sequence[int]) -> None:
        """輸入 O6 6 軸 raw 角度 (0~255)，更新 MuJoCo 6 顆致動器目標。"""
        if len(angles) != JOINT_COUNT:
            raise ValueError(f"需要 {JOINT_COUNT} 個關節角度，收到 {len(angles)} 個。")

        def raw_to_rad(raw_val: int, max_rad: float) -> float:
            clamped = max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, int(raw_val)))
            bend_ratio = (255.0 - clamped) / 255.0
            return bend_ratio * max_rad

        # 注意：O6 [0]=thumb_flex, [1]=thumb_yaw；MuJoCo ctrl[0]=thumb_yaw, ctrl[1]=thumb_pitch
        self.data.ctrl[0] = raw_to_rad(angles[1], ACTUATOR_MAX_RAD[0])
        self.data.ctrl[1] = raw_to_rad(angles[0], ACTUATOR_MAX_RAD[1])
        self.data.ctrl[2] = raw_to_rad(angles[2], ACTUATOR_MAX_RAD[2])
        self.data.ctrl[3] = raw_to_rad(angles[3], ACTUATOR_MAX_RAD[3])
        self.data.ctrl[4] = raw_to_rad(angles[4], ACTUATOR_MAX_RAD[4])
        self.data.ctrl[5] = raw_to_rad(angles[5], ACTUATOR_MAX_RAD[5])

    def step(self, substeps: int = 8) -> None:
        """推進物理模擬步數。"""
        for _ in range(substeps):
            mujoco.mj_step(self.model, self.data)
