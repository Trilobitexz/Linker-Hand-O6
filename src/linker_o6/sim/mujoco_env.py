"""模擬層：封裝 Linker Hand O6 MuJoCo 可移動手腕抓取環境。

特色：
    透過 MuJoCo MjSpec 動態替 O6 手掌加上 3 軸平移關節 (wrist_x, wrist_y, wrist_z)，
    讓虛擬機械手可以像接在機械臂上一樣前後、左右、上下移動去抓取並「舉起」球或方塊！
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Sequence

import mujoco

from config.hand_config import JOINT_COUNT, SAFETY_LIMITS

DEFAULT_SCENE_DIR = Path(__file__).resolve().parents[3] / "assets" / "mujoco_o6"
DEFAULT_SCENE_FILE = "grasp_scene.xml"

ACTUATOR_MAX_RAD: tuple[float, ...] = (
    1.36,  # ctrl[0]: thumb_yaw
    0.58,  # ctrl[1]: thumb_pitch (flex)
    1.60,  # ctrl[2]: index
    1.60,  # ctrl[3]: middle
    1.60,  # ctrl[4]: ring
    1.60,  # ctrl[5]: pinky
)

WRIST_RANGES: dict[str, tuple[float, float]] = {
    "x": (-0.15, 0.15),
    "y": (-0.18, 0.18),
    "z": (-0.02, 0.22),
}


class O6MuJoCoEnv:
    """Linker Hand O6 MuJoCo 物理模擬環境（含 3 軸可移動手腕）。"""

    PALM_BALL_POS = (0.044, 0.000, 0.084)
    PALM_CUBE_POS = (0.044, 0.000, 0.078)
    PARK_BALL_POS = (0.22, -0.08, 0.012)
    PARK_CUBE_POS = (0.22, 0.08, 0.006)

    def __init__(
        self,
        scene_dir: Path | str = DEFAULT_SCENE_DIR,
        scene_file: str = DEFAULT_SCENE_FILE,
        movable_wrist: bool = True,
    ) -> None:
        self.scene_dir = Path(scene_dir)
        self.scene_file = scene_file
        self.movable_wrist = movable_wrist
        xml_path = self.scene_dir / self.scene_file
        if not xml_path.exists():
            raise FileNotFoundError(f"找不到 MuJoCo 場景檔：{xml_path}")

        prev_cwd = os.getcwd()
        try:
            os.chdir(self.scene_dir)
            spec = mujoco.MjSpec.from_file(self.scene_file)
            if movable_wrist:
                hand_body = spec.body("rh_hand_base_link")
                # 動態掛載 3 軸平移關節與位置致動器 (ctrl[6]=x, ctrl[7]=y, ctrl[8]=z)
                for axis, name, rng in (
                    ([1.0, 0.0, 0.0], "wrist_x", list(WRIST_RANGES["x"])),
                    ([0.0, 1.0, 0.0], "wrist_y", list(WRIST_RANGES["y"])),
                    ([0.0, 0.0, 1.0], "wrist_z", list(WRIST_RANGES["z"])),
                ):
                    hand_body.add_joint(
                        name=name,
                        type=mujoco.mjtJoint.mjJNT_SLIDE,
                        axis=axis,
                        range=rng,
                        damping=25.0,
                    )
                    act = spec.add_actuator(
                        name=f"{name}_drive",
                        target=name,
                        trntype=mujoco.mjtTrn.mjTRN_JOINT,
                    )
                    act.gainprm[0] = 800.0
                    act.biasprm[1] = -800.0
                    act.biasprm[2] = -55.0
                    act.biastype = mujoco.mjtBias.mjBIAS_AFFINE

            self.model = spec.compile()
            self.data = mujoco.MjData(self.model)
        finally:
            os.chdir(prev_cwd)

        self._ball_qpos_adr = self._get_freejoint_qpos_adr("ball_freejoint")
        self._ball_qvel_adr = self._get_freejoint_qvel_adr("ball_freejoint")
        self._cube_qpos_adr = self._get_freejoint_qpos_adr("cube_freejoint")
        self._cube_qvel_adr = self._get_freejoint_qvel_adr("cube_freejoint")
        self.active_object = "ball"
        if movable_wrist:
            self.set_wrist_pos(0.0, 0.0, 0.0)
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
        """將球或方塊重置到托柱上方（手掌歸回中心）。"""
        if obj is not None:
            self.active_object = obj
        if self.active_object == "cube":
            self._place_body(self._cube_qpos_adr, self._cube_qvel_adr, self.PALM_CUBE_POS)
            self._place_body(self._ball_qpos_adr, self._ball_qvel_adr, self.PARK_BALL_POS)
        else:
            self._place_body(self._ball_qpos_adr, self._ball_qvel_adr, self.PALM_BALL_POS)
            self._place_body(self._cube_qpos_adr, self._cube_qvel_adr, self.PARK_CUBE_POS)
        mujoco.mj_forward(self.model, self.data)

    def set_wrist_pos(self, x: float, y: float, z: float) -> None:
        """設定手掌 3D 目標位置（公尺）。"""
        if not self.movable_wrist:
            return
        self.data.ctrl[6] = max(WRIST_RANGES["x"][0], min(WRIST_RANGES["x"][1], float(x)))
        self.data.ctrl[7] = max(WRIST_RANGES["y"][0], min(WRIST_RANGES["y"][1], float(y)))
        self.data.ctrl[8] = max(WRIST_RANGES["z"][0], min(WRIST_RANGES["z"][1], float(z)))

    def get_o6_angles_from_ctrl(self) -> list[int]:
        """將 MuJoCo 目前 6 顆致動器目標 (rad) 反向換算為 O6 6 軸 raw 角度 (0~255)。"""

        def rad_to_raw(rad_val: float, max_rad: float) -> int:
            ratio = max(0.0, min(1.0, float(rad_val) / max(1e-6, max_rad)))
            raw = round(255.0 * (1.0 - ratio))
            return max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, raw))

        # MuJoCo ctrl[0]=thumb_yaw, ctrl[1]=thumb_pitch -> O6 [0]=thumb_flex, [1]=thumb_yaw
        thumb_yaw_raw = rad_to_raw(self.data.ctrl[0], ACTUATOR_MAX_RAD[0])
        thumb_flex_raw = rad_to_raw(self.data.ctrl[1], ACTUATOR_MAX_RAD[1])
        return [
            thumb_flex_raw,
            thumb_yaw_raw,
            rad_to_raw(self.data.ctrl[2], ACTUATOR_MAX_RAD[2]),
            rad_to_raw(self.data.ctrl[3], ACTUATOR_MAX_RAD[3]),
            rad_to_raw(self.data.ctrl[4], ACTUATOR_MAX_RAD[4]),
            rad_to_raw(self.data.ctrl[5], ACTUATOR_MAX_RAD[5]),
        ]

    def set_o6_angles(self, angles: Sequence[int]) -> None:
        """輸入 O6 6 軸 raw 角度 (0~255)，更新 MuJoCo 6 顆手指致動器目標。"""
        if len(angles) != JOINT_COUNT:
            raise ValueError(f"需要 {JOINT_COUNT} 個關節角度，收到 {len(angles)} 個。")

        def raw_to_rad(raw_val: int, max_rad: float) -> float:
            clamped = max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, int(raw_val)))
            bend_ratio = (255.0 - clamped) / 255.0
            return bend_ratio * max_rad

        # O6 [0]=thumb_flex, [1]=thumb_yaw；MuJoCo ctrl[0]=thumb_yaw, ctrl[1]=thumb_pitch
        yaw_ratio = max(0.0, min(1.0, (255.0 - max(0, min(255, int(angles[1])))) / 180.0))
        self.data.ctrl[0] = yaw_ratio * ACTUATOR_MAX_RAD[0]
        self.data.ctrl[1] = raw_to_rad(angles[0], ACTUATOR_MAX_RAD[1])
        self.data.ctrl[2] = raw_to_rad(angles[2], ACTUATOR_MAX_RAD[2])
        self.data.ctrl[3] = raw_to_rad(angles[3], ACTUATOR_MAX_RAD[3])
        self.data.ctrl[4] = raw_to_rad(angles[4], ACTUATOR_MAX_RAD[4])
        self.data.ctrl[5] = raw_to_rad(angles[5], ACTUATOR_MAX_RAD[5])

    def step(self, substeps: int = 8) -> None:
        """推進物理模擬步數。"""
        for _ in range(substeps):
            mujoco.mj_step(self.model, self.data)
