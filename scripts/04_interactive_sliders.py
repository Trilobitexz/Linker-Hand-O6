"""步驟 04：互動式滑桿與鍵盤控制工具（邊調邊看各關節角度，方便熟悉與微調手勢）。

執行方式（在專案根目錄）：
    python scripts/04_interactive_sliders.py

快捷鍵：
    Space       : 回到全張開姿態 (open)
    1 ~ 6       : 選擇目前要微調的關節 (對應 0 ~ 5)
    上 / 右鍵    : 目前關節 +10（按住 Shift 為 +1）
    下 / 左鍵    : 目前關節 -10（按住 Shift 為 -1）
    C           : 複製目前 6 個角度的 tuple 到剪貼簿，方便貼進 config/hand_config.py
"""

from __future__ import annotations

import sys
import tkinter as tk
from tkinter import ttk
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from config.hand_config import JOINT_COUNT, JOINT_NAMES, PRESET_GESTURES, SAFETY_LIMITS
from linker_o6.control import O6Controller
from linker_o6.driver import O6Driver


class O6SliderApp:
    """Linker Hand O6 即時滑桿與鍵盤控制介面。"""

    SEND_INTERVAL_MS = 50       # 每 50ms 最多下發一次 (20 Hz)
    READBACK_INTERVAL_MS = 150  # 每 150ms 讀回一次實際角度與溫度
    STALL_DIFF_THRESHOLD = 20   # 目標與實測誤差超過此值時提示可能干涉/受阻

    def __init__(self, root: tk.Tk, driver: O6Driver) -> None:
        self.root = root
        self.driver = driver
        self.controller = O6Controller(driver)

        self.root.title("Linker Hand O6 互動式控制面板")
        self.root.resizable(True, True)

        initial_angles = self.driver.get_angles()
        self.vars: list[tk.IntVar] = [tk.IntVar(value=a) for a in initial_angles]
        self.actual_labels: list[ttk.Label] = []
        self.diff_labels: list[ttk.Label] = []
        self.joint_name_labels: list[ttk.Label] = []
        self.selected_joint = 0
        self._dirty = False
        self._running = True

        self._build_ui()
        self._bind_keys()
        self._highlight_selected()

        self.root.update_idletasks()
        req_w = self.root.winfo_reqwidth() + 16
        req_h = self.root.winfo_reqheight() + 12
        self.root.geometry(f"{req_w}x{req_h}")
        self.root.minsize(req_w, req_h)

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(self.SEND_INTERVAL_MS, self._send_loop)
        self.root.after(self.READBACK_INTERVAL_MS, self._readback_loop)

    def _build_ui(self) -> None:
        main = ttk.Frame(self.root, padding=14)
        main.pack(fill=tk.BOTH, expand=True)

        header = ttk.Label(
            main,
            text="Linker Hand O6 即時滑桿控制（0 = 彎曲, 255 = 張開）",
            font=("Microsoft JhengHei UI", 12, "bold"),
        )
        header.pack(anchor=tk.W, pady=(0, 10))

        # 滑桿區
        sliders_frame = ttk.LabelFrame(main, text="6 關節角度控制（按鍵 1~6 選取，方向鍵微調）", padding=10)
        sliders_frame.pack(fill=tk.X, pady=(0, 10))

        for idx, name in enumerate(JOINT_NAMES):
            row = ttk.Frame(sliders_frame)
            row.pack(fill=tk.X, pady=4)

            lbl = ttk.Label(row, text=f"[{idx}] {name:<12}", width=17, font=("Consolas", 10))
            lbl.pack(side=tk.LEFT)
            lbl.bind("<Button-1>", lambda _e, i=idx: self._select_joint(i))
            self.joint_name_labels.append(lbl)

            scale = tk.Scale(
                row,
                from_=SAFETY_LIMITS.min_angle,
                to=SAFETY_LIMITS.max_angle,
                orient=tk.HORIZONTAL,
                variable=self.vars[idx],
                length=270,
                showvalue=False,
                command=lambda _val, i=idx: self._on_slider_change(i),
            )
            scale.pack(side=tk.LEFT, padx=8)

            target_lbl = ttk.Label(row, textvariable=self.vars[idx], width=4, font=("Consolas", 10, "bold"))
            target_lbl.pack(side=tk.LEFT)

            actual_lbl = ttk.Label(row, text="實測: ---", width=11, font=("Consolas", 10))
            actual_lbl.pack(side=tk.LEFT, padx=(8, 0))
            self.actual_labels.append(actual_lbl)

            diff_lbl = ttk.Label(row, text="誤差:  0", width=14, font=("Consolas", 10))
            diff_lbl.pack(side=tk.LEFT, padx=(6, 0))
            self.diff_labels.append(diff_lbl)

        # 預設手勢區
        gestures_frame = ttk.LabelFrame(main, text="預設手勢（點選直接切換）", padding=10)
        gestures_frame.pack(fill=tk.X, pady=(0, 10))

        for col, gesture_name in enumerate(PRESET_GESTURES.keys()):
            btn = ttk.Button(
                gestures_frame,
                text=gesture_name,
                width=9,
                command=lambda g=gesture_name: self._apply_gesture(g),
            )
            btn.grid(row=col // 5, column=col % 5, padx=4, pady=4)

        # 工具按鈕區
        actions = ttk.Frame(main)
        actions.pack(fill=tk.X, pady=(0, 8))

        ttk.Button(actions, text="歸零張開 (Space)", command=lambda: self._apply_gesture("open")).pack(
            side=tk.LEFT, padx=(0, 8)
        )
        ttk.Button(actions, text="複製目前角度 (C)", command=self._copy_angles).pack(side=tk.LEFT)

        # 狀態列
        self.status_var = tk.StringVar(value="已連線 | 提示：拖動滑桿或按 1~6 + 方向鍵微調")
        status_bar = ttk.Label(main, textvariable=self.status_var, font=("Microsoft JhengHei UI", 9))
        status_bar.pack(anchor=tk.W, pady=(6, 0))

        self.temp_var = tk.StringVar(value="溫度: --")
        ttk.Label(main, textvariable=self.temp_var, font=("Consolas", 9)).pack(anchor=tk.W)

    def _bind_keys(self) -> None:
        self.root.bind("<space>", lambda _e: self._apply_gesture("open"))
        self.root.bind("c", lambda _e: self._copy_angles())
        self.root.bind("C", lambda _e: self._copy_angles())

        for idx in range(JOINT_COUNT):
            self.root.bind(str(idx + 1), lambda _e, i=idx: self._select_joint(i))

        self.root.bind("<Right>", lambda _e: self._nudge_selected(+10))
        self.root.bind("<Up>", lambda _e: self._nudge_selected(+10))
        self.root.bind("<Left>", lambda _e: self._nudge_selected(-10))
        self.root.bind("<Down>", lambda _e: self._nudge_selected(-10))
        self.root.bind("<Shift-Right>", lambda _e: self._nudge_selected(+1))
        self.root.bind("<Shift-Up>", lambda _e: self._nudge_selected(+1))
        self.root.bind("<Shift-Left>", lambda _e: self._nudge_selected(-1))
        self.root.bind("<Shift-Down>", lambda _e: self._nudge_selected(-1))

    def _select_joint(self, idx: int) -> None:
        self.selected_joint = idx
        self._highlight_selected()
        self.status_var.set(f"已選取關節 [{idx}] {JOINT_NAMES[idx]}（方向鍵 ±10，Shift+方向鍵 ±1）")

    def _highlight_selected(self) -> None:
        for idx, lbl in enumerate(self.joint_name_labels):
            if idx == self.selected_joint:
                lbl.configure(foreground="#0066cc", font=("Consolas", 10, "bold"))
            else:
                lbl.configure(foreground="#222222", font=("Consolas", 10))

    def _nudge_selected(self, delta: int) -> None:
        cur = self.vars[self.selected_joint].get()
        nxt = max(SAFETY_LIMITS.min_angle, min(SAFETY_LIMITS.max_angle, cur + delta))
        self.vars[self.selected_joint].set(nxt)
        self._dirty = True

    def _on_slider_change(self, idx: int) -> None:
        self.selected_joint = idx
        self._highlight_selected()
        self._dirty = True

    def _apply_gesture(self, gesture_name: str) -> None:
        angles = PRESET_GESTURES[gesture_name]
        for var, val in zip(self.vars, angles):
            var.set(val)
        self._dirty = True
        self.status_var.set(f"切換手勢：{gesture_name} -> {angles}")

    def _copy_angles(self) -> None:
        angles = tuple(v.get() for v in self.vars)
        text = str(angles)
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        print(f"目前目標角度：{text}")
        self.status_var.set(f"已複製到剪貼簿：{text}")

    def _send_loop(self) -> None:
        if not self._running:
            return
        if self._dirty:
            self._dirty = False
            targets = [v.get() for v in self.vars]
            try:
                self.controller.move_all(targets)
            except Exception as exc:
                self.status_var.set(f"下發錯誤：{exc}")
        self.root.after(self.SEND_INTERVAL_MS, self._send_loop)

    def _readback_loop(self) -> None:
        if not self._running:
            return
        try:
            state = self.driver.read_state()
            stalled_joints: list[str] = []
            for idx, (lbl, diff_lbl, actual) in enumerate(
                zip(self.actual_labels, self.diff_labels, state.angles)
            ):
                target = self.vars[idx].get()
                diff = actual - target
                lbl.configure(text=f"實測: {actual:3d}")
                if abs(diff) >= self.STALL_DIFF_THRESHOLD:
                    diff_lbl.configure(text=f"誤差:{diff:+4d} ⚠受阻", foreground="#cc0000")
                    stalled_joints.append(JOINT_NAMES[idx])
                else:
                    diff_lbl.configure(text=f"誤差:{diff:+4d}", foreground="#228833")
            if stalled_joints:
                self.status_var.set(f"⚠ 注意：以下關節未達目標（可能干涉/受阻）：{', '.join(stalled_joints)}")
            if state.temperatures is not None:
                self.temp_var.set(f"馬達溫度 (°C): {state.temperatures}")
        except Exception as exc:
            self.status_var.set(f"讀取狀態錯誤：{exc}")
        self.root.after(self.READBACK_INTERVAL_MS, self._readback_loop)

    def _on_close(self) -> None:
        self._running = False
        self.root.destroy()


def main() -> None:
    print("正在連線至 Linker Hand O6...")
    with O6Driver() as driver:
        root = tk.Tk()
        O6SliderApp(root, driver)
        print("互動式控制面板已開啟！")
        root.mainloop()
    print("已安全斷開連線。")


if __name__ == "__main__":
    main()
