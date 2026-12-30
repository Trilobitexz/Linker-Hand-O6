"""步驟 06：五指 10x4 即時觸覺熱力圖介面（GUI）。

功能：
    將五根手指指尖的 10x4（共 200 點）法向力 (fn) 觸覺矩陣即時繪製在視窗中，
    邊按壓指腹即可邊觀察壓力分佈、單點最大值、總和與接觸狀態。

執行方式（在專案根目錄）：
    python scripts/06_tactile_heatmap_gui.py
"""

from __future__ import annotations

import sys
import tkinter as tk
from tkinter import ttk
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from config.hand_config import TACTILE_CONFIG
from linker_o6.driver import O6Driver


FINGERS = (
    ("thumb", "大拇指 (Thumb)"),
    ("index", "食指 (Index)"),
    ("middle", "中指 (Middle)"),
    ("ring", "無名指 (Ring)"),
    ("pinky", "小指 (Pinky)"),
)


def value_to_hex_color(value: int, vmax: int = TACTILE_CONFIG.max_display_value) -> str:
    """將壓力數值 (0 ~ vmax) 轉為深藍 -> 青 -> 黃 -> 橘 -> 紅的熱力圖色碼。"""
    ratio = max(0.0, min(1.0, value / max(1, vmax)))
    if ratio < 0.02:
        return "#141b2d"
    if ratio < 0.25:
        t = ratio / 0.25
        r, g, b = 20, int(60 + 160 * t), int(110 + 120 * t)
    elif ratio < 0.55:
        t = (ratio - 0.25) / 0.30
        r, g, b = int(20 + 225 * t), int(220 + 20 * t), int(230 - 180 * t)
    elif ratio < 0.80:
        t = (ratio - 0.55) / 0.25
        r, g, b = 245, int(240 - 120 * t), int(50 - 30 * t)
    else:
        t = (ratio - 0.80) / 0.20
        r, g, b = 250, int(120 - 90 * t), int(20 + 10 * t)
    return f"#{r:02x}{g:02x}{b:02x}"


class TactileHeatmapApp:
    """五指 10x4 即時觸覺熱力圖視窗。"""

    POLL_MS = 80
    CELL_W = 28
    CELL_H = 26
    PAD = 2

    def __init__(self, root: tk.Tk, driver: O6Driver) -> None:
        self.root = root
        self.driver = driver
        self._running = True
        self.show_numbers = tk.BooleanVar(value=True)
        self.peaks: dict[str, int] = {key: 0 for key, _ in FINGERS}

        self.root.title("Linker Hand O6 五指即時觸覺熱力圖 (10x4 x 5)")
        self.root.resizable(True, True)

        self.canvases: dict[str, tk.Canvas] = {}
        self.rects: dict[str, list[int]] = {}
        self.texts: dict[str, list[int]] = {}
        self.info_labels: dict[str, ttk.Label] = {}

        self._build_ui()
        # 依 Windows DPI 縮放自動撐開到完整顯示五根手指，不再切到右邊
        self.root.update_idletasks()
        req_w = self.root.winfo_reqwidth() + 16
        req_h = self.root.winfo_reqheight() + 12
        self.root.geometry(f"{req_w}x{req_h}")
        self.root.minsize(req_w, req_h)

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(self.POLL_MS, self._poll_loop)

    def _build_ui(self) -> None:
        main = ttk.Frame(self.root, padding=12)
        main.pack(fill=tk.BOTH, expand=True)

        top = ttk.Frame(main)
        top.pack(fill=tk.X, pady=(0, 10))
        ttk.Label(
            top,
            text="五指指尖即時觸覺壓力分佈（每指 10×4 = 40 點，按壓指腹即時顯示）",
            font=("Microsoft JhengHei UI", 11, "bold"),
        ).pack(side=tk.LEFT)

        ttk.Button(top, text="歸零峰值", command=self._reset_peaks).pack(side=tk.RIGHT, padx=(6, 0))
        ttk.Checkbutton(top, text="顯示格內數值", variable=self.show_numbers).pack(side=tk.RIGHT)

        grid_frame = ttk.Frame(main)
        grid_frame.pack(fill=tk.BOTH, expand=True)

        rows, cols = TACTILE_CONFIG.rows, TACTILE_CONFIG.cols
        cw = cols * (self.CELL_W + self.PAD) + self.PAD
        ch = rows * (self.CELL_H + self.PAD) + self.PAD

        for col_idx, (key, title) in enumerate(FINGERS):
            card = ttk.LabelFrame(grid_frame, text=title, padding=6)
            card.grid(row=0, column=col_idx, padx=6, pady=4, sticky="n")

            canvas = tk.Canvas(card, width=cw, height=ch, bg="#0b0f19", highlightthickness=0)
            canvas.pack()
            self.canvases[key] = canvas

            rect_ids: list[int] = []
            text_ids: list[int] = []
            for r in range(rows):
                for c in range(cols):
                    x0 = self.PAD + c * (self.CELL_W + self.PAD)
                    y0 = self.PAD + r * (self.CELL_H + self.PAD)
                    x1 = x0 + self.CELL_W
                    y1 = y0 + self.CELL_H
                    rid = canvas.create_rectangle(x0, y0, x1, y1, fill="#141b2d", outline="#24304a")
                    tid = canvas.create_text(
                        (x0 + x1) // 2,
                        (y0 + y1) // 2,
                        text="",
                        fill="#ffffff",
                        font=("Consolas", 8),
                    )
                    rect_ids.append(rid)
                    text_ids.append(tid)

            self.rects[key] = rect_ids
            self.texts[key] = text_ids

            info_lbl = ttk.Label(card, text="Max:   0 | Peak:   0\nSum:    0", font=("Consolas", 9))
            info_lbl.pack(pady=(6, 0))
            self.info_labels[key] = info_lbl

        self.status_var = tk.StringVar(value=f"已連線 | 接觸門檻 >= {TACTILE_CONFIG.contact_threshold}")
        ttk.Label(main, textvariable=self.status_var, font=("Microsoft JhengHei UI", 9)).pack(
            anchor=tk.W, pady=(8, 0)
        )

    def _reset_peaks(self) -> None:
        for key in self.peaks:
            self.peaks[key] = 0
        self.status_var.set("已歸零各指峰值紀錄。")

    def _poll_loop(self) -> None:
        if not self._running:
            return
        try:
            tactile = self.driver.get_tactile()
            show_num = self.show_numbers.get()
            contacted: list[str] = []

            for key, _title in FINGERS:
                pts = tactile.get(key, [])
                canvas = self.canvases[key]
                rids = self.rects[key]
                tids = self.texts[key]

                for val, rid, tid in zip(pts, rids, tids):
                    color = value_to_hex_color(val)
                    canvas.itemconfigure(rid, fill=color)
                    if show_num and val > 0:
                        txt_color = "#111111" if val > 100 else "#ffffff"
                        canvas.itemconfigure(tid, text=str(val), fill=txt_color)
                    else:
                        canvas.itemconfigure(tid, text="")

                cur_max = max(pts) if pts else 0
                cur_sum = sum(pts) if pts else 0
                if cur_max > self.peaks[key]:
                    self.peaks[key] = cur_max
                if cur_max >= TACTILE_CONFIG.contact_threshold:
                    contacted.append(key)

                badge = " [接觸]" if cur_max >= TACTILE_CONFIG.contact_threshold else ""
                self.info_labels[key].configure(
                    text=f"Max:{cur_max:4d} | Peak:{self.peaks[key]:4d}\nSum:{cur_sum:5d}{badge}"
                )

            if contacted:
                self.status_var.set(f"偵測到接觸：{', '.join(contacted)}")
            else:
                self.status_var.set(f"待機中（無接觸）| 門檻 >= {TACTILE_CONFIG.contact_threshold}")
        except Exception as exc:
            self.status_var.set(f"讀取觸覺錯誤：{exc}")

        self.root.after(self.POLL_MS, self._poll_loop)

    def _on_close(self) -> None:
        self._running = False
        self.root.destroy()


def main() -> None:
    print("正在連線至 Linker Hand O6...")
    with O6Driver() as driver:
        root = tk.Tk()
        TactileHeatmapApp(root, driver)
        print("五指觸覺熱力圖視窗已開啟！")
        root.mainloop()
    print("已安全斷開連線。")


if __name__ == "__main__":
    main()
