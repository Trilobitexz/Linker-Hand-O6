"""工具層：實驗數據記錄器（CSV 存檔與基本統計）。

所有階段二的基準量測數據都會統一存進 `experiments/data/`，
方便未來拆解與優化後做前後量化對比。
"""

from __future__ import annotations

import csv
from datetime import datetime
from pathlib import Path
from typing import Any, Sequence


def make_experiment_csv_path(prefix: str, base_dir: Path | None = None) -> Path:
    """產生帶時間戳記的實驗輸出檔名，並自動建立資料夾。"""
    if base_dir is None:
        base_dir = Path(__file__).resolve().parents[3] / "experiments" / "data"
    base_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return base_dir / f"{prefix}_{stamp}.csv"


class CSVExperimentLogger:
    """簡易 CSV 寫入器，支援 with 語法自動關檔。"""

    def __init__(self, path: Path, fieldnames: Sequence[str]) -> None:
        self.path = path
        self.fieldnames = list(fieldnames)
        self._file: Any = None
        self._writer: Any = None

    def __enter__(self) -> "CSVExperimentLogger":
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=self.fieldnames)
        self._writer.writeheader()
        return self

    def write_row(self, row: dict[str, Any]) -> None:
        if self._writer is None:
            raise RuntimeError("Logger 尚未開啟，請使用 with 語法。")
        self._writer.writerow(row)

    def __exit__(self, exc_type: Any, exc_val: Any, exc_tb: Any) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None
            self._writer = None
