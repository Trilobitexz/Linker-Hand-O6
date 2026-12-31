# 版本更新紀錄（Changelog）

本文件記錄 **Linker Hand O6 專題研究** 專案的每一次重要版本更新，方便日後追蹤開發進度與對照實驗結果。

---

## [v0.9.0] - 2026-12-31

### 新增（Added）
- **虛實同步數位雙生（`scripts/12_digital_twin_sync.py` & `O6MuJoCoEnv.get_o6_angles_from_ctrl`）**
  - 支援三種實機 O6 ↔ MuJoCo 即時連動模式：
    - `sim2real`（預設）：拉動 MuJoCo 右側 Control 滑桿即時帶動實體 O6（內建大拇指×食指防干涉保護）。
    - `real2sim`：即時讀取實體 O6 回傳角度並 1:1 鏡像至 MuJoCo 3D 畫面。
    - `vision`：透過鏡頭手勢同時同步驅動「實體 O6 ＋ MuJoCo 虛擬 O6」。
  - 內建免切中文輸入法快捷鍵（`1` 張開 / `2` 握拳 / `3` 捏取 / `H` 歸零 / `R` 重置球 / `Q` 退出）。

---

## [v0.8.0] - 2026-12-30

### 新增（Added）
- **專題簡報高清出圖工具（`experiments/04_plot_reports.py`）**
  - 自動讀取最新基準測試 CSV，產出 3 張 300 DPI 繁體中文論文級圖表至 `docs/figures/`：
    - `01_step_response_6joints.png`：六關節閉合階躍響應曲線與大拇指 vs 四指均速對比。
    - `02_latency_breakdown.png`：76.4 ms 折返延遲來源拆解（CAN RTT / 機械背隙 / 內部啟動）與同向／反向對比。
    - `03_speed_vs_latency.png`：不同速度檔位（`255 / 180 / 120`）之均速與啟動延遲雙軸對比。

---

## [v0.7.0] - 2026-12-30

### 新增（Added）
- **大拇指 × 食指防干涉保護模組（`src/linker_o6/control/safety.py`）**
  - 新增 `ThumbIndexCollisionGuard` 並整合進 `O6Controller.move_all()`：當食指與大拇指同時深彎進入掌心時，自動將 `thumb_yaw` 保護夾限於安全範圍，防止硬碰干涉，亦提供受阻關節偵測函式。
- **視覺 2 步個人手形校準（`hand_tracker.py` & `08_vision_teleop.py`）**
  - 在 `08_vision_teleop.py` 新增 **`C`** 鍵 2 步校準（張開一次 → 握拳一次），自動存檔至 `config/vision_calibration.json`，並同步升級為免切中文輸入法的 Windows 實體按鍵讀取。
- **觸覺防滑抓取（`O6Controller.hold_with_anti_slip` & `scripts/11_anti_slip_grasp.py`）**
  - 新增 `compute_tactile_cop()` 計算五指 `10×4` 壓力重心（CoP）與總壓力；握持期間一旦偵測重心位移或總壓力驟降（物體開始滑動），立即自動微幅加壓防滑。

---

## [v0.6.1] - 2026-12-30

### 新增與優化（Changed）
- **MuJoCo 虛擬 O6 新增 3 軸可移動手腕（`mujoco_env.py` & `10_vision_mujoco_grasp.py`）**
  - 透過 `MjSpec` 動態掛載 `wrist_x / wrist_y / wrist_z` 平移關節與位置致動器，將鏡頭內人手的上下、左右與遠近（手掌大小）即時映射成虛擬手掌 3D 移動，可直接伸手抓取並舉起物體。
  - 優化球體與方塊尺寸、位置與橡膠防滑摩擦，新增 `M`（鎖定/解鎖手腕移動）與 `G`（一鍵標準抓握）快捷鍵。

---

## [v0.6.0] - 2026-12-30

### 新增（Added）
- **MuJoCo 物理模擬層（`src/linker_o6/sim/mujoco_env.py`）**
  - 整合官方 O6 右手 MuJoCo MJCF 模型，建立含紅球與藍方塊的抓取物理場景（`grasp_scene.xml`），並實作 O6 6 軸 raw 角度至 MuJoCo 致動器的精準映射。
- **MuJoCo 互動模擬腳本**
  - 新增 `scripts/09_mujoco_viewer.py`：開啟純 CPU MuJoCo 3D 物理視窗操控虛擬 O6。
  - 新增 `scripts/10_vision_mujoco_grasp.py`：將 OpenCV + MediaPipe 鏡頭手部追蹤直接串接至 MuJoCo 虛擬 O6，即時模擬抓取紅球（`1`）與藍方塊（`2`），並支援 `R` 鍵重置物體。

---

## [v0.5.0] - 2026-12-30

### 新增（Added）
- **延遲來源拆解實驗（`experiments/03_latency_breakdown.py`）**
  - 在 `O6Driver` 新增 `set_speeds()` 與 `set_accelerations()` 方法。
  - 完成食指（`joint 2`）韌體速度參數與背隙分離實測，量化出 **CAN 通訊 ~1.6 ms、機械背隙 ~10.7 ms、內部啟動/排程 ~64 ms**（`speed=255`）。
- **視覺預測前饋補償（Lead Compensation）**
  - 在 `HandTracker` 加入角速度估算與 65 ms 預測前饋補償（含 ±45 過衝夾限），於 `08_vision_teleop.py` 新增 **`L`** 快捷鍵可即時開關對比手感。
- **專題研究筆記**
  - 新增 `notes/research_plan_latency_optimization.md`，整理完整 Baseline 數據、延遲拆解結果與後續軟硬體優化方向，方便與教授討論。

---

## [v0.4.1] - 2026-12-30

### 優化（Changed）
- **視覺手勢同步低延遲優化（`hand_tracker.py` & `08_vision_teleop.py`）**
  - MediaPipe 改為 `RunningMode.VIDEO` 跨幀追蹤，並將推論影像縮放至寬 `320 px`，大幅縮短單幀推論耗時。
  - Windows 鏡頭改採 `CAP_DSHOW` 後端 + `640×480` + `BUFFERSIZE=1`，消除鏡頭緩衝積壓延遲。
  - 改用自適應濾波（Adaptive EMA + 死區抑制）：快速揮動時 `alpha` 自動拉高至 `0.85` 減少拖尾，靜止時維持平穩不抖動。
  - CAN 同步頻率提升至 `50 Hz` 且只在角度有變化時下發，畫面左上角同步顯示即時 `FPS` 與 `Infer (ms)`。

---

## [v0.4.0] - 2026-12-30

### 新增（Added）
- **視覺感知層（`src/linker_o6/vision/hand_tracker.py`）**
  - 整合 `OpenCV` + `MediaPipe HandLandmarker`，偵測人手 21 個關鍵點並以三維向量夾角映射為 O6 的 6 個關節角度（含 EMA 平滑濾波抗抖動）。
- **視覺手勢即時模仿（`scripts/08_vision_teleop.py`）**
  - 透過筆電鏡頭即時同步控制 Linker Hand O6 模仿人手動作，支援 `--dry-run` 預覽、`Space` 暫停/恢復、`H` 歸零與 `Q` 安全結束。

### 修正（Fixed）
- 修正 `04_interactive_sliders.py` 與 `06_tactile_heatmap_gui.py` 在 Windows 高 DPI 縮放下的視窗寬度，改為自動依內容尺寸撐開並開放自由縮放，完整顯示五根手指。

---

## [v0.3.0] - 2026-12-30

### 新增（Added）
- **即時觸覺熱力圖 GUI（`scripts/06_tactile_heatmap_gui.py`）**
  - 即時繪製五指指尖的 `10 × 4`（共 200 點）法向力（`fn`）壓力熱力圖，顯示每指即時最大值、歷史峰值、總壓力與接觸狀態。
- **觸覺自適應輕抓（`scripts/07_gentle_grasp.py` & `O6Controller.gentle_grasp`）**
  - 在 `config/hand_config.py` 新增 `TactileConfig`（接觸門檻、輕抓步進與週期）。
  - 在 `O6Controller` 實作 `gentle_grasp()`：各指獨立監控指尖壓力，一旦觸及門檻立即鎖定該指角度不再加壓，為後續「觸覺防干涉演算法」與易碎物抓取奠定基礎。

---

## [v0.2.0] - 2026-12-30

### 新增（Added）
- **階段二：基準量測與 CAN 協定工具**
  - 新增 `src/linker_o6/utils/logger.py`：統一的 CSV 實驗數據記錄器（自動存入 `experiments/data/`）。
  - 新增 `experiments/01_step_response.py`：6 關節階躍響應基準量測（計算延遲、90% 到達時間、均速、穩態誤差），並產出實機 Baseline 數據 `step_response_20261230_100043.csv`。
  - 新增 `experiments/02_can_sniffer.py`：原生 `python-can` 封包擷取與 O6 Opcode 語意解析，確認右手 O6 CAN ID 為 `0x027`、往返延遲約 `1.5 ~ 1.7 ms`，並產出 `can_capture_20261230_100009.csv`。
- **觸覺感測支援**
  - 確認實機具備五指各 `10 × 4`（共 200 點）法向力（`fn`）觸覺陣列。
  - 在 `O6Driver` 新增 `get_tactile()` 方法，方便上層讀取五指觸覺數據。
- **互動式控制與平滑軌跡**
  - 新增 `scripts/04_interactive_sliders.py`：Tkinter 滑桿與鍵盤微調面板，即時顯示目標值、實測回傳值、馬達溫度，以及目標／實測誤差過大時的 `⚠受阻` 干涉警告。
  - 新增 `scripts/05_demo_smooth_motions.py`：正弦波浪手指與餘弦緩入緩出（ease-in-out）剪刀石頭布展示。
  - 在 `O6Controller` 新增 `move_smooth()` 與 `perform_gesture_smooth()`；在 `config/hand_config.py` 新增 `scissors`、`rock`、`paper` 手勢。
- **版本管理**
  - 新增本文件 `CHANGELOG.md`，統一紀錄後續每次改動。

### 修正（Fixed）
- 修正 `O6Driver.read_state()`：O6 硬體不支援 `get_torques()` 與 `get_speeds()` 時改為安全回傳 `None`，避免讀取中斷。

---

## [v0.1.0] - 2026-12-29

### 新增（Added）
- 建立專案分層架構：`config/`（設定層）、`src/linker_o6/driver/`（底層驅動）、`src/linker_o6/control/`（中層控制）、`scripts/`（應用層腳本）。
- 建立階段一基礎腳本：`01_check_connection.py`、`02_test_single_finger.py`、`03_demo_gestures.py`。
- 建立 `README.md`、`requirements.txt`、`pyproject.toml` 與 `.gitignore`，完成 Windows Python 3.12 + PCAN-USB 驅動與 `linkerbot-hand 2.0.0` 環境驗證。
