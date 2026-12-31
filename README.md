# Linker Hand O6 專題研究

本專案用於開發 **Linker Hand O6** 靈巧手的控制程式、測試腳本與 CAN 通訊實驗，並作為後續逆向工程拆解與結構／控制優化研究的基礎。

---

## 專案分層架構

本專案採用**設定層 + 三層程式架構**，讓每一層職責單純，方便學習、除錯，以及未來替換底層驅動：

```text
Linker-Hand-O6/
├── config/                         # 【設定層】統一管理參數
│   └── hand_config.py              #   關節名稱、安全角度上下限、預設手勢數值
├── src/
│   └── linker_o6/                  # 核心套件
│       ├── driver/                 # 【底層：硬體驅動層】
│       │   └── o6_driver.py        #   唯一直接呼叫官方 linkerbot_hand SDK 的地方
│       ├── control/                # 【中層：控制邏輯層】
│       │   ├── controller.py       #   歸零、單指移動、平滑軌跡、觸覺防滑抓取
│       │   └── safety.py           #   大拇指 × 食指幾何防干涉與堵轉偵測
│       ├── vision/                 # 【視覺感知層】
│       │   └── hand_tracker.py     #   OpenCV + MediaPipe 追蹤、65ms 預測補償、個人校準
│       ├── sim/                    # 【物理模擬層】
│       │   └── mujoco_env.py       #   MuJoCo O6 抓取場景與 6 軸角度映射
│       └── utils/                  # 【工具層】未來放置日誌與數據記錄工具
├── scripts/                        # 【應用層：可直接執行的腳本】
│   ├── 01_check_connection.py      #   步驟 1：連線檢查與讀取目前狀態（不移動）
│   ├── 02_test_single_finger.py    #   步驟 2：逐一測試單一關節編號與方向
│   ├── 03_demo_gestures.py         #   步驟 3：預設手勢展示（張開/半握/捏取/握拳）
│   ├── 04_interactive_sliders.py   #   步驟 4：互動式滑桿與鍵盤微調面板（GUI）
│   ├── 05_demo_smooth_motions.py   #   步驟 5：連續平滑軌跡（波浪手指/剪刀石頭布）
│   ├── 06_tactile_heatmap_gui.py   #   步驟 6：五指 10x4 即時觸覺熱力圖（GUI）
│   ├── 07_gentle_grasp.py          #   步驟 7：觸覺自適應輕抓（接觸即停止加壓）
│   ├── 08_vision_teleop.py         #   步驟 8：鏡頭手勢即時模仿（OpenCV + MediaPipe）
│   ├── 09_mujoco_viewer.py         #   步驟 9：MuJoCo 3D 物理模擬視窗（虛擬 O6）
│   ├── 10_vision_mujoco_grasp.py   #   步驟 10：鏡頭手勢即時控制 MuJoCo 虛擬 O6 抓物
│   ├── 11_anti_slip_grasp.py       #   步驟 11：觸覺防滑抓取（壓力重心滑動偵測補力）
│   └── 12_digital_twin_sync.py     #   步驟 12：虛實同步數位雙生（實機 O6 <-> MuJoCo 連動）
├── docs/                           # 官方規格書、接線圖、高清簡報圖表 (figures/)
├── experiments/                    # 【階段二：性能基準量測與 CAN 分析】
│   ├── 01_step_response.py         #   6 關節階躍響應（延遲、90% 到達時間、均速、誤差）
│   ├── 02_can_sniffer.py           #   原生 CAN 封包擷取、RTT 量測與 O6 Opcode 解析
│   ├── 03_latency_breakdown.py     #   韌體速度參數與機械背隙延遲拆解實驗
│   ├── 04_plot_reports.py          #   自動產出 300 DPI 簡報圖表至 docs/figures/
│   └── data/                       #   實驗輸出 CSV 數據（作為拆解前的 Baseline）
├── notes/                          # 專題進度筆記與研究紀錄
├── requirements.txt                # Python 套件依賴清單
├── pyproject.toml                  # 套件設定檔
├── CHANGELOG.md                    # 版本更新紀錄
└── README.md
```

---

## 快速開始（Windows + CAN）

### 1. 安裝 Python 3.10 以上版本
請先確認電腦已安裝 Python 3.10+（安裝時記得勾選 **Add python.exe to PATH**）：
```powershell
py -3 --version
```

### 2. 建立虛擬環境並安裝官方 SDK
在專案根目錄（`Linker-Hand-O6/`）執行：
```powershell
py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

> 若 PowerShell 阻擋 `Activate.ps1`，可直接用 `.\.venv\Scripts\python.exe` 取代下方指令中的 `python`。

### 3. 階段一測試流程（依序執行）
確認機械手已接好電源與 USB-to-CAN 轉接器（並安裝對應的 USB-to-CAN 驅動）後：

1. **連線與狀態檢查（不會動，最安全）**：
   ```powershell
   python scripts/01_check_connection.py
   ```
2. **單指獨立測試（確認關節編號 0~5 與彎曲方向）**：
   ```powershell
   python scripts/02_test_single_finger.py --joint 2 --angle 120
   ```
3. **基本手勢展示**：
   ```powershell
   python scripts/03_demo_gestures.py
   ```
4. **互動式滑桿與鍵盤控制面板（即時調參與微調手勢）**：
   ```powershell
   python scripts/04_interactive_sliders.py
   ```
   - 支援滑桿拖曳、點選預設手勢、鍵盤 `1`~`6` 選關節 + 方向鍵微調、`Space` 歸零、`C` 複製目前角度。
5. **連續平滑軌跡展示（波浪手指 + 剪刀石頭布）**：
   ```powershell
   python scripts/05_demo_smooth_motions.py
   ```
6. **五指 10×4 即時觸覺熱力圖（GUI）**：
   ```powershell
   python scripts/06_tactile_heatmap_gui.py
   ```
7. **觸覺自適應輕抓（接觸物體即單獨停止加壓）**：
   ```powershell
   python scripts/07_gentle_grasp.py
   ```
8. **視覺手勢即時模仿（OpenCV + MediaPipe）**：
   ```powershell
   python scripts/08_vision_teleop.py
   ```
   - 支援 `--dry-run` 只開鏡頭預覽；視窗內按 `Space` 暫停/恢復同步、`H` 歸零、`Q` 安全結束。

### 4. 階段二基準量測（速度、延遲與 CAN 封包）
1. **原生 CAN 封包擷取與協定解析（不移動手指）**：
   ```powershell
   python experiments/02_can_sniffer.py
   ```
2. **6 關節階躍響應量測（延遲、速度、穩態誤差，輸出 CSV）**：
   ```powershell
   python experiments/01_step_response.py
   ```

---

## 官方資源與原生 SDK（GitHub：`linker-bot`）

- **Python SDK**：[`linker-bot/linkerbot-hand-python-sdk`](https://github.com/linker-bot/linkerbot-hand-python-sdk)
- **官方工具集（CLI / TUI / Web）**：[`linker-bot/linkerbot-hand-tools`](https://github.com/linker-bot/linkerbot-hand-tools)
- **CAN 裝置偵測工具**：[`linker-bot/can-finder-desktop`](https://github.com/linker-bot/can-finder-desktop)
- **ROS 2 驅動**：[`linker-bot/linkerbot-hand-ros2-sdk`](https://github.com/linker-bot/linkerbot-hand-ros2-sdk)
- **C++17 SDK**：[`linker-bot/linkerbot-hand-cpp-sdk`](https://github.com/linker-bot/linkerbot-hand-cpp-sdk)
- **URDF 與 MuJoCo 模擬**：[`linker-bot/linkerhand-urdf`](https://github.com/linker-bot/linkerhand-urdf)、[`linker-bot/linker-sim-mujoco`](https://github.com/linker-bot/linker-sim-mujoco)

---

## 專題階段規劃

1. **階段一：環境建置與讓手動起來（進行中）** — CAN 連線、讀取遙測、單指與基本手勢控制。
2. **階段二：基準量測（Baseline）** — 拆解前先紀錄原廠運動範圍、速度、延遲與電流／力矩曲線，並熟悉 CAN 封包格式。
3. **階段三：逆向工程拆解與分析** — 拍照紀錄拆解、盤點致動器與傳動機構，找出設計瓶頸。
4. **階段四：優化設計與驗證** — 提出機構或控制改良方案，與階段二基準數據量化對比。
