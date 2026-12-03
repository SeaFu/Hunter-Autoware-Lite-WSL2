# Hunter Online GUI

以 PyQt5 整合 Hunter、VLP-16 與 Autoware.AI 的即時建圖、定位、Waypoint 路徑導航及 ROS Bag 錄製介面。適用於 Windows 11 / WSL2 Ubuntu 18.04 / ROS Melodic 環境。

## 執行環境

- ROS Melodic（含 RViz、ROS CLI、Velodyne Driver）。
- Autoware.AI：已編譯且具有 `install/setup.bash`，包含 NDT、PCD、Twist Filter 及 Autoware 訊息套件。
- Hunter ROS workspace：已編譯至 `~/hunter_ws/devel/setup.bash`，包含 Hunter Driver 與訊息套件。
- Python 3 + PyQt5（GUI）、Python 2 + NumPy / ROS Python 套件（ROS Melodic 節點）。
- WSL2 已能使用 CAN 介面 `can0`，且 VLP-16 UDP 點雲可傳入 WSL2。

若尚未安裝 GUI 的 Python 套件，可在 Ubuntu 18.04 安裝：

```bash
sudo apt install python3-pyqt5 python-numpy
```

## 啟動

將本資料夾放至 WSL2（例如 `~/hunter_online_gui`）：

```bash
cd ~/hunter_online_gui
bash start_hunter_online_gui.sh
```

在 01 分頁選擇實際 Autoware 工作空間、PCD 地圖與軌跡輸出目錄，設定 LiDAR 安裝外參。GUI 自動保存上次設定；不需要修改原始碼來設定路徑。

## 操作流程

| 分頁 | 操作 |
|---|---|
| 00 設備總覽 | 啟動 CAN、ROS Master、Hunter Driver、VLP-16 Driver |
| 01 專案 / TF | 選擇工作空間、地圖及輸出目錄，套用 TF |
| 02 NDT 建圖 | 使用即時點雲建圖、儲存 PCD |
| 03 NDT 定位 | 載入地圖、啟動定位、設定導航行為參數、開始錄製並同步預檢、停止並整理彩色 Waypoint CSV |
| 04 Waypoint / 路徑測試 | 選擇彩色 CSV，按「只讀載入彩色 Waypoint CSV（不啟動車輛）」確認 RViz，再開始或停止自主導航 |
| 05 ROS Bag | 選擇 Topics 並錄製／停止 Bag |

新版彩色 Waypoint CSV 內含完整導航參數，04 載入時會自動恢復錄製設定。舊版 CSV 可預覽，正式導航前請使用 03 設定及 04 重新預檢，產生包含完整參數的新檔。

## 檔案結構

- `hunter_online_gui.py`：GUI 主程式。
- `start_hunter_online_gui.sh`：啟動腳本。
- 其他 `*.py`：GUI 共用模組、ROS 節點、導航控制、預檢、CSV 處理與點雲處理。
- `*.rviz`：設備、建圖、定位及導航視覺化設定。
- `launch/`：Hunter Driver TF 與 Pure Pursuit/Twist Filter 啟動設定。
- `trajectories/`、`bags/`：錄製時自動建立，不需隨原始碼上傳。

實車導航須由操作員現場監控，先確認實體急停、遙控接管、底盤失聯停車及定位可靠性；GUI STOP 不取代硬體急停。本工具為研究及隔離場地測試用途。
