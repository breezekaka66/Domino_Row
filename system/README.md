# Domino Row Python 系統

這是給 ARLab VLM 工作站使用的三色骨牌排列系統。取像、座標轉換、排列規劃和 UR3 控制各自放在獨立的 Python 模組。固定的紅、黃、藍順序由本機視覺和規劃器完成。將整個 `system` 目錄複製到工作站即可帶走程式和設定，不需匯入其他專案。

## Windows x64 執行檔

請先讀 [現場操作與校正](FIELD_GUIDE.md)。雙擊預設為 preview。Python 入口在 system 目錄使用 `python -m domino_system` 取代手冊中的 `.\domino.exe`。離線測試使用 `python -B -m unittest -v`。

把 `build/domino.exe` 和 `build/config.json` 放到 Windows x64 工作站的同一個目錄。執行檔內含 Python、OpenCV、NumPy 及 UR RTDE。程式會從執行檔旁讀取 `config.json`，也可用 `--config` 指定路徑。

```powershell
.\domino.exe demo
.\domino.exe preview
.\domino.exe plan
```

`demo` 使用內建範例設定和合成圖，可離線試跑。現場使用 Windows DirectShow。只有選擇 gige 後端時需要 Aravis 和 GStreamer。實機執行需以 calibrate 產生校正檔，詳見操作手冊。

在 Windows x64 從專案根目錄重建執行檔。

```powershell
python -m pip install -r system/requirements-robot.txt PyInstaller==6.22.3
python system/build_windows.py
```

首次打包會以 `system/config.local.json` 建立 `build/config.json`。重建時會沿用 `build/config.json`，也可用 `--config` 指定要複製的設定。

## 安裝與離線試跑

在 VLM 工作站既有的 Python 3.10 以上環境中進入 `system` 目錄，執行以下命令。與機器人連線時安裝 `requirements-robot.txt`，其中包含影像與 RTDE 依賴。

```bash
python -m pip install -r requirements.txt
python -m domino_system demo
```

`demo` 用彩色外圈與木色頂面的合成影像測試辨識、紅黃互換時的暫放規劃，以及排列完成後的影像驗證。

`inspect` 可檢查不同尺寸或角度的參考照片，只輸出像素位置。實測 `IMG_6147.jpeg` 的三塊皆為平放。`IMG_6148.jpeg` 找到一塊站立的藍牌，黃牌平放，紅牌大部分在畫面外。執行下列命令時，請指定你手邊的照片路徑。

```bash
python -m domino_system inspect --image ../資料/照片/IMG_6148.jpeg
```

使用 VLM 工作站拍到的原尺寸畫面時，可用相機的同一組校正資料做試排。試排會列出基座 XY、頂面邊的角度和搬移順序。

```bash
python -m domino_system capture --output standing-dominoes.png
python -m domino_system plan --image standing-dominoes.png
```

## 相機與機器人設定

站立骨牌的示教原始讀值與待確認項目見 [站立骨牌示教紀錄](TEACH_PENDANT.md)。`config.local.json` 已帶入站立夾放姿態、基準角度 `0°`、抬升與搬運高度 `0.37198 m`，以及程式工作區 Z 上限 `0.400 m`。使用這組設定時，現場應確認相機校正及整段搬運路徑的淨空。

- 範例設定沿用原工作站的 Aravis/GStreamer、1280×960、BayerGB8、連續取像和曝光設定。需要用到 `arv-tool-0.8`、`gst-launch-1.0` 與 `aravissrc`、`bayer2rgb`、`videoconvert`、`fdsink`。只有一台 GigE 相機時可自動選擇，多台時在 `camera.address` 填指定相機。已有 OpenCV 可直接開啟的攝影機可改用 `camera.source: "opencv"`，再設定 `camera.index`。
- 先以 `preview` 核對畫面。點一下可讀出像素、YCrCb 和 HSV 值，用於校正與調整顏色門檻。辨識會搭配 VLM 的色彩門檻與彩色外圈，取木色端面的中心。預設 VLM 900 mm 深度可先用於預覽、試排。實際搬牌須用 calibrate 量至少四個擬合點與一個獨立點。單填 top_z_m 或修改 require_paired_points 無法解除封鎖。
- 目前預設高 **61 mm**、頂面 **22 × 20 mm**，中心排距 **38 mm**。頂面接近正方形，預設 `domino.allow_quarter_turn` 允許沿任一組平行邊夾取，規劃時用較大的外形估算淨空。用原夾爪確認這兩個方向的開口。排位及暫放點須位於相機可見區與設定的工作範圍。
- `robot.ip` 填當前工作站的 UR3 位址。`tcp` 可讀取目前的 TCP。`config.local.json` 的 `robot.use_current_photo_pose` 已開啟，固定相機工作站可從工作區內、夾爪空載且高於夾放點至少一塊骨牌的姿態開始。原示教拍照點也可使用。採用目前姿態時，`run` 先升到搬運高度，再水平移動。每次搬移後回到本次起點取像驗證。第一次搬移前程式會檢查所有路點，整段路徑的實體淨空由現場確認。關閉該設定時，從 `robot.photo_pose` 示教點開始。`Ctrl+C` 可中斷後續動作，需要立即停止時以示教器為準。

```bash
python -m pip install -r requirements-robot.txt
python -m domino_system preview
python -m domino_system tcp
python -m domino_system calibrate --output calibrated.json
python -m domino_system --config calibrated.json plan
python -m domino_system --config calibrated.json run
```

`camera.py` 處理取像，`scene.py` 處理座標轉換與站立頂面辨識，`planner.py` 處理骨牌定位後的排位與障礙，`robot.py` 以 RTDE 執行與驗證動作。各模組與資料都在這個目錄內。
