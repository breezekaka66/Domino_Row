# Domino Row 專案交接

入口為根目錄「啟動骨牌.cmd」。現行面板與設定在 build/，Python 程式在 system/。照片見 [資料/照片](資料/照片/)，實機對話見 [conversion.md](資料/conversion.md)。最新簡報及講稿在簡報與講稿/，安裝包在發佈包/，舊版在 archive/。

## 2026-12-18　紅牌頂面辨識不穩（最新）

現場使用五點配對校正 `build/calibrated-1218-142444-262236.json`，控制台載入它即可，不必重新校正。紅牌漏判的原因是紅色遮罩做 7×7 閉運算時，把牌角旁一小塊低彩度灰色桌面接進輪廓，形成突起。`scene.py` 的 `_split_top` 會用彩度切掉這塊突起（`fringe`），但舊版拿切完的頂面去比對「含突起的外接矩形中心」，該中心逐幀跳動 0.7 至 6.7 px，畫面稍暗就超過 6 px 而丟棄。新版改比對輪廓面積重心，門檻收緊為 3 px，實測偏移不超過 1.3 px。另將啟用突起判斷所需的暗像素下限從 10 降到 3，以涵蓋侵蝕後只剩幾點的細突起；尺寸、四邊形、面積比和重心檢查都沒有放寬。

驗證只用影像，未啟動手臂。實機新取 40 幀時三色均為 40/40，紅牌中心跳動 0.06 mm。對 `redseq`、`current`、`after` 及新取序列加上亮度 ±4、±8 與增益 0.95、1.05 擾動，紅牌全數通過。唯一的失敗是人工再加 3×3 模糊的 1/20，實機定焦影像不會出現這種情況，故不放寬。`build/logs` 所有原圖都沒有單色多個候選。`system/fixtures/red_spur_*.png` 是 4 幀實機紅牌裁切，供新測試 `test_red_low_chroma_spur_on_field_frames` 使用，把判斷改回舊版時該測試會失敗。目前共 22 項測試和 `verify_solid.py` 通過，`build/domino.exe` 已重建。尚待處理：`after` 序列的黃牌在增益 1.05 時只有 16/20，屬於原本就有的邊界；`post_row` 的藍牌漏判是手指壓在牌上，屬於正常。新版還沒有實機搬運。

同日新增推倒功能，簡報原本設計由觀眾推倒紅牌，這是額外選項。CLI 為 `push`，控制台按鈕為「06 推倒紅牌」，程式在 `robot.push_row`、`push_settings`、`push_route` 與 `live.perform_push`。只在三塊都位於排位 4 mm 內時動作：夾爪張開，從紅牌後方 45 mm 下降到夾取高度，工具姿態為夾紅牌姿態再轉 90°（首次實測時兩指跨在牌兩側成 | | 形，現改為 = 形以前指推牌；因四分之一轉對稱會把角度折回，轉角加在折算之後），以 0.125 m/s、0.75 m/s²（首次實測嫌快，各減半）沿紅往黃推到紅牌中心前 5 mm，垂直抬升後回到開始位置，再取像回報仍站立的牌。設定檔可加 `push` 區覆寫，現用校正檔沒有該區，採用程式預設。終點上限由夾爪足跡和黃牌原位推得，至少留 2 mm。三項新測試以 RTDE 替身驗證路點、速度、夾爪輸出、未排好時拒絕及設定上限，共 25 項測試通過，`domino.exe` 已重建。轉 90° 與減速後的版本尚未實機測試。

## 2026-12-15　藍牌定位複查（優先）

已更新 system 和 build/domino.exe，操作見 system/FIELD_GUIDE.md。未實機複測。維持校正與獨立驗證封鎖。新增 audit、P 存圖、確認時留圖、同色頂側面分離。使用 Python 3.10、OpenCV 4.10，在 system 執行 `python -B -m unittest -v` 及 `python -B verify_solid.py`。後者只用模擬資料。

用 Reference/live-vlm-webui/live-vlm-webui 下的 arlab_a/camera_to_robot.py 和根目錄 config/arlab_config.json 實算。目視頂面 (1113,428) 對應 VLM 固定深度 900 mm 的 Base XY (326.547,-148.778) mm，與手動對準差 6.002 mm。骨牌當時按頂面 Z 求交得到 (313.115,-116.526) mm，差 34.562 mm。同一張對點圖內，換用輪廓中心 (1100.27,427.97) 只讓後者移動約 3.76 mm。首次搬移與後續對點屬不同時刻，不能當作同幀。VLM 原圖 picture/task_current_frame.png 三牌平放，原定位器取最大色塊重心。不可直接改回固定深度或用單點補償。現場優先保留中央、右側、排位區的直立實色牌原圖與獨立量測。

## 2026-12-13 離線更新（優先於下方舊版操作）

本次工作區為 E:\Robotics_Lab\Domino_Row。已用 Python 3.10.11、OpenCV 4.10.0、NumPy 2.2.6、ur-rtde 1.6.6 重建 build/domino.exe，build/config.json 已同步 system/config.local.json。參閱 [操作手冊](system/FIELD_GUIDE.md)。無參數預設預覽，demo --view 可離線看合成影像。cameras 測索引 0 至 4，OpenCV 在 Windows 使用 DirectShow。監看和取像在 live.py，校正在 alignment.py，日誌在 startup.py。system 內可執行 python -B -m unittest -v。

實機仍未重新驗證。舊的四點手填流程已改為 calibrate，至少四個擬合點加最後一個獨立點，儲存另一份完整設定檔（含 camera_settings、check_px、check_xy_m）。run 強制要求通過配對與獨立驗證，需指定校正檔並在畫面按 Enter，請勿繞過。按 Q 不保證立即中止當前動作。尚無可搬運的實測點，下面的單點資料保留作為歷史比對。

## 2026-12-09 實機紀錄

現場紀錄更新於 2026-12-09（台北時間）。本文供接手的 agent 在有實機與離線環境中使用。

## 先看目前狀態

- 現行系統在 [`system/`](system/)。本次實機執行與程式修改都在 `I:\Robotics_Lab\Domino_Row`。歷史工作目錄為 `E:\group_4_workspace\Domino_Row`，本次 Windows 環境找不到該路徑。換電腦時以實際開啟的工作區為準。
- 已驗證 Windows 原尺寸取像、UR3 TCP 唯讀連線、三色實況試排和自動拍照起點。實機嘗試搬移藍牌時，操作員看見下爪明顯偏離，搬移後驗證回報找不到藍牌。完整實機排牌尚未驗證成功。
- 現場已量到約 **34.6 mm 的 XY 偏差**。`system/config.local.json` 已設 `calibration.require_paired_points = true`，目前兩組校正陣列仍為空。`run` 會在開相機或連控制器前拒絕使用舊模型搬運。`preview`、`plan`、`capture` 和 `tcp` 仍可使用。下一步是收集實機校正點，保留這道檢查。
- 沒有實機時用合成圖、已有照片與 RTDE 測試替身。依使用者指示停用 VMware 模擬測試。固定 TCP、夾爪幾何和實體路徑淨空皆由現場驗證。

## 工作站與部署

| 項目 | 2026-12-09 現場實測或設定 |
| --- | --- |
| 作業環境 | Windows x64，從 `system` 目錄執行 `python -m domino_system` |
| Python 與依賴 | Python 3.10.11、OpenCV 4.10.0、NumPy 2.2.6、`ur-rtde` 1.6.6。依賴安裝入口為 `system/requirements.txt` 和 `system/requirements-robot.txt` |
| 相機 | 固定俯視 GigE，相機型號見原 VLM 紀錄 DFK 23G445。Windows 已有 The Imaging Source 驅動，OpenCV 使用 DirectShow 成功讀到索引 `0` 的 `1280×960` 三通道 BGR 影像 |
| 相機設定 | 現場 `camera.source` 為 `opencv`。本次終端 `PATH` 找不到 `gst-launch-1.0` 和 `arv-tool-0.8`。這兩個程式供 `gige` 模式使用。`opencv` 只要求影像尺寸，曝光與取像由 Windows 驅動管理 |
| 網路與手臂 | 工作站實驗網卡觀察到 `192.168.10.20/24`，UR3 位址設定為 `192.168.10.204`。RTDE Receive 實測可讀 TCP，曾回報與正常運作對應的 robot mode `7`、safety mode `1` |
| 原 VLM 參考 | 本次可讀 `I:\Robotics_Lab\Reference\live-vlm-webui\live-vlm-webui`，歷史路徑為 `E:\group_4_workspace\live-vlm-webui\live-vlm-webui`。相機管線見 `src/live_vlm_webui/gige_track.py`，舊座標模型見 `config/arlab_config.json` 和 `src/live_vlm_webui/arlab_a/camera_to_robot.py` |

`python -m domino_system` 預設讀 `system/config.local.json`，缺檔時用 `config.example.json`。`demo` 預設用範例設定。手動選設定時，`--config` 放在子命令前，例如 `python -m domino_system --config config.local.json demo`。

Windows x64 打包入口為 `system/build_windows.py`，輸出 `build/domino.exe` 與同目錄的 `build/config.json`。本次測的是 Python 原始碼入口，既有執行檔未重打包，`build/config.json` 仍是舊的 `gige` 設定且 `top_z_m` 為 `null`。重建預設會沿用 `build/config.json`。如需將現場設定一併打包，在專案根目錄明確傳 `python system/build_windows.py --config system/config.local.json`。`archive/cpp/` 與 `archive/Project3_SingleFile/` 是先前交付。部署細節見 [system/README.md](system/README.md)。

## 骨牌、手臂與座標

- 骨牌高 **61 mm**，站立頂面 **22 × 20 mm**，排距 **38 mm**。舊參考照片頂面為裸木，顏色在外圈。現場 Windows 影像中也出現顏色覆蓋頂面的牌。辨識須處理外圈與實色頂面，並排除躺平的細長輪廓。藍牌靠畫面右側時，頂面和側面可能連成同一輪廓，移往中央後曾恢復辨識。紅色 YCrCb 的 Cr 下限已從 `100` 改為 `110`，修正這次現場的黃牌誤判。
- `Base +X` 為骨牌 22 mm 邊的 `0°` 夾取方向。`allow_quarter_turn` 已開啟，姿態相差 90° 可視為等效。確認夾爪各方向的實際開口。`row` 最終為紅、黃、藍，中心依序是 `[0.310, -0.040]`、`[0.348, -0.040]`、`[0.386, -0.040]` m。暫放點是 `[0.380, 0.060]` m。規劃器檢查夾爪足跡，現場也要確認排位與搬運淨空。
- 位置以 robot Base 表示。JSON 和 `tcp` 輸出的 XYZ 用 **公尺**，示教器 `Move → Base` 的 XYZ 用 **毫米**。方向用旋轉向量 **rad**。目前工作區 X 為 `[0.08, 0.43]` m，Y 為 `[-0.22, 0.13]` m，Z 為 `[0.25, 0.400]` m。
- 夾取 Z 為 **288.99 mm**，放置 Z 為 **287.73 mm**，抬升與搬運 Z 為 **371.98 mm**，夾取參考旋轉向量為 `[2.264, -2.240, 0.041]`。站立頂面 Z 為 **306.93 mm**，由已確認 TCP 接觸尖端時讀到的桌面 245.93 mm 加 61 mm 得出。此值提供相機平面高度，像素到 Base XY 仍需現場對點。工具更動時須重查 TCP 及夾取中心。原始值見 [站立骨牌示教紀錄](system/TEACH_PENDANT.md)。
- 夾爪設定為 DO0、`true` 張開、等待 1.0 s。這是專案設定值，換接線或工具時現場核對。MOVE 路點和 TCP 檢查通過只代表軟體與控制器允許的位置，實體工具和沿途障礙的淨空需另行確認。

### 拍照起點

歷史 VLM 的 `robot.photo_pose` 為 `[0.09738, -0.20041, 0.31251, 2.225, -2.219, 0.032]`。舊版 `run` 只接受位置相差至多 2 mm、姿態相差至多 0.035 rad 的起點。現場當時停在約 `[0.22637, -0.07793, 0.35539, -2.18187, 2.16687, -0.13013]`，與示教點相差約 183 mm 和 5.15°。

現場設定已開啟 `robot.use_current_photo_pose`。採用當前 TCP 的條件包括工作區內，Z 至少比夾放高度的較大值高一塊骨牌，本設定為 **349.99 mm**。當前姿態仍需讓固定相機看見三牌。程式先垂直進入搬運高度，水平移動，放置後回到本次起點重新取像。普通設定缺少該欄位時仍使用原示教點。上述 355.39 mm 的起點已通過現場條件並在第一次搬移後返回。最新 TCP 已因後續人工對點而改變。

## 尚待完成的 XY 校正

### 已有實機證據

1. 首次錯位的實機 `run` 以舊模型把藍牌定位在 `(0.3091, -0.1096)` m，計畫搬到 `(0.3860, -0.0400)` m。操作員看見下爪在藍牌右側。搬移後報 `red: 1, yellow: 1, blue: 0`。
2. 隨後取像及人工對準測試中，未遮擋畫面裡的藍牌**頂面中心**約為像素 `(1113, 428)`。當時舊模型預測 Base XY 約 `(313.11, -116.53)` mm。操作員用示教器把空夾爪中心停在該位置正上方後，唯讀取得 Base XY `(331.6847, -145.6757)` mm、TCP Z `355.3973` mm，TCP 速度為零。實測加到舊模型的差值約為 `(+18.57, -29.15)` mm，合計約 `34.6 mm`。
3. 同張未遮擋圖的藍色檢出輪廓中心約 `(1100.27, 427.97)`，可看到側面使輪廓中心偏離頂面中心。上述約 34.6 mm 的差值直接用**目視頂面中心**做舊模型比較，足以確認現場 XY 轉換存在誤差。單一點無法決定整個工作區的尺度、旋轉和透視，請勿將該差值套成全域平移。

本次工作站 `%TEMP%` 中的 `domino-offset-9516883621c1442f9b573f57f4240623.png` 是對點前未遮擋圖，`domino-alignment-abe7ebab54ee41ef8c0936d2b1fb4c88.png` 是對準後的圖。兩張是 1280×960 原始相機影像，皆為未納入版本庫的暫存檔。換電腦後以本文的數值、合成圖與庫內照片為離線依據。

### 實機恢復後的量測

1. 確認相機固定、原生影像 1280×960、作用中 TCP 的 XY 對應空夾爪夾取中心。確認能在所需的夾取、排位與暫放區域觀測到平面標記。
2. 在與站立頂面同高的平面上取至少四個分散的角點，讓四點包住夾取、排位、暫放及夾爪足跡。`python -m domino_system preview` 點同一物理標記中心可取得 `[u, v]`。`estimated_base_xy_mm` 是目前模型的投影，可與實測比較。
3. 每一點以示教器低速對準標記的正上方，讓 TCP 與標記的 Base XY 一致，留垂直間隙並停穩。使用 `python -m domino_system tcp` 讀前兩項的 Base XY，保留公尺單位。可先拍標記再對準，避免手臂遮住標記。相機、標記與工具基準在同一對點內需保持一致。
4. 按相同順序把四組或更多實測寫入 `calibration.image_px` 和 `calibration.robot_xy_m`。`Calibration` 會以單應轉換擬合，檢查點數、凸包、奇異點和量測點誤差。實測凸包也是 `Planner` 的有效工作區，必須包含各目標的夾爪外緣。用額外一個未參與擬合的頂面點比對 XY，再用 `plan` 和 `preview` 驗證。上面的藍牌量測可作候選驗證點，前提是相機與原頂面位置未變動。
5. 確認畫面標記與實際工位相符，並先由現場以示教器檢查夾取中心、放置、TCP 高度和整段運動淨空。配對座標與實體對準確認以前，維持現有的 `run` 封鎖。

## 沒有實機時怎麼改與驗證

| 程式 | 責任 |
| --- | --- |
| `system/domino_system/__main__.py` | CLI、預覽、存圖、合成影像及控制流程入口。`plan --image` 從本機影像試排。`run` 在開始相機和手臂控制前呼叫 `validate_run` |
| `system/domino_system/camera.py` | `opencv` 和原 `gige` 取像、尺寸及連線生命週期 |
| `system/domino_system/scene.py` | 讀設定、像素投影、輪廓及姿態篩選、穩定影像。`Calibration` 優先使用成對點，沒有成對點時以 VLM 模型搭配量測高度或 900 mm 參考深度 |
| `system/domino_system/planner.py` | 固定排位、暫放搜尋、夾爪足跡、工作區與障礙檢查 |
| `system/domino_system/robot.py` | RTDE 唯讀和控制介面、拍照起點、路點、輸出時序與每步影像驗證 |

在 `system` 目錄的離線驗證命令如下。

```powershell
python -m pip install -r requirements.txt
python -B -m domino_system demo
python -B -m domino_system --config config.local.json demo
python -B -m domino_system inspect --image ../資料/照片/IMG_6147.jpeg
python -B -m domino_system inspect --image ../資料/照片/IMG_6148.jpeg
```

- `demo` 使用合成相機影像，涵蓋站立辨識、暫放規劃和重取像確認最後一排。本次以範例及現場設定都通過。`IMG_6147.jpeg` 是三塊平放的參考，`IMG_6148.jpeg` 能看見一個站立的藍牌。兩者適合用 `inspect --image` 看像素結果。`plan --image` 需要同一台相機、同一校正下的原生 1280×960 圖片，本次取像暫存未納入版本庫。`IMG_6154.jpeg` 至 `IMG_6163.jpeg` 可用來查示教與實物。
- 涉及手臂時可用 `unittest.mock` 替換 `open_camera`、`Vision.stable_scene`、`receive_connection`、`RTDEControlInterface` 和 `RTDEIOInterface` 後走 `main(['run'])`。以記錄路點的替身確認在第一個 `moveL` 或 DO 輸出前完成檢查，補驗自動與示教起點、等高水平搬運、放置後回本次起點、工作區／校正超限中止和 400 mm Z 上限。這些情境已用臨時離線測試執行，測試替身未存成獨立檔案。
- 若沒有相機或控制器，用離線結果報告可驗證範圍。合成圖、取像、試排及控制替身皆已驗證，現場仍需完成 XY 對點與實機排牌。
