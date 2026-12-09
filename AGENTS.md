# Domino Row 專案交接

以 `E:\group_4_workspace\Domino_Row` 為主要實作目錄。現行程式在 `system/`，可部署至原 ARLab VLM 工作站。Windows x64 可用 `system/build_windows.py` 打包成 `build/domino.exe` 和 `build/config.json`。部署與驗證見 `system/README.md`。Windows C++ 及 Project#3 單檔版是先前的交付形式。

取像沿用 VLM 的 GigE 設定與 1280×960 校正參考，實測骨牌高 61 mm、頂面 22×20 mm。照片中的站立骨牌頂部是裸木，顏色在外圈。辨識需保留外圈並排除躺平骨牌的細長輪廓。頂面接近正方形，夾取規劃允許以 90° 為週期比較姿態。實機前要核對站立頂面基座 Z、夾取與放置高度及夾爪開口。

`IMG_6147.jpeg`、`IMG_6148.jpeg` 是參考照片。前者三塊平放，後者一塊藍牌站立，其餘未形成三色站立場景。可用 `inspect --image` 查看像素結果。基座試排用同一台 GigE 相機拍攝的原尺寸圖片。

`IMG_6154.jpeg` 至 `IMG_6163.jpeg` 是示教器及現場照片，原始讀值見 [站立骨牌示教紀錄](system/TEACH_PENDANT.md)。`system/config.local.json` 以 `Base +X` 為骨牌 22 mm 邊的 `0°` 基準，夾取 Z 為 288.99 mm，放置 Z 為 287.73 mm，抬升與搬運 Z 為 371.98 mm。程式路點的工作區 Z 上限為 400 mm，拍照姿態沿用 VLM。

夾爪尖端碰平台時，畫面讀到的作用中 TCP 基座 Z 為 245.93 mm。請核對當時的 TCP 是否位於接觸尖端，若兩點重合，站立骨牌頂面 Z 才可填 `0.30693 m`。亦可用至少四組頂面同高的像素及基座 XY 完成校正。實機前需確認 UR3 IP、座標校正及整段水平搬運路徑的淨空。

先用合成圖片、實照與測試替身驗證。Python 離線測試已涵蓋辨識、排位、RTDE 指令順序與 400 mm Z 上限。依使用者指示停用 VMware 模擬測試。原始照片與現有 Windows 建置產物一併納入版本庫。原始 VLM 參考在 `E:\group_4_workspace\live-vlm-webui\live-vlm-webui`。
