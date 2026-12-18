# UR3 三色骨牌

雙擊根目錄的 **[啟動骨牌.cmd](啟動骨牌.cmd)** 開啟 Python 中文控制台。沒接設備時可選「離線示範」。現場操作請看 [20 分鐘速查](build/實機20分鐘速查.md)。

Windows 獨立版請到 [GitHub Releases](https://github.com/breezekaka66/Domino_Row/releases/latest) 下載 Windows-x64 ZIP，完整解壓後雙擊 `domino.exe` 開啟相機預覽。請保留同目錄的 `config.json`。實機搬運及推牌前需在現場完成校正與確認。

## 常用檔案

- [期末簡報](簡報與講稿/UR3三色骨牌_期末簡報.pdf)、[四人逐頁講稿](簡報與講稿/UR3三色骨牌_期末四人逐頁講稿.pdf) 與 [實機展示影片](https://youtube.com/shorts/mRzAuUbFmzc)。
- [原始照片](資料/照片/) 和 [示教紀錄](system/TEACH_PENDANT.md) 可用於比對現場位置。
- [完整操作手冊](build/FIELD_GUIDE.md) 說明相機、校正及定位誤差檢查。換機或重新開啟控制台時，請核對相機和校正檔。

## 目錄

| 資料夾 | 內容 |
|---|---|
| [build](build/) | 控制台入口、預設設定與現場手冊 |
| [system](system/README.md) | Python 原始碼、依賴、測試與打包工具 |
| [archive](archive/) | 舊 C++ 專案、舊版壓縮檔與備份，供查閱 |

複製中文控制台到其他電腦時，請保留同層的 `build` 與 `system`。控制台需要 Python、Tkinter、OpenCV 和 NumPy，連接 UR3 另需 ur-rtde。
