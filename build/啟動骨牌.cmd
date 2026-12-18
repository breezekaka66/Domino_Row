@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
py -3.10 -B -c "import tkinter,cv2,numpy" >nul 2>&1
if not errorlevel 1 (
    start "" pyw.exe -3.10 -B "%~dp0骨牌控制台.pyw"
    exit /b
)
python -B -c "import tkinter,cv2,numpy" >nul 2>&1
if not errorlevel 1 (
    python -B "%~dp0骨牌控制台.pyw"
    exit /b
)
echo 未找到可用的 Python、Tkinter、OpenCV 或 NumPy。
echo 安裝 Python 3.10 並勾選 Tcl/Tk 後，在這個資料夾執行
echo py -3.10 -m pip install -r ../system/requirements-robot.txt
pause
