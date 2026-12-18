"""Double click on Windows. Keep build/ and system/ together."""
import sys
import traceback
from pathlib import Path

base = Path(__file__).resolve().parent
sys.path.insert(0, str(base.parent / "system"))
sys.dont_write_bytecode = True
try:
    from domino_system.panel import launch
    launch(base)
except Exception:
    import ctypes
    ctypes.windll.user32.MessageBoxW(None, (
        "請確認 build 和 system 資料夾放在一起，並使用已安裝套件的 Python 3.10。\n"
        f"{sys.executable}\n\n{traceback.format_exc()}"), "骨牌控制台啟動失敗", 16)
    raise
