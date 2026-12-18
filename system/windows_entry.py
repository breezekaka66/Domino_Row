from multiprocessing import freeze_support
from pathlib import Path
import sys
import traceback

if __name__ == "__main__":
    freeze_support()
    try:
        from domino_system.startup import launch
        code = launch(Path(sys.executable).with_name("config.json"))
    except Exception:
        traceback.print_exc()
        code = 1
    if code and len(sys.argv) == 1 and sys.stdin and sys.stdin.isatty():
        try:
            input("Startup failed. See the log above. Press Enter to exit...")
        except EOFError:
            pass
    raise SystemExit(code)
