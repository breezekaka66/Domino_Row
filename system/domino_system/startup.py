"""Keep diagnostics even if the console belongs to Explorer."""
from contextlib import redirect_stdout, redirect_stderr
from datetime import datetime
from pathlib import Path
import os
import sys
import tempfile
import traceback


class Tee:
    def __init__(self, stream, log):
        self.stream, self.log = stream, log

    def write(self, data):
        self.log.write(data)
        self.log.flush()
        if self.stream:
            try:
                self.stream.write(data)
            except UnicodeEncodeError:
                self.stream.write(data.encode(self.stream.encoding, "replace").decode(self.stream.encoding))
            self.stream.flush()
        return len(data)

    def flush(self):
        self.log.flush()
        if self.stream:
            self.stream.flush()


def launch(default_config=None):
    base = default_config.parent if default_config else Path(__file__).resolve().parents[1]
    name = datetime.now().strftime("domino-%Y%m%d-%H%M%S-%f.log")
    for folder in (base / "logs", Path(tempfile.gettempdir()) / "DominoRow"):
        try:
            folder.mkdir(exist_ok=True)
            log = (folder / name).open("x", encoding="utf-8")
            break
        except OSError:
            continue
    else:
        print("Cannot open a log file. Check directory permissions.", file=sys.stderr)
        return 1
    with log, redirect_stdout(Tee(sys.stdout, log)), redirect_stderr(Tee(sys.stderr, log)):
        print("Log:", log.name)
        try:
            from .__main__ import main
            return main(sys.argv[1:] or ["preview"], default_config=default_config)
        except KeyboardInterrupt:
            print("Interrupted.")
            return 130
        except Exception:
            traceback.print_exc()
            return 1
