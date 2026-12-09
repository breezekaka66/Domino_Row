from multiprocessing import freeze_support
from pathlib import Path
import sys

from domino_system.__main__ import main


if __name__ == "__main__":
    freeze_support()
    config = Path(sys.executable).with_name("config.json")
    raise SystemExit(main(sys.argv[1:] or ["--help"], default_config=config))
