import argparse
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory


SYSTEM = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description="Build the two-file Domino Row Windows package.")
    parser.add_argument("--config", type=Path, help="Settings to copy into the package as config.json.")
    parser.add_argument("--out-dir", type=Path, default=SYSTEM.parent / "build")
    args = parser.parse_args()
    if sys.platform != "win32":
        parser.error("Build this Windows package on Windows.")

    output = args.out_dir.resolve()
    output_config = output / "config.json"
    config = args.config or (output_config if output_config.is_file() else SYSTEM / "config.local.json")
    config = config.resolve(strict=True)
    with TemporaryDirectory(prefix="domino-windows-") as temporary:
        stage = Path(temporary).resolve()
        dist = stage / "dist"
        subprocess.run([
            sys.executable, "-B", "-m", "PyInstaller", "--onefile", "--noupx", "--name", "domino",
            "--log-level", "WARN", "--specpath", str(stage), "--workpath", str(stage / "work"),
            "--distpath", str(dist), "--paths", str(SYSTEM),
            "--add-data", f"{SYSTEM / 'config.example.json'}:.", str(SYSTEM / "windows_entry.py"),
        ], cwd=SYSTEM, check=True)

        exe = dist / "domino.exe"
        subprocess.run([str(exe), "demo"], cwd=dist, check=True)
        reference = SYSTEM.parent / "資料" / "照片" / "IMG_6148.jpeg"
        if reference.exists():
            subprocess.run([str(exe), "--config", str(config), "inspect", "--image",
                            str(reference)], cwd=dist, check=True)
        output.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(prefix=".domino-package-", dir=output) as publication:
            staged_exe = Path(publication) / exe.name
            staged_config = Path(publication) / output_config.name
            shutil.copyfile(exe, staged_exe)
            if config != output_config:
                shutil.copyfile(config, staged_config)
            staged_exe.replace(output / exe.name)
            if staged_config.is_file():
                staged_config.replace(output_config)
    print(f"Package files are in {output}")


if __name__ == "__main__":
    main()
