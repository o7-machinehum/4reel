#!/bin/sh
set -eu

# Read the board identity from the device tree in the image.
dtb="$TARGET_DIR/boot/rv1103g-4reel.dtb"
compatible=$(fdtget -t s "$dtb" / compatible)
model=$(fdtget -t s "$dtb" / model)
python3 - "$1" "$compatible" "$model" "$TARGET_DIR/etc/os-release" <<'PY'
import json
import sys
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

images = Path(sys.argv[1])
board = sys.argv[2].split()[0]
model = sys.argv[3]
os_release = Path(sys.argv[4]).read_text().splitlines()
os_version = next(line.removeprefix("VERSION_ID=") for line in os_release if line.startswith("VERSION_ID="))
metadata = {
    "os_version": os_version,
    "hardware_id": board,
    "model": model,
    "comment": f"Firmware for the {model} board.",
}
manifest = "".join(f"{key} = {json.dumps(value, ensure_ascii=False)}\n" for key, value in metadata.items())
archive = images / "sdcard.zip"
packed = images / "sdcard.zip.tmp"
try:
    with ZipFile(packed, mode="w", compression=ZIP_DEFLATED) as output:
        output.writestr("update.toml", manifest)
        output.write(images / "sdcard.img", arcname="sdcard.img")
    packed.replace(archive)
finally:
    packed.unlink(missing_ok=True)
PY
