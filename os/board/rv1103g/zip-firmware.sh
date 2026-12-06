#!/bin/sh
set -eu

# Package the generated SD image for both local and cloud firmware updates.
python3 - "$1" <<'PY'
import sys
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

images = Path(sys.argv[1])
archive = images / "sdcard.zip"
packed = images / "sdcard.zip.tmp"
try:
    with ZipFile(packed, mode="w", compression=ZIP_DEFLATED) as output:
        output.write(images / "sdcard.img", arcname="sdcard.img")
    packed.replace(archive)
finally:
    packed.unlink(missing_ok=True)
PY
