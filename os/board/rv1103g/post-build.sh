#!/bin/sh
set -eu

board=$(dirname "$0")
support/scripts/genimage.sh -c "$board/norflash.cfg"
install -D -m 0644 "$BINARIES_DIR/norflash.img" "$1/boot/norflash.img"
