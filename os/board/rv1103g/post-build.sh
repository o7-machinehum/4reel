#!/bin/sh
set -eu

board=$(dirname "$0")

# Record the version of the FourReel checkout in the root filesystem.
description=$(git -C "$board" describe --tags --long --abbrev=12 HEAD)
tag_and_distance=${description%-g*}
version=${tag_and_distance%-*}
if [ "${tag_and_distance##*-}" != 0 ]; then
	version="$version-rc-${description##*-g}"
fi
printf '%s\n' "$version" > "$1/etc/os-version"

support/scripts/genimage.sh -c "$board/norflash.cfg"
install -D -m 0644 "$BINARIES_DIR/norflash.img" "$1/boot/norflash.img"
