#!/bin/sh
set -eu

board=$(dirname "$0")

# Write the rkl-os release information for this FourReel checkout.
description=$(git -C "$board" describe --tags --long --abbrev=12 HEAD)
tag_and_distance=${description%-g*}
version=${tag_and_distance%-*}
if [ "${tag_and_distance##*-}" != 0 ]; then
	version="$version-rc-${description##*-g}"
fi
case "$version" in
	''|*[!a-zA-Z0-9._~^+-]*)
		printf 'Invalid VERSION_ID for /etc/os-release: %s\n' "$version" >&2
		exit 1
		;;
esac
cat > "$1/usr/lib/os-release" <<EOF
NAME=rkl-os
VERSION="$version"
ID=rkl-os
VERSION_ID=$version
PRETTY_NAME="rkl-os $version"
EOF

support/scripts/genimage.sh -c "$board/norflash.cfg"
install -D -m 0644 "$BINARIES_DIR/norflash.img" "$1/boot/norflash.img"
