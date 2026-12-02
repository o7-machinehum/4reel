#!/bin/sh
set -eu
set -o pipefail

log() {
	logger -t norflash "$@" || true
}

fail() {
	echo "$1" >&2
	log -p user.err "$1"
	exit "${2:-1}"
}

case "$#:${1-}" in
	0:|1:--first-boot) ;;
	*) fail "Usage: update_norflash.sh [--first-boot]" 2 ;;
esac

mountpoint -q /boot || fail "The SD card boot partition must be mounted at /boot."
exec 9</boot
flock -n 9 || fail "Could not lock /boot for the NOR update."

image=/boot/norflash.img
flash=/dev/mtd0
if [ ! -f "$image" ]; then
	[ "$#" -eq 1 ] && exit 0
	fail "Place norflash.img in /boot first."
fi

size=$(wc -c < "$image") || fail "Could not read the size of $image."
type=$(cat /sys/class/mtd/mtd0/type) || fail "Could not read the flash type."
capacity=$(cat /sys/class/mtd/mtd0/size) || fail "Could not read the flash size."
if [ "$type" != nor ] || [ "$size" -le 4096 ] || [ "$size" -gt "$capacity" ]; then
	fail "NOR flash or image size check failed."
fi

result="NOR already matched the image."
if ! head -c "$size" "$flash" | cmp -s "$image" -; then
	if [ "$#" -eq 1 ]; then
		programmed=$(LC_ALL=C tr -d '\377' < "$flash" | wc -c) ||
			fail "Could not check whether NOR is blank."
		if [ "$programmed" -ne 0 ]; then
			log "NOR contains different data. Skipping the automatic update."
			exit 0
		fi
	fi
	log "Writing $image to $flash."
	# flashcp verifies the complete image before returning success.
	output=$(flashcp "$image" "$flash" 2>&1) ||
		fail "NOR write or verification failed. $output"
	result="NOR write verified."
fi

rm "$image" && sync || fail "$result Could not finish removing $image."
log "$result Removed $image."
