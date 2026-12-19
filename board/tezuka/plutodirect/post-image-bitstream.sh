#!/bin/sh
#
# Runs before common/prepost-image.sh, which converts images/system_top.bit.
#
# Not left to the board-fpga package: Buildroot copies a local package once,
# so a newer pluto_direct.xsa would not reach an existing output directory.
set -e

BIN_DIR="$1"
BOARD_DIR="$2"
XSA="$BOARD_DIR/bitstream/pluto_direct.xsa"

if [ ! -f "$XSA" ]; then
	echo "ERROR: $XSA is missing, build it with \"make firmware\" in pluto-direct" >&2
	exit 1
fi
unzip -p "$XSA" system_top.bit > "$BIN_DIR/system_top.bit"
