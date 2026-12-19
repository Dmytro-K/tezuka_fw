#!/bin/sh
#
# Replaces common/post-build.sh, which builds the web pages, the USB drive
# image and the Maia links that this board does not have.
set -e

COMMON_DIR="$(dirname "$0")/../common"

# overlay_tezuka as a whole brings MQTT, GPS, the classifier and the like, so
# only this file is taken from it.
install -D -m 0755 "$COMMON_DIR/overlay_tezuka/etc/init.d/S96networkcong" \
	"$TARGET_DIR/etc/init.d/S96networkcong"

# Parts of overlay_base that serve what is not in the image: the USB drive with
# the web page and QSPI updates, Wi-Fi, the USB stick eject button.
rm -f "$TARGET_DIR/etc/init.d/S45msd" "$TARGET_DIR/sbin/update.sh" \
	"$TARGET_DIR/sbin/update_frm.sh" \
	"$TARGET_DIR/etc/init.d/S99input-event-daemon" \
	"$TARGET_DIR/etc/input-event-daemon.conf"
rm -rf "$TARGET_DIR/etc/wpa_supplicant"

# Comes with the shared busybox.config, nothing uses it
rm -f "$TARGET_DIR/etc/init.d/S50crond"

# S23udc starts iiod itself, with FunctionFS and real-time priority
rm -f "$TARGET_DIR/etc/init.d/S99iiod" "$TARGET_DIR/etc/init.d/S60iiod"

# Buildroot links /etc/dropbear to /var/run; S49dropbearkeys and
# device_persistent_keys need a real directory.
rm -rf "$TARGET_DIR/etc/dropbear"
mkdir -p "$TARGET_DIR/etc/dropbear" "$TARGET_DIR/mnt/jffs2" "$TARGET_DIR/mnt/sd" \
	"$TARGET_DIR/boot" "$TARGET_DIR/opt"
ln -sf device_reboot "$TARGET_DIR/usr/sbin/pluto_reboot"

grep -q mtd2 "$TARGET_DIR/etc/fstab" ||
	echo "mtd2 /mnt/jffs2 jffs2 rw,noatime 0 0" >> "$TARGET_DIR/etc/fstab"

# S23udc reports device-fw as fw_version of the IIO context
FW_VERSION=$(cd "$COMMON_DIR" && git describe --abbrev=4 --always --tags)
UBOOT_VERSION=$(sed -n 's/^BR2_TARGET_UBOOT_VERSION="\(.*\)"/\1/p' "$BR2_CONFIG")
BR_VERSION=$(sed -n 's/^VERSION_ID=//p' "$TARGET_DIR/etc/os-release")
cat > "$TARGET_DIR/opt/VERSIONS" <<-EOF
	device-fw tezuka-$FW_VERSION
	uboot $UBOOT_VERSION
	buildroot $BR_VERSION
EOF
sed -i "s/#BUILD#/$FW_VERSION/" "$TARGET_DIR/etc/motd.plain"
