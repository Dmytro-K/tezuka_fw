#!/bin/bash
#
# Boots the plutodirect SD card images in QEMU, U-Boot included, and checks
# that the board stays reachable: DHCP and static address, cable unplugged,
# services restarted, reboot. QEMU has no PL and no AD9361, so both are removed
# from the device tree first.
#
#   test/qemu-net.sh [images directory] [work directory]
#
# Needs qemu-system-arm, sshpass, socat, mtools, dosfstools, sfdisk, fdtput.
# shellcheck disable=SC2016  # the board expands the quoted commands
set -euo pipefail

BOARD_DIR=$(cd "$(dirname "$0")/.." && pwd)
TOP=$(cd "$BOARD_DIR/../../.." && pwd)
IMAGES=$(realpath "${1:-$TOP/output/plutodirect/images}")
WORK=${2:-$TOP/build/plutodirect-qemu}
PORT=${PORT:-2322}
PATH=$PATH:/usr/sbin:/sbin
SSHPASS=$(sed -n 's/^BR2_TARGET_GENERIC_ROOT_PASSWD="\(.*\)"/\1/p' \
	"$TOP/configs/plutodirect_defconfig")
export SSHPASS

mkdir -p "$WORK"
cd "$WORK"
rm -f sd.img flash.img qemu.dtb mon.sock

cp "$IMAGES/sdimg/devicetree.dtb" qemu.dtb
chmod u+w qemu.dtb
GEM=/axi/ethernet@e000b000
fdtput -r qemu.dtb /pl-axi /__symbols__ /axi/spi@e0006000/ad9361-phy@0 \
	$GEM/mdio/gmiitorgmii@8
fdtput -d qemu.dtb $GEM gmii2rgmii-phy-handle
fdtput -t s qemu.dtb $GEM/mdio/ethernet-phy@1 compatible ethernet-phy-ieee802.3-c22
fdtput -t x qemu.dtb $GEM/mdio/ethernet-phy@1 reg 7

truncate -s 64M sd.img
printf '2048,,c,*\n' | sfdisk -q sd.img
mkfs.vfat -F 32 --offset 2048 sd.img 64512 > /dev/null
export MTOOLS_SKIP_CHECK=1
mcopy -i sd.img@@1M "$IMAGES"/sdimg/{uImage,uramdisk.image.xz,uEnv.txt} ::/
mcopy -i sd.img@@1M qemu.dtb ::/devicetree.dtb
# U-Boot loads a bitstream, QEMU ignores it
mcopy -i sd.img@@1M "$IMAGES/sdimg/uEnv.txt" ::/system_top.bin
head -c 16M /dev/zero | tr '\0' '\377' > flash.img

qemu-system-arm -M xilinx-zynq-a9,boot-mode=sd -smp 2 -m 1024 -display none \
	-monitor unix:mon.sock,server,nowait -serial null -serial file:console.log \
	-device loader,file="$IMAGES/u-boot",cpu-num=0 \
	-drive file=sd.img,if=sd,format=raw -drive file=flash.img,if=mtd,format=raw \
	-nic user,id=net0,hostfwd=tcp:127.0.0.1:"$PORT"-:22 > qemu.log 2>&1 &
QEMU=$!
trap 'kill $QEMU 2>/dev/null || true' EXIT

board() {
	timeout 60 sshpass -e ssh -F /dev/null -o StrictHostKeyChecking=no \
		-o UserKnownHostsFile=/dev/null -o PubkeyAuthentication=no \
		-o LogLevel=ERROR -o ConnectTimeout=8 -p "$PORT" root@127.0.0.1 "$@"
}

wait_board() {
	for _ in $(seq 40); do
		board true 2> /dev/null && return
		sleep 3
	done
	echo "the board does not answer, see $WORK/console.log" >&2
	exit 1
}

# longer than the 5 s after which ifplugd reports the link as lost
replug() {
	(echo "set_link net0 off"; sleep 10; echo "set_link net0 on"; sleep 1) |
		socat -t 15 - UNIX-CONNECT:mon.sock > /dev/null
	sleep 15
}

reboot_board() {
	board 'echo > /tmp/before-reboot; (sleep 1; reboot) > /dev/null 2>&1 &'
	sleep 10
	wait_board
	board '[ ! -e /tmp/before-reboot ]' || { echo "FAIL reboot"; exit 1; }
}

FAILED=0
# check <what>: eth0 has the address, dhcp: and its client runs
check() {
	if board 'ip -o -4 addr show eth0 | grep -q "inet 10\.0\.2\.15/24" &&
		ip route | grep -q "^default via 10\.0\.2\.2" &&
		pgrep ifplugd > /dev/null &&
		{ [ -n "$(fw_printenv -n ipaddr_eth 2>/dev/null)" ] || pgrep udhcpc > /dev/null; }'; then
		echo "PASS $1"
	else
		echo "FAIL $1"
		FAILED=1
		# the next checks need the network back
		kill -0 $QEMU
		echo "system_reset" | socat - UNIX-CONNECT:mon.sock > /dev/null
		sleep 10
		wait_board
	fi
}

wait_board
check "dhcp"
board '/etc/init.d/S41ifplugd restart' > /dev/null || true
sleep 8
check "dhcp, ifplugd restarted"
replug
check "dhcp, cable replugged"
board '/etc/init.d/S40network restart' > /dev/null 2>&1 || true
sleep 12
check "dhcp, S40network restarted"

board 'fw_setenv ipaddr_eth 10.0.2.15 && fw_setenv gateway_eth 10.0.2.2'
reboot_board
check "static"
board '/etc/init.d/S41ifplugd restart' > /dev/null || true
sleep 8
check "static, ifplugd restarted"
replug
check "static, cable replugged"

board 'for s in iiod iqnetd avahi-daemon dropbear; do
	pgrep $s > /dev/null && echo "PASS $s runs" || { echo "FAIL $s"; exit 1; }
done
grep -q " /boot vfat " /proc/mounts && grep -q " /mnt/jffs2 " /proc/mounts &&
	echo "PASS /boot and jffs2 mounted" || { echo "FAIL mounts"; exit 1; }' || FAILED=1
exit $FAILED
