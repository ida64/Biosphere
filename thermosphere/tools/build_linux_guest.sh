#!/bin/bash
#
# Copyright (c) Atmosphère-NX
#
# This program is free software; you can redistribute it and/or modify it
# under the terms and conditions of the GNU General Public License,
# version 2, as published by the Free Software Foundation.
#
# This program is distributed in the hope it will be useful, but WITHOUT
# ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
# FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
# more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.
#
# Builds a minimal Linux for a secondary guest:
#   - a small arm64 kernel (Image) with what the guest sees (GICv2, architected timer, PSCI, PL011 earlycon,
#     DCC console), the hypervisor's mailbox (/dev/thmsbridge, see bridge/linux/thmsbridge.c) and what the
#     bridge to Horizon's network needs (netfilter's REDIRECT);
#   - an initramfs: busybox, the bridge's daemon (bridge/linux/thmsbridged.c) with iptables sending it every
#     outgoing TCP connection, and dropbear, for ssh through Horizon (port 2222 there), with the given
#     authorized_keys file.
# Then make_guest_image.py makes guest1.bin out of them.
#
# Runs in arm64 Debian, building natively, e.g.:
#   docker run --rm --platform linux/arm64 -v "$PWD/thermosphere":/thermosphere:ro -v /some/dir:/work \
#       debian:bookworm-slim bash /thermosphere/tools/build_linux_guest.sh /work /work/authorized_keys
# Outputs <dir>/Image and <dir>/initramfs.cpio.gz. The ssh host key is made once, and kept in <dir>.

set -euo pipefail

OUT=${1:?usage: build_linux_guest.sh <output directory> <authorized_keys>}
AUTHORIZED_KEYS=${2:?usage: build_linux_guest.sh <output directory> <authorized_keys>}
BRIDGE=$(cd "$(dirname "$0")/../bridge" && pwd)
LINUX_VERSION=6.6.63

apt-get update -qq >/dev/null
apt-get install -y -qq build-essential bc bison flex libssl-dev libelf-dev cpio xz-utils wget kmod \
    busybox dropbear-bin iptables >/dev/null

# Kernel

cd "$OUT"
[ -d linux-$LINUX_VERSION ] || {
    wget -q https://cdn.kernel.org/pub/linux/kernel/v6.x/linux-$LINUX_VERSION.tar.xz
    tar xf linux-$LINUX_VERSION.tar.xz
}

cd linux-$LINUX_VERSION
cp "$BRIDGE/linux/thmsbridge.c" drivers/char/thmsbridge.c
grep -q thmsbridge drivers/char/Makefile || echo 'obj-y += thmsbridge.o' >> drivers/char/Makefile

make -s tinyconfig
scripts/config \
    -e 64BIT -e SMP --set-val NR_CPUS 4 -e PRINTK -e PRINTK_TIME -e EARLY_PRINTK \
    -e TTY -e HVC_DRIVER -e HVC_DCC -e SERIAL_EARLYCON -e SERIAL_AMBA_PL011 -e SERIAL_AMBA_PL011_CONSOLE \
    -e UNIX98_PTYS \
    -e BLK_DEV_INITRD -e RD_GZIP -e BINFMT_ELF -e BINFMT_SCRIPT \
    -e DEVTMPFS -e DEVTMPFS_MOUNT -e PROC_FS -e SYSFS -e TMPFS -e SHMEM \
    -e ARM_PSCI_FW -e HOTPLUG_CPU -e POSIX_TIMERS -e FUTEX -e EPOLL -e SIGNALFD -e TIMERFD -e EVENTFD \
    -e MULTIUSER -e FILE_LOCKING -e HIGH_RES_TIMERS -e NO_HZ_IDLE -e ADVISE_SYSCALLS -e MEMBARRIER \
    -e NET -e INET -e UNIX -e NETDEVICES -e NET_CORE -e DUMMY \
    -e NETFILTER -e NF_CONNTRACK -e NF_NAT -e NETFILTER_XTABLES -e NETFILTER_XT_TARGET_REDIRECT \
    -e IP_NF_IPTABLES -e IP_NF_NAT -e IP_NF_TARGET_REDIRECT \
    -d IPV6 -d RANDOMIZE_BASE -d MODULES -d ARM64_PTR_AUTH -d ARM64_BTI -d ARM64_SVE -d ARM64_MTE
make -s olddefconfig
make -s -j"$(nproc)" Image
cp arch/arm64/boot/Image "$OUT/Image"

# Userland

ROOTFS="$OUT/rootfs"
rm -rf "$ROOTFS"
mkdir -p "$ROOTFS"/{bin,sbin,usr/bin,usr/sbin,dev,proc,sys,tmp,run,etc/dropbear,root/.ssh,var/run,var/log}

# Copies a program and the shared libraries it needs, where they are here
copy_with_libraries() {
    install -D "$1" "$ROOTFS$1"
    ldd "$1" | grep -o '/[^ ]*' | while read -r library; do
        [ -e "$ROOTFS$library" ] || install -D "$(readlink -f "$library")" "$ROOTFS$library"
    done
}

# Debian's dynamic busybox: a static glibc can't resolve names (it would load glibc's modules at run time)
copy_with_libraries /bin/busybox
for applet in $(/bin/busybox --list); do
    [ "$applet" = busybox ] || ln -sf busybox "$ROOTFS/bin/$applet"
done

gcc -O2 -Wall -Wextra -Werror -o /usr/sbin/thmsbridged "$BRIDGE/linux/thmsbridged.c" "$BRIDGE/common/bridge_core.c"
copy_with_libraries /usr/sbin/thmsbridged
copy_with_libraries /usr/sbin/dropbear
copy_with_libraries /usr/sbin/xtables-legacy-multi
ln -sf xtables-legacy-multi "$ROOTFS/usr/sbin/iptables"
XTABLES=/usr/lib/aarch64-linux-gnu/xtables
for extension in libxt_standard.so libxt_tcp.so libxt_REDIRECT.so libipt_REDIRECT.so; do
    [ -e "$XTABLES/$extension" ] && copy_with_libraries "$XTABLES/$extension"
done

[ -e "$OUT/dropbear_ed25519_host_key" ] || dropbearkey -t ed25519 -f "$OUT/dropbear_ed25519_host_key" >/dev/null
cp "$OUT/dropbear_ed25519_host_key" "$ROOTFS/etc/dropbear/"
install -m 600 "$AUTHORIZED_KEYS" "$ROOTFS/root/.ssh/authorized_keys"
chmod 700 "$ROOTFS/root" "$ROOTFS/root/.ssh"

echo 'root:x:0:0:root:/root:/bin/sh' > "$ROOTFS/etc/passwd"
echo 'root:x:0:' > "$ROOTFS/etc/group"
echo '/bin/sh' > "$ROOTFS/etc/shells"
echo 'nameserver 127.0.0.1' > "$ROOTFS/etc/resolv.conf"
echo '127.0.0.1 localhost' > "$ROOTFS/etc/hosts"
echo 'hosts: files dns' > "$ROOTFS/etc/nsswitch.conf"
echo 'switch-linux' > "$ROOTFS/etc/hostname"
echo 'export PATH=/bin:/sbin:/usr/bin:/usr/sbin PS1="\u@\h:\w# "' > "$ROOTFS/etc/profile"

cat > "$ROOTFS/init" <<'EOF'
#!/bin/sh
export PATH=/bin:/sbin:/usr/bin:/usr/sbin
mount -t proc proc /proc
mount -t sysfs sys /sys
mount -t devtmpfs dev /dev 2>/dev/null
mkdir -p /dev/pts
mount -t devpts devpts /dev/pts
hostname -F /etc/hostname

# Every connection goes out through Horizon (see thmsbridged): an interface for the default route (dummy0,
# the kernel makes it), and netfilter sending the connections to the bridge
ip link set lo up
ip addr add 10.0.2.15/24 dev dummy0
ip link set dummy0 up
ip route add default dev dummy0
iptables -t nat -A OUTPUT -p tcp ! -d 127.0.0.0/8 -j REDIRECT --to-ports 1081

thmsbridged &
dropbear -F -E -s -r /etc/dropbear/dropbear_ed25519_host_key -p 22 &

# Whatever else was added to the initramfs (another archive appended to it, say) starts here
for service in /etc/init.d/*; do
    [ -x "$service" ] && "$service" &
done

echo "[linux] userland up: $(uname -sr), $(grep -c ^processor /proc/cpuinfo) cpus"
echo "[linux] $(grep MemTotal /proc/meminfo)"
n=0
while true; do
    n=$((n + 1))
    echo "[linux] alive $n, uptime $(cut -d' ' -f1 /proc/uptime)s"
    sleep 60
done
EOF
chmod +x "$ROOTFS/init"
(cd "$ROOTFS" && find . | cpio -o -H newc 2>/dev/null | gzip -9 > "$OUT/initramfs.cpio.gz")

ls -la "$OUT/Image" "$OUT/initramfs.cpio.gz"
