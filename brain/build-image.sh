#!/bin/bash
# Operate only on a new regular file and associated loop device on a Linux ARM64 host.
set -euo pipefail
[[ "$(uname -sm)" = "Linux aarch64" && "$(id -u)" = 0 ]] || { echo 'Use an ARM64 Linux runner as root.'; exit 1; }
cd "$(dirname "$0")/.."
export LC_ALL=C
url=https://download.libre.computer/v1/os/debian/13/20261214-084504/debian-13-base-arm64%2Baml-s905x-cc.img.xz
checksum=14ae7a03e3d82ba7fd2a8f0ca16b4a5ec14532df993a9b9a590e1c07a5a2b65f
scratch=$(mktemp -d)
root=$scratch/root
img=$scratch/root.img
loop=
cleanup() {
    set +e
    if mountpoint -q "$root"; then umount -R "$root" || return; fi
    if [[ -n "$loop" ]]; then losetup -d "$loop"; fi
    rm -rf "$scratch"
}
trap cleanup EXIT
mkdir -p "$root" dist
curl -fLSs --retry 3 "$url" | xz -dc > "$img"
echo "$checksum  $img" | sha256sum -c -
# Keep all AML firmware at vendor offsets. This digest has a DOS ESP and final Linux partition.
python3 - "$img" <<'PY'
import struct, sys
with open(sys.argv[1], "r+b") as f:
    record=f.read(512)
    assert record[510:]==b"\x55\xaa"
    assert record[450]==0xef and record[466]==0x83 and record[482]==record[498]==0
    start=struct.unpack_from("<I",record,470)[0]
    assert start==1079296
    size=5*1024**3
    f.truncate(size)
    f.seek(474)
    f.write(struct.pack("<I",size//512-start))
PY
loop=$(losetup --find --partscan --show "$img")
udevadm settle
esp=${loop}p1
rootfs=${loop}p2
[[ "$(blkid -o value -s TYPE "$esp")" = vfat ]]
fstype=$(blkid -o value -s TYPE "$rootfs")
case "$fstype" in
  ext4)
    e2fsck -pf "$rootfs" || [[ $? = 1 ]]
    resize2fs "$rootfs"
    mount "$rootfs" "$root"
    ;;
  btrfs)
    mount "$rootfs" "$root"
    btrfs filesystem resize max "$root"
    ;;
  *) echo "Unknown root format $fstype"; exit 1;;
esac
chroot "$root" grep -q '^VERSION_CODENAME=trixie' /etc/os-release
mkdir -p "$root/boot/efi"
# Preserve original labels/UUIDs if used by the board's boot chain.
mount "$esp" "$root/boot/efi"
if ! grep -Eq '^[^#]+[[:space:]]/boot/efi[[:space:]]' "$root/etc/fstab"; then
    echo "UUID=$(blkid -s UUID -o value "$esp") /boot/efi vfat defaults,umask=0077 0 2" >> "$root/etc/fstab"
fi
echo 'Run python -m brain.provision hm --card <this volume> or use fb. Keep the pairing card private.' > "$root/boot/efi/ROBOT.TXT"
# A foreground service or nested host mount must never be inherited by an image.
mount --bind /dev "$root/dev"
mount -t proc proc "$root/proc"
mount -t sysfs -o ro sys "$root/sys"
rm -f "$root/etc/resolv.conf"
cp -L /etc/resolv.conf "$root/etc/resolv.conf"
if [[ -e "$root/usr/sbin/policy-rc.d" ]]; then mv "$root/usr/sbin/policy-rc.d" "$scratch/policy"; fi
printf '#!/bin/sh\nexit 101\n' > "$root/usr/sbin/policy-rc.d"
chmod +x "$root/usr/sbin/policy-rc.d"
chroot "$root" /bin/bash -e <<'SETUP'
export DEBIAN_FRONTEND=noninteractive
# Install from signed Debian indexes only. Restore the vendor's apt configuration afterwards.
cat > /etc/apt/sources.list.d/robot.list <<'APT'
deb https://deb.debian.org/debian trixie main non-free-firmware
deb https://deb.debian.org/debian-security trixie-security main non-free-firmware
APT
if [[ ! -s /etc/ssl/certs/ca-certificates.crt ]]; then sed -i 's@https:@http:@g' /etc/apt/sources.list.d/robot.list; fi
apt_args=(-o Dir::Etc::sourcelist=sources.list.d/robot.list -o Dir::Etc::sourceparts=- -o Acquire::Retries=3)
apt-get "${apt_args[@]}" update
apt-get "${apt_args[@]}" install -y --no-install-recommends ca-certificates python3-fastapi python3-uvicorn python3-websockets python3-serial network-manager avahi-daemon openssh-server firmware-ath9k-htc dnsmasq-base iw wpasupplicant nftables wireless-regdb fswebcam
apt-get clean
rm -rf /var/lib/apt/lists/* /etc/apt/sources.list.d/robot.list
useradd --system --user-group --home-dir /var/lib/robot-center --shell /usr/sbin/nologin robotcenter
install -d -o robotcenter -g robotcenter -m 700 /var/lib/robot-center
useradd --create-home --shell /bin/bash --groups adm robotadmin
passwd -l root
rm -f /etc/ssh/ssh_host_* /etc/machine-id /var/lib/dbus/machine-id /var/lib/systemd/random-seed
touch /etc/machine-id
mkdir -p /etc/ssh/sshd_config.d /etc/systemd/system/ssh.service.d /var/lib/dbus
ln -s /etc/machine-id /var/lib/dbus/machine-id
cat > /etc/ssh/sshd_config.d/00-robot.conf <<'SSH'
PermitRootLogin no
PasswordAuthentication no
KbdInteractiveAuthentication no
AllowUsers robotadmin
AuthorizedKeysFile /etc/ssh/robot_authorized_keys
SSH
printf '[Unit]\nAfter=robot-seed.service\n[Service]\nExecStartPre=\nExecStartPre=/usr/bin/ssh-keygen -A\nExecStartPre=/usr/sbin/sshd -t\n' >/etc/systemd/system/ssh.service.d/keys.conf
echo 'LANG=C.UTF-8' > /etc/locale.conf
ln -sf /usr/share/zoneinfo/Etc/UTC /etc/localtime
ln -sf /run/NetworkManager/resolv.conf /etc/resolv.conf
mkdir -p /etc/NetworkManager/system-connections /etc/NetworkManager/conf.d
printf '[main]\ndns=default\nrc-manager=symlink\n[ifupdown]\nmanaged=true\n' > /etc/NetworkManager/conf.d/99-robot.conf
# Fresh units, no copied credentials. Ensure an empty card has no default robot or Wi-Fi secrets.
rm -f /etc/NetworkManager/system-connections/* /etc/netplan/*.yaml
SETUP
rm "$root/usr/sbin/policy-rc.d"
if [[ -f "$scratch/policy" ]]; then mv "$scratch/policy" "$root/usr/sbin/policy-rc.d"; fi
dest=$root/opt/robot-center
mkdir -p "$dest"/{brain,center,robots/{hm,fb},web/public}
cp brain/{__init__,api,bootstrap,controller,motion,provision,sensors,servo}.py "$dest/brain/"
cp -R brain/static "$dest/brain/"
cp center/{__init__,gait}.py "$dest/center/"
cp -R web/public/ui "$dest/web/public/"
for robot in hm fb; do cp "robots/$robot/profile.json" "$dest/robots/$robot/"; done
cp brain/systemd/* "$root/etc/systemd/system/"
systemctl --root="$root" mask systemd-firstboot.service systemd-networkd.service systemd-networkd.socket systemd-networkd-wait-online.service
systemctl --root="$root" enable NetworkManager.service avahi-daemon.service ssh.service robot-seed.service robot-wifi.timer robot-wifi.path robot-center.service robot-poweroff.path
systemctl --root="$root" list-unit-files --state=enabled --no-pager
cat "$root/etc/fstab"
chroot "$root" /bin/bash -e <<'VERIFY'
cd /opt/robot-center
python3 -B - <<'PY'
import json, tempfile, pathlib, subprocess
import serial, uvicorn, websockets
from brain.api import create_app
from brain.bootstrap import profiles
from brain.controller import Controller
from brain.provision import ROBOTS, build_seed, write_private
for robot in ROBOTS:
    p=json.loads(pathlib.Path("robots",robot,"profile.json").read_text())
    assert p.get("forwardSign",1)==(-1 if robot=="fb" else 1)
    with tempfile.TemporaryDirectory() as d:
        state=pathlib.Path(d)
        seed,_=build_seed(robot,ssid="Local test",password="test only")
        for name,content in profiles(seed):
            result=subprocess.run(["nmcli","--offline","connection","modify","connection.autoconnect","no"],
                    input=content,text=True,capture_output=True)
            if result.returncode:
                raise RuntimeError(f"NetworkManager rejected {name} configuration: {result.stderr}")
            assert "id=robot-"+name in result.stdout
        write_private(state/"unit.json",seed)
        write_private(state/"access.json",{"pair_digest":seed["pair_digest"],"tokens":[]})
        app=create_app(state)
        assert any(r.path=="/api/ws" for r in app.routes)
PY
test -z "$(find /etc/ssh -name 'ssh_host_*_key')"
test ! -e /boot/efi/robot.json
test -f /boot/efi/ROBOT.TXT
find /lib/modules/ -name 'ath9k_htc.ko*' | grep . || grep -hE '^CONFIG_ATH9K_HTC=y' /boot/config-*
find /lib/firmware/ -name '*9271*.fw' | grep .
find /lib/modules/ \( -name 'ch341.ko*' -o -name 'uvcvideo.ko*' \) -print
VERIFY
sync
umount -R "$root"
losetup -d "$loop"
loop=
xz -T2 -5 -c "$img" > dist/robot-center-aml-s905x-cc.img.xz
cd dist
xz -t robot-center-aml-s905x-cc.img.xz
sha256sum robot-center-aml-s905x-cc.img.xz > SHA256SUMS
