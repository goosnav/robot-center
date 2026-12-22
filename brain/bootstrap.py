"""Local systemd first-boot configuration. Secrets never go to the journal."""

import json
import os
import pwd
import subprocess
import sys
from pathlib import Path

from .provision import SEED, validate, write_private


def profiles(seed):
    """NetworkManager keyfiles. A single AR9271 switches between client and AP."""
    name = seed["name"]
    for kind in ["direct", "home"]:
        ap = kind == "direct"
        if not ap and not seed.get("ssid"):
            continue
        ssid = f"Robot-{name}" if ap else seed["ssid"]
        settings = "mode=ap\nband=bg\nchannel=6" if ap else "mode=infrastructure"
        ipv4 = "method=shared\naddress1=10.42.0.1/24" if ap else "method=auto"
        psk = seed["ap_key"] if ap else seed["wifi_psk"]
        # Keyfile's byte array form round-trips spaces, punctuation and UTF-8.
        octets = "".join(f"{v};" for v in ssid.encode())
        yield (
            kind,
            f"""[connection]
id=robot-{kind}
type=wifi
autoconnect=false
[wifi]
ssid={octets}
powersave=2
{settings}
[wifi-security]
key-mgmt=wpa-psk
psk={psk}
proto=rsn;
[ipv4]
{ipv4}
[ipv6]
method=disabled
""",
        )


def seed_unit(boot=Path("/boot/efi"), state=Path("/var/lib/robot-center")):
    path = boot / SEED
    if not path.is_file():
        if not (state / "unit.json").is_file():
            print("Waiting for robot.json on the boot volume. Run brain.provision.")
        return
    config = validate(json.loads(path.read_text()))
    os.umask(0o077)
    name = config["name"]
    subprocess.run(["hostnamectl", "set-hostname", name], check=True)
    admin = Path("/home/robotadmin/.ssh")
    admin.mkdir(exist_ok=True, mode=0o700)
    user = pwd.getpwnam("robotadmin")
    os.chown(admin, user.pw_uid, user.pw_gid)
    key = admin / "authorized_keys"
    key.unlink(missing_ok=True)
    if config.get("ssh"):
        key.write_text(config["ssh"] + "\n")
        os.chown(key, user.pw_uid, user.pw_gid)
    nm = Path("/etc/NetworkManager/system-connections")
    (nm / "robot-home.nmconnection").unlink(missing_ok=True)
    for mode, content in profiles(config):
        dest = nm / f"robot-{mode}.nmconnection"
        dest.unlink(missing_ok=True)
        dest.write_text(content)
    if (state / "unit.json").exists():
        last = json.loads((state / "unit.json").read_text())
        if last.get("revision") != config["revision"]:
            (state / "calibration.json").unlink(missing_ok=True)
    write_private(
        state / "unit.json",
        {k: config[k] for k in ("robot", "revision", "name", "country")},
    )
    write_private(
        state / "access.json", {"pair_digest": config["pair_digest"], "tokens": []}
    )
    robot = pwd.getpwnam("robotcenter")
    for item in ["unit.json", "access.json"]:
        os.chown(state / item, robot.pw_uid, robot.pw_gid)
    subprocess.run(["nmcli", "connection", "reload"], check=True)
    os.sync()
    path.unlink()
    os.sync()


def connect():
    config = Path("/var/lib/robot-center/unit.json")
    if not config.exists():
        return
    subprocess.run(
        ["iw", "reg", "set", json.loads(config.read_text())["country"]], check=True
    )
    status = subprocess.check_output(
        ["nmcli", "-t", "-f", "TYPE,STATE", "device"],
        text=True,
        env={**os.environ, "LC_ALL": "C"},
    )
    if (
        "wifi:connected" in status
        or "wifi:connecting" in status
        or "wifi:" not in status
    ):
        return
    for profile in ("robot-home", "robot-direct"):
        if Path(
            f"/etc/NetworkManager/system-connections/{profile}.nmconnection"
        ).is_file() and (
            subprocess.run(
                ["nmcli", "--wait", "25", "connection", "up", profile], check=False
            ).returncode
            == 0
        ):
            return
    raise RuntimeError("Wi-Fi startup failed. Check the AR9271 dongle and firmware.")


if __name__ == "__main__":
    if sys.argv[1] == "seed":
        seed_unit()
    else:
        connect()
