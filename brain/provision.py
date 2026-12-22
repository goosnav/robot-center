"""Write a private, one-use seed to the *mounted* Robot Center boot partition."""

import argparse
import base64
import getpass
import hashlib
import json
import os
import re
import secrets
import tempfile
from pathlib import Path

ROBOTS = {"hm": "hm-v3", "fb": "fb-v13"}
SEED = "robot.json"


def write_private(path, data):
    """Commit a new JSON file atomically even if the robot loses power."""
    path = Path(path)
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as file:
        try:
            json.dump(data, file, allow_nan=False)
            file.flush()
            os.fsync(file.fileno())
            os.replace(file.name, path)
        finally:
            Path(file.name).unlink(missing_ok=True)


def digest(value):
    return hashlib.sha256(value.encode()).hexdigest()


def validate(config):
    robot = config["robot"]
    if ROBOTS[robot] != config["revision"]:
        raise ValueError("Mismatched robot revision")
    if not re.fullmatch(r"[a-z0-9][a-z0-9-]{0,24}[a-z0-9]", config["name"]):
        raise ValueError("Use a 2–26 character lowercase device name")
    if not re.fullmatch(r"[A-Z]{2}", config["country"]):
        raise ValueError("Use the two-letter country code for your location")
    if not re.fullmatch(r"[a-f0-9]{64}", config["pair_digest"]):
        raise ValueError("Invalid pairing code digest")
    if not re.fullmatch(r"[A-Za-z0-9_-]{12,32}", config["ap_key"]):
        raise ValueError("Invalid access point key")
    if config.get("ssh"):
        parts = config["ssh"].split()
        if (
            len(parts) != 2
            or parts[0] != "ssh-ed25519"
            or len(base64.b64decode(parts[1], validate=True)) != 51
        ):
            raise ValueError("Supply an OpenSSH Ed25519 public key file")
    if "ssid" in config:
        ssid = config["ssid"]
        if not 1 <= len(ssid.encode()) <= 32 or not ssid.isprintable():
            raise ValueError("Enter a Wi-Fi name of 1–32 bytes")
        if not re.fullmatch(r"[a-f0-9]{64}", config["wifi_psk"]):
            raise ValueError("Invalid WPA2 PSK")
    return config


def build_seed(robot, *, name=None, country="US", ssid=None, password=None, ssh=None):
    code = secrets.token_hex(6)
    config = {
        "robot": robot,
        "revision": ROBOTS[robot],
        "name": name or robot,
        "country": country.upper(),
        "pair_digest": digest(code),
        "ap_key": secrets.token_urlsafe(12),
    }
    if ssid:
        if not password or not 8 <= len(password.encode()) <= 63:
            raise ValueError("Enter a WPA2 passphrase of 8–63 bytes")
        config.update(
            ssid=ssid,
            wifi_psk=hashlib.pbkdf2_hmac(
                "sha1", password.encode(), ssid.encode(), 4096, 32
            ).hex(),
        )
    if ssh:
        config["ssh"] = " ".join(ssh.strip().split()[:2])
    return validate(config), code


def show_qr(value):
    import qrcode

    image = qrcode.QRCode(border=2)
    image.add_data(value)
    image.print_ascii(invert=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", choices=ROBOTS)
    parser.add_argument(
        "--card", type=Path, required=True, help="Mounted ROBOTBOOT volume"
    )
    parser.add_argument(
        "--wifi", help="Optional home network name. Enter password when prompted"
    )
    parser.add_argument("--name", help="Override hm.local or fb.local hostname prefix")
    parser.add_argument("--country", default="US", help="Wi-Fi region (default US)")
    parser.add_argument("--ssh-key", type=Path, help="Optional Ed25519 .pub file")
    parser.add_argument(
        "--replace", action="store_true", help="Replace a pending setup seed"
    )
    args = parser.parse_args()
    if not (args.card / "ROBOT.TXT").is_file():
        parser.error(
            "Select the mounted Robot Center boot partition containing ROBOT.TXT"
        )
    target = args.card / SEED
    if target.exists() and not args.replace:
        parser.error("A pending setup exists. Use --replace to replace it.")
    try:
        seed, code = build_seed(
            args.robot,
            name=args.name,
            country=args.country,
            ssid=args.wifi,
            password=getpass.getpass("Wi-Fi passphrase: ") if args.wifi else None,
            ssh=args.ssh_key.read_text() if args.ssh_key else None,
        )
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    write_private(target, seed)
    print("Eject the card and boot your robot. Keep these codes private.")
    if args.wifi:
        print(f"On your LAN open http://{seed['name']}.local:8080/")
    print(f"Direct Wi-Fi   Robot-{seed['name']}    Password   {seed['ap_key']}")
    show_qr(f"WIFI:T:WPA;S:Robot-{seed['name']};P:{seed['ap_key']};;")
    print(f"One-time pairing code   {code}")
    print(
        f"Open http://{seed['name']}.local:8080/ or http://10.42.0.1:8080/ on direct Wi-Fi"
    )
    show_qr(f"http://{seed['name']}.local:8080/#pair={code}")


if __name__ == "__main__":
    main()
