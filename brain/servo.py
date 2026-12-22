"""Hiwonder LX-16A on the V2.5 USB BusLinker, direct half-duplex protocol."""

import os
import struct
import time

import serial
from serial.tools import list_ports

ALL = 254


def packet(address, command, payload=b""):
    body = bytes([address, len(payload) + 3, command]) + payload
    return b"\x55\x55" + body + bytes([(~sum(body)) & 255])


def port_name():
    if os.getenv("ROBOT_BUS"):
        return os.environ["ROBOT_BUS"]
    matches = [
        p.device
        for p in list_ports.comports()
        if p.vid == 0x1A86 and p.pid in (0x7523, 0x5523)
    ]
    if len(matches) != 1:
        raise OSError("Connect a single BusLinker V2.5 or set ROBOT_BUS")
    return matches[0]


class Bus:
    def __init__(self):
        self.port = None

    def close(self):
        if self.port:
            self.port.close()
            self.port = None

    def write(self, data):
        if self.port is None:
            self.port = serial.Serial(
                port_name(), 115200, timeout=0.02, write_timeout=0.02, exclusive=True
            )
        if self.port.write(data) != len(data):
            raise OSError("Short write on servo bus")

    def read(self, address, command, fmt):
        if self.port:
            self.port.reset_input_buffer()
        self.write(packet(address, command))
        size = struct.calcsize(fmt)
        frame = self.port.read(size + 6)
        if (
            len(frame) != size + 6
            or frame[:2] != b"\x55\x55"
            or frame[3] != size + 3
            or frame[4] != command
            or (address != ALL and frame[2] != address)
            or sum(frame[2:]) % 256 != 255
        ):
            raise OSError(
                f"Servo ID {address} did not return a valid reply to {command}"
            )
        return struct.unpack(fmt, frame[5:-1])[0]

    def assign(self, address):
        old = self.read(ALL, 14, "B")
        if old > 253:
            raise OSError("Missing isolated servo ID")
        if old != address:
            self.write(packet(old, 13, bytes([address])))
            time.sleep(0.1)
        if self.read(address, 14, "B") != address:
            raise OSError("ID write could not be verified")

    def check_mode(self, address):
        if self.read(address, 30, "<Bxxx") != 0:
            raise OSError(f"ID {address} must be in position mode")

    def sample(self, address):
        return (
            self.read(address, 28, "<h"),
            self.read(address, 27, "<H") / 1000,
            self.read(address, 26, "B"),
        )

    def move(self, counts):
        # Prepare the entire bank, then start all joints in the same bus transaction.
        frames = b"".join(
            packet(i, 7, struct.pack("<HH", n, 40)) for i, n in enumerate(counts, 1)
        )
        self.write(frames + packet(ALL, 11))

    def stop(self):
        self.write(packet(ALL, 12))

    def torque(self, enabled):
        self.write(packet(ALL, 31, bytes([int(enabled)])))
