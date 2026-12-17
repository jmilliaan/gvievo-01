#!/usr/bin/env python3
"""CAN bus load, measured: every frame on can0 for N seconds, its exact on-wire bit count, by COB-ID.

    python3 -m agv_core.drivers.canbus.canload                       # 10 s, beside the service
    python3 -m agv_core.drivers.canbus.canload --seconds 30 --assume-armed --add-tpdo3 100

LISTEN ONLY. It never sends, takes no owner lock, and opens SocketCAN only (an slcan fallback would
grab the adapter the service is using). SocketCAN loops the service's own TX back to other sockets,
so RPDOs, SDO requests and the PC heartbeat are counted too.

Bits per frame are exact, not a worst case: SOF..CRC are built from the frame's ID and data, the
CRC-15 is computed, stuff bits are counted, then CRC delimiter, ACK, EOF and the 3-bit intermission
are added. Error frames and retransmissions are not seen (the adapter does not report them).

--assume-armed adds both drives' RPDO1 (6 bytes, 50 Hz) when none was seen: in STANDBY the
power stage is off and no setpoint is sent. --add-tpdo3 MS projects supply_pdo's TPDO3 on both
drives at that period. --decode-tpdo3 prints what 0x381/0x382 carry once TPDO3 is live.
"""
from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass, field

from agv_core.drivers.canbus.verify_bus import classify

BITRATE = 125000
# Over this, the low-priority traffic (SDO: the gyro poll, the monitor) starts to queue behind
# the PDOs in bursts. A rule of thumb for event-driven CANopen, not a spec limit.
LOAD_WARN = 0.50

CRC15_POLY = 0x4599
FRAME_TAIL_BITS = 1 + 2 + 7 + 3  # CRC delimiter, ACK slot + delimiter, EOF, intermission


def crc15(bits) -> int:
    crc = 0
    for b in bits:
        nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= CRC15_POLY
    return crc


def stuff_count(bits) -> int:
    """Stuff bits a transmitter inserts: one complement bit after five equal bits. The stuff bit
    itself starts the next run, so 0000011110 needs two."""
    stuff, run, last = 0, 0, None
    for b in bits:
        if b == last:
            run += 1
        else:
            last, run = b, 1
        if run == 5:
            stuff += 1
            last, run = 1 - b, 1
    return stuff


def _bits(value: int, width: int) -> list[int]:
    return [(value >> i) & 1 for i in range(width - 1, -1, -1)]


def frame_bits(cob: int, data: bytes = b"", extended: bool = False, remote: bool = False, dlc=None) -> int:
    """On-wire bits of one classic CAN frame, stuffing and intermission included."""
    data = b"" if remote else bytes(data)
    dlc = len(data) if dlc is None else dlc
    if extended:
        head = ([0] + _bits(cob >> 18, 11) + [1, 1] + _bits(cob & 0x3FFFF, 18)
                + [int(remote), 0, 0] + _bits(dlc, 4))
    else:
        head = [0] + _bits(cob, 11) + [int(remote), 0, 0] + _bits(dlc, 4)
    body = head + [b for byte in data for b in _bits(byte, 8)]
    body += _bits(crc15(body), 15)
    return len(body) + stuff_count(body) + FRAME_TAIL_BITS


@dataclass
class Row:
    frames: int = 0
    bits: int = 0
    data_bytes: int = 0


@dataclass
class Tally:
    """Frames and bits per COB-ID over one window."""
    rows: dict = field(default_factory=dict)

    def add(self, cob, data=b"", extended=False, remote=False, dlc=None):
        r = self.rows.setdefault(cob, Row())
        r.frames += 1
        r.bits += frame_bits(cob, data, extended, remote, dlc)
        r.data_bytes += 0 if remote else len(data)

    def add_rate(self, cob, per_s, data, seconds):
        """A projected stream: per_s frames of `data` over the window."""
        n = int(round(per_s * seconds))
        r = self.rows.setdefault(cob, Row())
        r.frames += n
        r.bits += n * frame_bits(cob, data)
        r.data_bytes += n * len(data)

    def bits_per_s(self, seconds):
        return sum(r.bits for r in self.rows.values()) / seconds

    def load(self, seconds, bitrate=BITRATE):
        return self.bits_per_s(seconds) / bitrate


def report(tally: Tally, seconds: float, bitrate: int = BITRATE, projected=frozenset()) -> list[str]:
    lines = [f"{'COB':>6}  {'kind':12}{'node':>5}{'f/s':>8}{'B/f':>6}{'bit/f':>7}{'kbit/s':>8}{'load':>7}"]
    for cob, r in sorted(tally.rows.items()):
        kind, node = classify(cob)
        bps = r.bits / seconds
        lines.append(f"0x{cob:03X}  {kind:12}{'' if node is None else node:>5}{r.frames / seconds:>8.1f}"
                     f"{r.data_bytes / max(r.frames, 1):>6.1f}{r.bits / max(r.frames, 1):>7.1f}"
                     f"{bps / 1000:>8.2f}{bps / bitrate:>7.1%}"
                     + ("  (projected)" if cob in projected else ""))
    total = tally.bits_per_s(seconds)
    frames = sum(r.frames for r in tally.rows.values()) / seconds
    lines.append(f"total {frames:.0f} f/s, {total / 1000:.1f} kbit/s = {total / bitrate:.1%} "
                 f"of {bitrate // 1000} kbit/s"
                 + ("   WARN: over the 50 % working limit" if total / bitrate > LOAD_WARN else ""))
    return lines


DRIVE_NODES = (1, 2)
RPDO1_BASE, RPDO1_HZ, RPDO1_PAYLOAD = 0x200, 50.0, bytes([0x0F, 0, 0x40, 0x06, 0, 0])  # 1600 r/min


def project(tally: Tally, seconds: float, assume_armed: bool, tpdo3_ms) -> set:
    """Add the streams the window did not contain. Returns the COB-IDs added."""
    from agv_core.drivers.canbus import supply_pdo  # noqa: PLC0415

    added = set()
    if assume_armed:
        for n in DRIVE_NODES:
            if RPDO1_BASE + n not in tally.rows:
                tally.add_rate(RPDO1_BASE + n, RPDO1_HZ, RPDO1_PAYLOAD, seconds)
                added.add(RPDO1_BASE + n)
    if tpdo3_ms:
        payload = supply_pdo.encode(51.3, -7.25)  # a typical value; stuffing varies a few bits
        for n in DRIVE_NODES:
            cob = supply_pdo.cob_id(n)
            if cob not in tally.rows:
                tally.add_rate(cob, 1000.0 / tpdo3_ms, payload, seconds)
                added.add(cob)
    return added


def measure(bus, seconds, on_frame=None) -> Tally:
    tally, t_end = Tally(), time.monotonic() + seconds
    while (left := t_end - time.monotonic()) > 0:
        m = bus.recv(timeout=left)
        if m is None or m.is_error_frame:
            continue
        tally.add(m.arbitration_id, bytes(m.data), m.is_extended_id, m.is_remote_frame, m.dlc)
        if on_frame is not None:
            on_frame(m)
    return tally


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--channel", default="can0")
    ap.add_argument("--bitrate", type=int, default=BITRATE)
    ap.add_argument("--assume-armed", action="store_true", help="add RPDO1 at 50 Hz if none was seen")
    ap.add_argument("--add-tpdo3", type=int, metavar="MS", help="project TPDO3 on both drives at MS")
    ap.add_argument("--decode-tpdo3", action="store_true", help="print TPDO3 values as they arrive")
    args = ap.parse_args(argv)

    from agv_core.drivers.canbus.sdo import socketcan_ready  # noqa: PLC0415
    if not socketcan_ready(args.channel):
        print(f"FAIL: {args.channel} is not up as SocketCAN. This tool never opens slcan. Nothing was sent.")
        return 2
    import can  # noqa: PLC0415

    on_frame = None
    if args.decode_tpdo3:
        from agv_core.drivers.canbus import supply_pdo  # noqa: PLC0415
        cobs = {supply_pdo.cob_id(n): n for n in DRIVE_NODES}

        def on_frame(m):
            if m.arbitration_id in cobs:
                try:
                    v, a = supply_pdo.decode(m.data)
                    print(f"{m.timestamp:.3f} node {cobs[m.arbitration_id]}  {v:5.1f} V  {a:+8.3f} A")
                except ValueError as e:
                    print(f"node {cobs[m.arbitration_id]}: {e}")

    bus = can.Bus(interface="socketcan", channel=args.channel, receive_own_messages=False)
    try:
        print(f"listening on {args.channel} for {args.seconds:.0f} s (listen only)\n")
        tally = measure(bus, args.seconds, on_frame)
    finally:
        bus.shutdown()
    print("\n".join(report(tally, args.seconds, args.bitrate)))
    added = project(tally, args.seconds, args.assume_armed, args.add_tpdo3)
    if added:
        print("\nwith the projected streams:")
        print("\n".join(report(tally, args.seconds, args.bitrate, added)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
