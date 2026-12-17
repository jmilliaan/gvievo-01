#!/usr/bin/env python3
"""TPDO3 on the BLV-R drives: main supply voltage and current, pushed instead of SDO-polled.

    TPDO3  0x380+n  40A4h supply voltage i16 (0.1 V) | 409Bh supply current i32 (0.001 A)   6 bytes

Diagnostics only (supply-tpdo3-plan.md). Nothing gates, ramps or decides on these values.

Why a PDO: the SDO monitor reads 40A4h once per 24 s and 409Bh about every 2 s while moving
(canmon.POWER_OBJECTS), far too coarse to see the supply current reverse under braking. 6 bytes at
100 ms on two drives costs about 2 kbit/s, under 2 % of the 125 kbit/s bus (canload.py measures it).

Mapping rules (BLV-R CANopen manual p.31-32, p.80/86): at most 4 entries / 64 bits, mapping only
in Pre-operational, volatile (Save only via 1010h, never written here), so it is written again on
every arm. Type 255 also transmits on every VALUE CHANGE, and the supply current changes on every
drive cycle; the inhibit time = event timer is what holds it to one frame per period (TPDO2
without it measured ~1200 f/s, 2026-09-16).

The step lists are data, checked against guard.py before anything is sent, so the same
layout serves amr_base.canopen (the bus owner) and the bench trial below.

Bench trial (owner, with amr.service STOPPED; writes need --go):

    python3 -m agv_core.drivers.canbus.supply_pdo show                 # read-only SDO
    python3 -m agv_core.drivers.canbus.supply_pdo trial --node 1       # dry run: prints the writes
    python3 -m agv_core.drivers.canbus.supply_pdo trial --node 1 --go  # map, listen, compare, undo

The trial puts the node in Pre-operational, maps and enables TPDO3, starts the node, listens,
compares the pushed values with SDO reads of 40A4h/409Bh, then disables TPDO3 and leaves the node
in Pre-operational. No controlword is written: the power stage stays off. A service restart
re-runs the full arm sequence (NMT, mapping) as usual.
"""
from __future__ import annotations

import argparse
import struct
import sys
import time

from agv_core.drivers.canbus import rpdo
from agv_core.drivers.canbus.cia301 import (
    COB_DISABLED,
    NMT_PREOPERATIONAL,
    NMT_START,
    TPDO3_COB_BASE,
    TPDO3_COMM,
    TPDO3_MAP,
    TRANSMISSION_ASYNC,
)

MAP_SUPPLY_V = (0x40A4 << 16) | 0x0010    # INT16, 0.1 V
MAP_SUPPLY_A = (0x409B << 16) | 0x0020    # INT32, 0.001 A; below 0 = into the battery bus
ENTRIES = (MAP_SUPPLY_V, MAP_SUPPLY_A)
PAYLOAD = struct.Struct("<hi")
V_SCALE, A_SCALE = 0.1, 0.001

DEFAULT_PERIOD_MS = 100
# Never faster than the 20 ms feedback frames: TPDO3's COB (0x38x) outranks every SDO on the bus,
# including the 50 Hz gyro poll, so a fast TPDO3 would cost the IMU latency for a diagnostic.
MIN_PERIOD_MS = 20
MAX_PERIOD_MS = 60000


def cob_id(node: int) -> int:
    return TPDO3_COB_BASE + node


Step = tuple[int, int, int, int, str]  # (index, sub, value, size, what)


def configuration_steps(node: int, period_ms: int = DEFAULT_PERIOD_MS) -> list[Step]:
    """The SDO writes that put 40A4h + 409Bh on TPDO3: disable, remap, timing, enable.

    The same ordering as canopen.tpdo_configuration_steps. Raises ValueError on a period out of
    range; every step has passed guard.py when this returns.
    """
    if not MIN_PERIOD_MS <= period_ms <= MAX_PERIOD_MS:
        raise ValueError(f"TPDO3 period {period_ms} ms out of range {MIN_PERIOD_MS}..{MAX_PERIOD_MS}")
    if sum(e & 0xFF for e in ENTRIES) > 64:
        raise ValueError("TPDO3 mapping exceeds 64 bits")
    cob = cob_id(node)
    steps = [(TPDO3_COMM, 1, COB_DISABLED | cob, 4, "disable TPDO3 before remapping"),
             (TPDO3_MAP, 0, 0, 1, "TPDO3: clear the mapping entry count")]
    for i, entry in enumerate(ENTRIES, start=1):
        steps.append((TPDO3_MAP, i, entry, 4, f"TPDO3: map {entry >> 16:04X}h ({entry & 0xFF} bit)"))
    steps += [
        (TPDO3_MAP, 0, len(ENTRIES), 1, f"TPDO3: {len(ENTRIES)} mapped objects"),
        (TPDO3_COMM, 2, TRANSMISSION_ASYNC, 1, "TPDO3: transmission type 255 (event)"),
        (TPDO3_COMM, 3, period_ms * 10, 2, f"TPDO3: inhibit time {period_ms} ms (100 us units)"),
        (TPDO3_COMM, 5, period_ms, 2, f"TPDO3: event timer {period_ms} ms"),
        (TPDO3_COMM, 1, cob, 4, f"enable TPDO3 on 0x{cob:03X}"),
    ]
    rpdo.check_steps(steps)
    return steps


def disable_steps(node: int) -> list[Step]:
    """TPDO3 off. Written when the feature is off too: the mapping survives until a power cycle,
    so a drive mapped by an earlier run (or a bench trial) keeps sending until told not to."""
    steps = [(TPDO3_COMM, 1, COB_DISABLED | cob_id(node), 4, "disable TPDO3")]
    rpdo.check_steps(steps)
    return steps


def decode(data) -> tuple[float, float]:
    """TPDO3 payload -> (supply volts, supply amps). Raises ValueError on a short frame."""
    b = bytes(data)
    if len(b) < PAYLOAD.size:
        raise ValueError(f"TPDO3 payload is {PAYLOAD.size} bytes, got {len(b)}")
    raw_v, raw_a = PAYLOAD.unpack_from(b, 0)
    return round(raw_v * V_SCALE, 1), round(raw_a * A_SCALE, 3)


def encode(volts: float, amps: float) -> bytes:
    """The payload a drive would send (tests, canload projections)."""
    return PAYLOAD.pack(int(round(volts / V_SCALE)), int(round(amps / A_SCALE)))


# ---------------------------------------------------------------- bench CLI

DRIVE_NODES = (1, 2)
V_PLAUSIBLE = (20.0, 70.0)  # a 48 V pack; outside this the decode or the mapping is wrong


def _show(bus, nodes, sdo):
    for n in nodes:
        print(f"node {n}:")
        for idx, sub, what in ((TPDO3_COMM, 1, "COB-ID"), (TPDO3_COMM, 2, "type"), (TPDO3_COMM, 3, "inhibit"),
                               (TPDO3_COMM, 5, "event ms"), (TPDO3_MAP, 0, "entries"),
                               (TPDO3_MAP, 1, "entry 1"), (TPDO3_MAP, 2, "entry 2")):
            v = sdo.sdo_int(bus, n, idx, sub)
            print(f"    {idx:04X}h:{sub:02X} {what:9} " + ("no answer" if v is None else f"0x{v:08X} ({v})"))
        v, a = sdo.sdo_int(bus, n, 0x40A4, signed=True), sdo.sdo_int(bus, n, 0x409B, signed=True)
        print(f"    40A4h supply   {'?' if v is None else f'{v * V_SCALE:.1f} V'}")
        print(f"    409Bh current  {'?' if a is None else f'{a * A_SCALE:+.3f} A'}")
    return 0


def _write_all(bus, node, steps, sdo):
    for index, sub, value, size, what in steps:
        ok, detail = sdo.guarded_sdo_write(bus, node, index, sub, value, size)
        print(f"    {index:04X}h:{sub:02X} = 0x{value:X}  {what}: {'ok' if ok else detail}")
        if not ok:
            return False
    return True


def listen(bus, node, seconds):
    """TPDO3 frames from `node` for `seconds` -> [(t, volts, amps)]; bad payloads are skipped."""
    cob, out, t_end = cob_id(node), [], time.monotonic() + seconds
    while (left := t_end - time.monotonic()) > 0:
        m = bus.recv(timeout=left)
        if m is None or m.arbitration_id != cob:
            continue
        try:
            out.append((time.monotonic(), *decode(m.data)))
        except ValueError:
            pass
    return out


def listen_raw(bus, cob, seconds):
    """Every frame on `cob` for `seconds` (the free check: is anything already sending there?)."""
    out, t_end = [], time.monotonic() + seconds
    while (left := t_end - time.monotonic()) > 0:
        m = bus.recv(timeout=left)
        if m is not None and m.arbitration_id == cob:
            out.append(m)
    return out


SYNC_TYPES_MAX = 0xF0  # 00h..F0h: synchronous. This bus has no SYNC producer, so they never send.


def in_use(cob, ttype, heard):
    """(busy, why) for TPDO3 as read before a trial. The BLV-R factory default is 4000 0380h + node
    (VALID, no RTR) with transmission type 1, synchronous: valid on paper, silent without SYNC
    (2026-12-17, both drives). So "valid" alone is no evidence of use; frames heard, or an
    event-driven type on a valid COB, are."""
    if heard:
        return True, f"{heard} frames heard on 0x{cob_id_from(cob):03X} in 1 s"
    if cob & COB_DISABLED:
        return False, f"disabled (0x{cob:08X})"
    if ttype is not None and ttype <= SYNC_TYPES_MAX:
        return False, f"factory default 0x{cob:08X}, type {ttype} synchronous, no SYNC on this bus, silent"
    if ttype is None:
        return True, f"valid (0x{cob:08X}) and its transmission type unreadable"
    return True, f"valid (0x{cob:08X}) with event-driven type 0x{ttype:02X}"


def cob_id_from(entry):
    return entry & 0x7FF


def judge(samples, seconds, period_ms):
    """(ok, lines) for a trial's samples: the rate within 20 % of the period, plausible voltage."""
    want = seconds * 1000.0 / period_ms
    lines = [f"    frames {len(samples)} in {seconds:.1f} s, expected ~{want:.0f}"]
    ok = bool(samples) and abs(len(samples) - want) <= 0.2 * want
    if samples:
        vs, amps = [s[1] for s in samples], [s[2] for s in samples]
        lines.append(f"    voltage {min(vs):.1f} .. {max(vs):.1f} V, "
                     f"current {min(amps):+.3f} .. {max(amps):+.3f} A")
        if not all(V_PLAUSIBLE[0] <= v <= V_PLAUSIBLE[1] for v in vs):
            ok = False
            lines.append(f"    voltage outside {V_PLAUSIBLE}: the mapping or the decode is wrong")
    return ok, lines


def _trial(bus, node, period_ms, seconds, go, sdo):
    steps = configuration_steps(node, period_ms)
    cob = sdo.sdo_int(bus, node, TPDO3_COMM, 1)
    if cob is None:
        print(f"FAIL: node {node} does not answer 1802h:01. Nothing was written.")
        return 1
    ttype = sdo.sdo_int(bus, node, TPDO3_COMM, 2)
    heard = len(listen_raw(bus, cob_id(node), 1.0))
    busy, why = in_use(cob, ttype, heard)
    if busy:
        print(f"FAIL: TPDO3 on node {node} is in use: {why}. Nothing was written.")
        return 1
    print(f"node {node}: TPDO3 free ({why}). Plan: NMT pre-op, {len(steps)} writes, NMT start, "
          f"listen {seconds:.0f} s, disable TPDO3, NMT pre-op.")
    if not go:
        for s in steps:
            print(f"    {s[0]:04X}h:{s[1]:02X} = 0x{s[2]:X}  {s[4]}")
        print("\nDry run. Re-run with --go to write. Nothing was sent.")
        return 2
    rc = 1
    try:
        sdo.nmt(bus, NMT_PREOPERATIONAL, node)
        if not _write_all(bus, node, steps, sdo):
            print("FAIL: the drive refused the mapping (see the abort above). In service the arm would")
            print("      fail the same way unless TPDO3 setup is non-fatal - the plan makes it so.")
            return 1
        sdo.nmt(bus, NMT_START, node)
        time.sleep(0.2)
        v = sdo.sdo_int(bus, node, 0x40A4, signed=True)
        a = sdo.sdo_int(bus, node, 0x409B, signed=True)
        samples = listen(bus, node, seconds)
        ok, lines = judge(samples, seconds, period_ms)
        print("\n".join(lines))
        if v is not None and samples:
            print(f"    SDO 40A4h {v * V_SCALE:.1f} V vs TPDO3 first {samples[0][1]:.1f} V"
                  + ("" if abs(v * V_SCALE - samples[0][1]) <= 0.5 else "   <-- disagree"))
            ok = ok and abs(v * V_SCALE - samples[0][1]) <= 0.5
        if a is not None:
            print(f"    SDO 409Bh {a * A_SCALE:+.3f} A (standstill: expect a small positive idle current)")
        rc = 0 if ok else 1
        print("PASS" if ok else "FAIL")
    finally:
        print("undo:")
        sdo.nmt(bus, NMT_PREOPERATIONAL, node)
        _write_all(bus, node, disable_steps(node), sdo)
        print(f"    node {node} left in Pre-operational; a service restart re-arms it as usual.")
    return rc


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 epilog="show reads only. trial writes and needs --go; "
                                        "stop amr.service first.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("show", help="read 1802h/1A02h and 40A4h/409Bh by SDO")
    s.add_argument("--node", type=int, choices=DRIVE_NODES, action="append")
    t = sub.add_parser("trial", help="map TPDO3 on one drive, listen, compare with SDO, undo")
    t.add_argument("--node", type=int, choices=DRIVE_NODES, required=True)
    t.add_argument("--period-ms", type=int, default=DEFAULT_PERIOD_MS)
    t.add_argument("--seconds", type=float, default=5.0)
    t.add_argument("--go", action="store_true", help="actually write")
    args = ap.parse_args(argv)

    from agv_core.drivers.canbus import sdo  # noqa: PLC0415 - python-can stays lazy
    opened = sdo.bench_bus("supply_pdo")
    if opened is None:
        return 2
    _lock, bus = opened
    try:
        if args.cmd == "show":
            return _show(bus, args.node or DRIVE_NODES, sdo)
        return _trial(bus, args.node, args.period_ms, args.seconds, args.go, sdo)
    finally:
        bus.shutdown()


if __name__ == "__main__":
    sys.exit(main())
