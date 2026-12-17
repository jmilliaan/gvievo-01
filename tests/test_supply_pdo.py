"""TPDO3 supply voltage/current (supply_pdo) and the bus-load meter (canload).

What would go wrong silently:
  1. inhibit time missing or in the wrong unit: type 255 sends on every change of the supply
     current, so TPDO3 floods the bus instead of costing 2 %;
  2. the payload decoded at the wrong width or scale: plausible-looking garbage, like the
     INT32-vs-INT16 voltage mistake canmon.py documents;
  3. the load meter counting worst-case or no stuffing, so the budget is off by 10-20 %;
  4. the "listen only" tool sending anything.
"""
import pathlib
import re

from helpers import check

from agv_core.drivers.canbus import canload, guard, supply_pdo
from agv_core.drivers.canbus.cia301 import COB_DISABLED


def test_tpdo3_steps():
    print("\nTPDO3: the configuration steps")
    steps = supply_pdo.configuration_steps(1, 100)
    check("the first write disables TPDO3 (bit 31) on 0x381",
          steps[0][:4] == (0x1802, 1, COB_DISABLED | 0x381, 4))
    check("the mapping count is cleared before any entry", steps[1][:3] == (0x1A02, 0, 0))
    check("entry 1 = 40A4h, 16 bit", steps[2][:3] == (0x1A02, 1, 0x40A40010))
    check("entry 2 = 409Bh, 32 bit", steps[3][:3] == (0x1A02, 2, 0x409B0020))
    check("then the count = 2", steps[4][:3] == (0x1A02, 0, 2))
    check("type 255", (0x1802, 2, 255) in [s[:3] for s in steps])
    check("inhibit = period, in 100 us units", (0x1802, 3, 1000) in [s[:3] for s in steps])
    check("event timer = period in ms", (0x1802, 5, 100) in [s[:3] for s in steps])
    check("the last write enables it, bit 31 clear", steps[-1][:3] == (0x1802, 1, 0x381))
    check("the mapping fits one frame (48 of 64 bits)", sum(e & 0xFF for e in supply_pdo.ENTRIES) == 48)
    check("every step passes guard", all(guard.is_allowed(i, v, s) for i, s, v, _z, _w in steps))
    check("node 2 maps to 0x382", supply_pdo.configuration_steps(2)[-1][2] == 0x382)
    for bad in (0, 19, 60001):
        raised = False
        try:
            supply_pdo.configuration_steps(1, bad)
        except ValueError:
            raised = True
        check(f"a period of {bad} ms is refused", raised)
    off = supply_pdo.disable_steps(2)
    check("disable writes only the COB-ID, bit 31 set",
          [s[:4] for s in off] == [(0x1802, 1, COB_DISABLED | 0x382, 4)])


def test_tpdo3_decode():
    print("\nTPDO3: the payload")
    check("6 bytes", supply_pdo.PAYLOAD.size == 6)
    check("round trip incl. regen (negative current)",
          supply_pdo.decode(supply_pdo.encode(51.3, -7.25)) == (51.3, -7.25))
    raw = bytes([0x01, 0x02, 0x18, 0xFC, 0xFF, 0xFF])  # 0x0201 = 513 -> 51.3 V; -1000 -> -1.000 A
    check("little-endian i16 0.1 V then i32 0.001 A", supply_pdo.decode(raw) == (51.3, -1.0),
          str(supply_pdo.decode(raw)))
    raised = False
    try:
        supply_pdo.decode(b"\x01\x02\x03")
    except ValueError:
        raised = True
    check("a short frame raises", raised)
    samples = [(i * 0.1, 51.0, 2.0) for i in range(50)]
    check("judge: 50 frames in 5 s at 100 ms passes", supply_pdo.judge(samples, 5.0, 100)[0])
    check("judge: 20 frames is a rate failure", not supply_pdo.judge(samples[:20], 5.0, 100)[0])
    check("judge: 5.1 V is a decode failure", not supply_pdo.judge([(0, 5.1, 0.0)] * 50, 5.0, 100)[0])


def test_canload_bits():
    print("\ncanload: exact frame bits")
    check("five equal bits need one stuff bit", canload.stuff_count([0] * 5) == 1)
    check("four do not", canload.stuff_count([0] * 4) == 0)
    check("the stuff bit starts the next run (00000 s 1111 -> 2)",
          canload.stuff_count([0, 0, 0, 0, 0, 1, 1, 1, 1]) == 2)
    head = ([0] + canload._bits(0x181, 11) + [0, 0, 0] + canload._bits(6, 4)
            + canload._bits(0x123456789ABC, 48))
    check("CRC-15 residue is zero over message + CRC",
          canload.crc15(head + canload._bits(canload.crc15(head), 15)) == 0)
    for n in (0, 1, 6, 8):
        b = canload.frame_bits(0x281, bytes(range(n)))
        lo, hi = 47 + 8 * n, 47 + 8 * n + (34 + 8 * n - 1) // 4
        check(f"{n}-byte frame within [{lo}, {hi}]", lo <= b <= hi, str(b))
    check("all-zero data stuffs more than mixed data",
          canload.frame_bits(0x200, bytes(8)) > canload.frame_bits(0x200, bytes([0x55] * 8)))
    check("an extended frame is longer",
          canload.frame_bits(0x18FF0001, b"", extended=True) > canload.frame_bits(1, b""))


def test_canload_tally():
    print("\ncanload: load and projection")
    t = canload.Tally()
    for _ in range(500):
        t.add(0x181, bytes(6))
    bits = canload.frame_bits(0x181, bytes(6))
    check("load = bits per second / bitrate", abs(t.load(10.0) - 50 * bits / 125000) < 1e-9)
    added = canload.project(t, 10.0, assume_armed=True, tpdo3_ms=100)
    check("projection adds RPDO1 x2 and TPDO3 x2", added == {0x201, 0x202, 0x381, 0x382}, str(sorted(added)))
    check("TPDO3 at 100 ms = 10 f/s per drive", t.rows[0x381].frames == 100)
    tp3 = (t.rows[0x381].bits + t.rows[0x382].bits) / 10.0 / 125000
    check("TPDO3 at 100 ms on two drives is under 2 % of 125 kbit/s", tp3 < 0.02, f"{tp3:.2%}")
    again = canload.project(t, 10.0, assume_armed=True, tpdo3_ms=100)
    check("a stream already measured is not projected twice", again == set())
    check("the report ends with the total", canload.report(t, 10.0)[-1].startswith("total"))


def test_canload_listen_only():
    print("\ncanload: listen only")
    src = pathlib.Path(canload.__file__).read_text()
    check("canload never calls send()", not re.search(r"\.send\(", src))
    check("canload opens SocketCAN only (no open_bus, no slcan interface)",
          "open_bus" not in src and 'interface="slcan"' not in src and 'interface="socketcan"' in src)
    check("canload takes no owner lock (it runs beside the service)",
          "bench_bus" not in src and "claim_bus" not in src)




def test_supply_into_the_monitor_store():
    print("\ncanmon.store_supply: TPDO3 values into the monitor")
    from agv_core import canmon
    pol = canmon.MonitorPoller([1, 2])
    canmon.store_supply(pol, 1, 51.3, -7.25)
    check("volts land as bus_v in the object's units", pol.values[1]["bus_v"]["value"] == 51.3)
    check("amps land as cur_a, regen negative", pol.values[1]["cur_a"]["value"] == -7.25)
    canmon.store_supply(pol, 1, float("nan"), None)
    check("NaN / None never overwrite a reading", pol.values[1]["bus_v"]["value"] == 51.3
          and pol.values[1]["cur_a"]["value"] == -7.25)
    canmon.store_supply(pol, 2, 45.0, 1.0)
    st = pol.snapshot({"bus_v": {"warn_low": 48.0, "trip_low": 46.0}})["nodes"]
    check("a PDO voltage below trip_low trips like an SDO one",
          st["2"]["bus_v"]["state"] == "trip", str(st["2"]))
    check("the energy round reads only 409Dh", [o[1] for o in canmon.ENERGY_OBJECTS] == ["energy_wh"])


TESTS = [test_tpdo3_steps, test_tpdo3_decode, test_canload_bits, test_canload_tally,
         test_canload_listen_only, test_supply_into_the_monitor_store]


def test_tpdo3_free_check():
    print("\nTPDO3: is it free before a trial")
    busy, why = supply_pdo.in_use(0x40000381, 1, 0)
    check("the BLV-R factory default (valid, type 1 sync, silent) is free", not busy, why)
    check("a disabled TPDO3 is free", not supply_pdo.in_use(0x80000381, 255, 0)[0])
    check("frames heard means in use, whatever the entry says", supply_pdo.in_use(0x80000381, 1, 3)[0])
    check("valid and event-driven means in use", supply_pdo.in_use(0x381, 255, 0)[0])
    check("valid with an unreadable type is not assumed free", supply_pdo.in_use(0x381, None, 0)[0])


TESTS.append(test_tpdo3_free_check)
