# Drive supply voltage and current on TPDO3

2026-12-17. Status: **built, uncommitted**. Bench trial §5 C PASSED on both drives (2026-12-17:
50/50 frames in 5 s; 49.8 V / 49.6 V, the same as the SDO reads; standby current 0.05 A). AGV-01 has
`can.supply_pdo_ms` = 100 (AGV-02 0). Owed: service start + step D, then a floor trip (E).

## 1. Goal
Log each BLV-R drive's main supply voltage (40A4h) and supply current (409Bh) at 10 Hz on every
LINE AUTO run. Today both come from the SDO monitor: 40A4h once per 24 s and 409Bh about every 2 s
while moving (`canmon.POWER_OBJECTS`). That rate can't show the current reversing under braking
or the voltage sagging under acceleration.

Diagnostics only, outside the safety path. Nothing gates, ramps or decides on these values. The
existing start refusal at `bus_v_trip_low` keeps working; with TPDO3 it simply gets fresher data.

## 2. Bus budget (measured 2026-12-17, `canload`, exact stuffing)

| State | f/s | kbit/s | Load of 125 k |
|---|---|---|---|
| STANDBY now (no RPDO) | 420 | 47.5 | 38.0 % |
| ARMED (+ RPDO1 ×2 at 50 Hz) | 520 | 58.1 | 46.5 % |
| ARMED + TPDO3 ×2 at 100 ms | 540 | 60.1 | **48.1 %** (+1.6) |
| ARMED + TPDO3 ×2 at 50 ms | 560 | 62.1 | 49.7 % (+3.2) |
| ARMED + TPDO3 ×2 at 20 ms | 640 | 70.2 | 56.2 % (+8.1) |

- The largest existing streams are the MLS TPDO1 at 100 Hz (9.9 %), the 50 Hz gyro SDO poll
  (request + reply, 8.3 %), and the drive TPDO1/TPDO2 pairs (17.5 %).
- **Verdict:** 100 ms keeps the bus under the 50 % working limit. That limit is a rule of thumb
  for event-driven CANopen: above it, SDO traffic starts to queue behind PDO bursts. 20 ms
  would cross it, for a diagnostic.
- **Priority:** COB 0x381/0x382 outranks every SDO, including the gyro poll. At 20 f/s, the most
  that adds to an SDO is about one frame time (~0.8 ms).
- **More headroom if ever needed:** move the gyro from the SDO poll to the MLS gyro TPDO (1806h).
  That saves about 4 %.

## 3. Decisions

| Decision | Choice | Reason |
|---|---|---|
| Layout | TPDO3 `0x380+n`: 40A4h i16 (0.1 V) \| 409Bh i32 (0.001 A), 6 bytes | Both are PDO-mappable (manual appendix p.123). 48 of 64 bits. Power = V·I is computed on the PC. |
| Not on the PDO | 409Dh energy (u32) | It would not fit beside the other two. A trip needs only its first and last value, so it stays on the SDO power cursor. |
| Period | `can.supply_pdo_ms`, default **0 (off)** until the bench trial passes, then 100 | It's a tunable, so it goes in the profile. 0 also serves as the recovery switch. |
| Timing | Type 255, inhibit = event timer | The supply current changes on every drive cycle. Without the inhibit, type 255 floods the bus (TPDO2 measured ~1200 f/s, 2026-09-16). |
| Setup failure | **Non-fatal**, like `enable_heartbeat` | A diagnostic must not stop the vehicle arming. On a refusal: log it, write the disable step, fall back to SDO. |
| Off means off | With `supply_pdo_ms` = 0, `prepare()` writes `disable_steps` | The mapping is volatile but survives until a power cycle. An interrupted bench trial would otherwise keep sending. |
| Freshness | Use TPDO3 when it is ≤ 4 periods old, else the SDO value, else NaN | This is the same STALE rule as the health rows. Nothing holds a stale value. |
| SDO monitor | Power cursor becomes `energy_wh` only. 40A4h and 409Bh stay in the slow sweep | The sweep is the fallback when TPDO3 is off, refused or stale. |
| Guard | No change | 1802h and 1A02h are admitted by rule, as TPDO comm and mapping (read path). Tests assert that the steps pass. |

## 4. Changes

| File | Change | State |
|---|---|---|
| `agv_core/drivers/canbus/cia301.py` | `TPDO3_COB_BASE/COMM/MAP` | built |
| `agv_core/drivers/canbus/supply_pdo.py` | Layout, `configuration_steps`, `disable_steps`, `decode`/`encode`. Bench CLI `show` and `trial --go` | built |
| `agv_core/drivers/canbus/canload.py` | Listen-only load meter: exact bits per frame, per-COB table, `--assume-armed`, `--add-tpdo3`, `--decode-tpdo3` | built |
| `tests/test_supply_pdo.py`, `tests/test_config.py`, `tests/run_all.py` | 52 checks; `EXPECTED_CHECKS` 897 → 949 | built |
| `profiles/agv-01.json`, `agv-02.json`, `agv_core/config.py` | `can.supply_pdo_ms` (0 or 20..60000), with schema, validation and refusal tests in `tests/test_config.py` | built |
| `amr_base/canopen.py` | `DriveTelemetry.supply_v/supply_a/t_supply`; Router entry for 0x380+n; `configure_supply_pdo(period)` (non-fatal), called from `prepare()` after `configure_pdos` | built |
| `agv_core/canmon.py` | `ENERGY_OBJECTS`; `store_supply()` puts a TPDO3 reading into the monitor store, so thresholds, the supply event and DriveStatus read it like an SDO value | built |
| `amr_base/drive_node.py` | Fresh TPDO3 goes into the monitor store at 10 Hz, before DriveStatus. Per-drive diagnostics: `tpdo3`, `tpdo3_age_s`, `tpdo3_hz` (WARN above 2× the expected rate), `tpdo3_rejected`; `supply_pdo_ms` on can/bus. The power round reads energy only once TPDO3 is on for both drives | built |
| `amr_line/line_follow_node.py`, `trip_log.py` | `power` rows gain `v_l/v_r` and become droppable (now 10 Hz). `power_summary` gains `v_min` (sag) | built |
| `amr_base/test/test_canopen.py` | Arm with the mapping refused → still STANDBY; off → disable written; decode via Router | built |

No `amr_interfaces` change: DriveStatus already has `left/right_bus_v` and `left/right_cur_a`.
A `colcon build` isn't needed for that; a service restart picks up the Python.

## 5. Test path

| Step | Who | Needs | Checks |
|---|---|---|---|
| A. Offline suite | done | nothing | `python3 tests/run_all.py`: 949 checks. `test_canopen.py` (+4 TPDO3 cases), `test_trip_log.py` |
| B. Baseline load | done | service running | `python3 -m agv_core.drivers.canbus.canload --seconds 10 --assume-armed --add-tpdo3 100` (listen only) |
| C. Bench trial | owner | **amr.service stopped**, vehicle on stands or E-stop in | `supply_pdo show`, then `supply_pdo trial --node 1 --go` and `--node 2 --go`. PASS = ~50 frames in 5 s, voltage 20–70 V and within 0.5 V of the SDO read. The trial undoes itself. |
| D. In service | owner | `supply_pdo_ms` 100 in `profiles/agv-01.json`, restart | `canload --seconds 10 --decode-tpdo3`: 0x381/0x382 at 10 f/s and live values. A load table during a run should show about 48 %. |
| E. Floor trip | owner | one LINE AUTO run | `trip_report.py`: power rows at ~10 Hz, current below zero while braking, voltage sag under acceleration |

Both drives read 1802h:01 = 4000 0380h + node on 2026-12-17. That is the factory default: VALID,
type 1 (synchronous). With no SYNC producer on this bus it never sends, so it counts as free. The trial's
first check wrongly treated "valid" as "in use"; it now also needs frames heard or an event-driven type.

Step C answers the one open question: whether the BLV-R accepts 40A4h and 409Bh in 1A02h.
The manual says yes, but the bench hasn't confirmed it.

## 6. Failure modes and recovery
- **The drive refuses the mapping** (SDO abort at step C or at arm). Effect: TPDO3 is disabled and
  values come from SDO as today. The vehicle arms normally. Recovery: none needed; set
  `supply_pdo_ms` to 0 to silence the log line.
- **TPDO3 floods** (inhibit not honoured). Effect: canload shows far more than 10 f/s per drive,
  the bus nears 60 %, and gyro SDO latency grows. drive_node's rate counter flags it. Recovery:
  set `supply_pdo_ms` to 0 and restart. `prepare()` then writes the disable step.
- **TPDO3 goes stale.** Effect: the value falls back to SDO within 4 periods (0.4 s), then NaN.
  Logs show `null`.
- **A bench trial is interrupted after enabling.** Effect: TPDO3 keeps flowing until the next arm or
  a power cycle. Recovery: the next service start writes either the mapping (on) or the disable
  step (off).
