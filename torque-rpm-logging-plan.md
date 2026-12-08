# Drive torque and rpm logging on AUTO runs

2026-12-03. Status: **built, uncommitted**. `colcon build`, restart, bench check and one floor run still to do (§6).

## 1. Goal
Log each drive's measured torque (% of rated) and measured motor rpm, from both BLV-R drivers,
on every LINE AUTO run, next to the setpoints that are already logged.

## 2. Starting point
- **rpm** is already on the bus: TPDO1 = 6041h statusword + 606Ch velocity actual (motor r/min), at
  `freshness.feedback_hz` = 50 Hz, held in `DriveTelemetry.rpm`. The trip log stored it only
  converted to wheel rad/s (`wl`/`wr`). The flight recorder's `left_rpm`/`right_rpm` columns are
  **setpoints**, not measured values.
- **torque** was not read. 6077h "Torque actual value": INT16, read-only, PDO-mappable, in
  0.1 % of rated torque (`manuals/bldc/opman_can/blvr_canopen.md:1625`).
- The CAN bus runs at **125 kbit/s** (`profiles/agv-01.json` `bitrate`). That decides the transport.

## 3. Decisions

| Decision | Choice | Reason |
|---|---|---|
| Transport | 6077h added to **TPDO2**: `6064h i32 \| 1001h u8 \| 6077h i16`, 7 bytes | TPDO2 already goes out every period; 2 more bytes ≈ +1.6 kbit/s. A separate TPDO3 would add a frame per drive per period (≈ +7 kbit/s, 5–6 % of 125 k). The SDO monitor reads once a second while moving, which is too coarse. |
| Frame rate | unchanged: inhibit = event timer = feedback period (20 ms) | Type 255 also sends on every value change; the inhibit stops torque jitter from adding frames. This is the concern behind the survey's "no 6077h on a fast PDO" (`manuals/external-features-survey.md:225`). |
| Units / sign | **Driver terms**: rpm as 606Ch, torque % as 6077h / 10 | The setpoints already in the logs (`left`/`right`) are driver-terms motor rpm (`agv_core/kinematics.wheels_to_body`), so setpoint and measured values compare directly. An inverted motor reads negative for all three going forward. |
| Freshness | NaN (msg) / `null` (log) when the carrying frame is older than `max_age` | Diagnostics never hold a value. rpm follows TPDO1's age, torque TPDO2's. |
| Old mapping | `decode_tpdo2` accepts 5-byte frames, torque = None | Odometry never depends on the diagnostic field. |
| Profile | no new key; rate = `feedback_hz` | Avoids a schema change for a read-only diagnostic. |
| Guard | no `guard.py` change | 1800h–1BFFh mapping writes are already allowed by rule (read path). The step list still passes `rpdo.check_steps`. |
| Scope | LINE AUTO (trip log + flight recorder) | AGV-01's auto runs. Trackless/Nav2 missions have no per-run log; they get the fields on `/wheel_states` only. |

Safety: read-only diagnostics, outside the safety path. Nothing gates, ramps or decides on these values.

## 4. Changes

| File | Change |
|---|---|
| `amr_ws/src/amr_base/amr_base/canopen.py` | `MAP_TORQUE_ACTUAL`; TPDO2 entries 6064h/1001h/6077h; `decode_tpdo2` → `(pos, err, torque \| None)`; `DriveTelemetry.torque`; `drive_effort(link, now, max_age, nodes)` → `{node: (rpm, torque_pct)}`, NaN when stale |
| `amr_ws/src/amr_interfaces/msg/WheelStates.msg` | appended `float32 left_motor_rpm, right_motor_rpm, left_torque_pct, right_torque_pct` |
| `amr_ws/src/amr_base/amr_base/drive_node.py` | `_publish_wheels` fills the new fields (guarded by `hasattr` until amr_interfaces is rebuilt) |
| `amr_ws/src/amr_sim/amr_sim/fake_base_node.py` | sets the new fields to NaN: sim logs read "unknown", not 0 |
| `amr_ws/src/amr_line/amr_line/line_follow_node.py` | `_effort(now)` from a fresh `/wheel_states` (no new subscription); trip-log `tick` rows gain `rpm_l, rpm_r` (int) and `tq_l, tq_r` (0.1 %) |
| `amr_ws/src/amr_line/amr_line/flight_recorder.py` | columns `left_rpm_act, right_rpm_act, left_tq_pct, right_tq_pct` |
| `amr_ws/src/amr_line/amr_line/trip_log.py` | `drives_summary()` (RUNNING ticks per side: torque peak, p95, seconds above rated, rpm peak, mean \|setpoint − measured\|), a "drives while RUNNING" section in `report()`, `drives_csv()` |
| `tools/trip_report.py` | `--drives out.csv`: t, job, S, setpoint, measured rpm, torque per tick for Excel |

## 5. Tests
- `amr_base/test/test_canopen.py`: TPDO1/TPDO2 step layout incl. 6077h 16 bit, TPDO2 = 56 bits, inhibit = timer, every step passes the guard; decoder for 7- and 5-byte frames; `drive_effort` values and NaN on stale or legacy frames.
- `amr_line/test/test_trip_log.py`: a whole simulated trip carries `rpm_l/rpm_r/tq_l/tq_r` on every tick, NaN written as `null`; summary math (p95, over-rated seconds, HOLD excluded); older logs get no section; CSV header and rows; `trip_report.py --drives`.
- Results: focused 47 passed; amr_line suite 799 passed. Three amr_base failures are unrelated: the `ZONE_WAIT` hold policy (uncommitted station work) and two tests reading `.msg` files from `build/`.

## 6. Rollout (owner, on the vehicle)
1. `cd amr_ws && colcon build --symlink-install`, restart `amr.service` (msg change).
2. Bench: the vehicle arms normally (a refused 6077h mapping would fail arming). `candump can0,281:7FF,282:7FF` shows 7-byte frames at about 50 Hz. Check bus load before and after; expected +1–2 %.
3. One LINE AUTO run, then `tools/trip_report.py` (and `--drives run.csv` if wanted). Torque should read plausibly: one sign accelerating, the opposite decelerating, in each drive's own sign convention.

## 7. Failure mode and recovery
- **Drive refuses the 6077h mapping** → PDO configuration fails and the link does not arm.
  Recovery: remove `MAP_TORQUE_ACTUAL` from TPDO2's entries in `canopen.py` and restart. The decoder already accepts the old 5-byte frame, and the logs then show torque as `null`.
- **Torque frame stale or absent** → logs show `null`. Nothing else changes.
