Subject: MLS (order no. 1104468) reports two tracks on a single tape after some power-ups; cleared only by a power cycle

Dear SICK support,

We use the MLS line guidance sensor on two AGVs at the same site, connected over CANopen at 125 kbit/s with node ID 10, TPDO1 time-driven every 10 ms. After some power-ups, a sensor reports two tracks about 17-21 mm apart on a single, plain magnetic tape, and keeps doing so until its power is switched off and on. While it does, our vehicle cannot tell a real diverter from this false second track. On 17 Dec it caused a wrong turn at a flush diverter. We would like to understand the cause and how to prevent it.

1. Sensor (AGV 2; read by SDO on 17 Dec 2026)
- Order number (2019h): 1104468
- Identity (1018h): vendor 0x01000056, product code 0x00001100, revision 0x00000007, serial number 26280065
- Firmware V5 features available (IMU, temperature, event detection). We could not read the firmware version string (100Ah) with our tool and will send it if you need it.
- Mounting: horizontal, label up, 90 degrees to the direction of travel, near the vehicle centre. It is at its lowest bracket position; the field level on tape is 2,000-2,100 (track level 7).
- Tape: 25 mm, north pole up, everywhere on site. No markers.

2. Settings
- 2006h:01 variant TPDO1: 4 (Standard enhanced compensated). Variant 3 earlier showed the same symptom.
- 2006h:02 IMU: 1
- 2025h min. level: 300
- 202Dh:01 / 202Dh:02 first and last level: 30 % / 30 %
- 202Dh:03 averaging magnetic: 1
- 202Dh:05 tape polarity: 1 (north only; set on 17 Dec, see section 4)
- 2026h offset: 0. 2027h sensor flipped: 0. Markers (2028h): off.
- 1F80h NMT startup: 8. Heartbeat (1017h): 0.
- Temperature (2070h): 38 degC now; lifetime range 25-40 degC. No event latched (2080h:02/04/05 = 0).

3. The symptom
- On plain, straight 25 mm tape, the sensor reports #LCP = 3 or 6 with two line centre points about 17-21 mm apart, on almost every reading. When working normally it reports #LCP = 2 with one track.
  - Example at standstill on one tape: LCP1/LCP2 = +1/+22 mm. After a power cycle, at the same place: one track.
  - The pair keeps the same spacing through curves and stays at the same offset from the real tape.
- It is present from the first readings after the vehicle powers up, often while the vehicle stands still at its home position. It then lasts for the whole session.
- An NMT Reset Node (0x81) to the sensor does NOT clear it. Our software sends one at every start, about 1.5 s before reading tracks.
- Switching the sensor's supply off and on DOES clear it. Every time so far, the next session read one track.
- Line level, track level and line_good stay normal (track level 4-7) while it happens.

4. Occurrences (local time, UTC+7)
- AGV 2: 25 Nov, 11 Dec 10:02, 14 Dec 09:58, 17 Dec 09:04, 17 Dec 14:17.
  - Each time it was the first trip after a power-up: the first start of the day, or a start after an unexpected power loss (17 Dec 13:30).
  - 17 Dec 14:17 happened with 202Dh:05 = 1 (north only) already set. The live polarity bit read north throughout, so polarity detection does not explain it.
- AGV 1 (a second MLS of the same type, at the same site): 17 Dec 13:51, after an unexpected power loss. The pair was 13-20 mm apart. It cleared after the next power-up, at 14:03.
  - AGV 1's sensor runs variant 3 (Standard enhanced), so the symptom appears with variant 3 and with variant 4.
  - Read by SDO on 17 Dec: order number 1104468, revision 0x00000007, serial 26120062 (AGV 2: 26280065).
    Min. level 300, 202Dh:01/02 30/30 %, offset 0, not flipped, markers on, teach key locked, 202Dh:05 = 1.
    On tape: field level about 1,500 (track level 5), one track. So the symptom does not follow the variant
    or these settings.
  - AGV 1 had a latched magnetic-field event (2080h:02 = 2, 2080h:04 = 1). It was probably latched at its
    last start, when our software also logged a weak field right after the NMT reset.
  - With 202Dh:05 = 1 (north only), the TPDO1 polarity bit still read south on a few readings:
    7 of 1,427 on AGV 2 (14:17) and 14 of 16,881 on AGV 1 (15:34). Is that expected?
  - We will send both sensors' firmware version strings (100Ah) separately.
- On other days, the same sensors powered up normally and read one track all day.
- A test on 17 Dec could not reproduce it with a warm sensor: two power cycles, one with the sensor over tape and one over bare floor, both read one track.

5. Our questions
- What can make the MLS report a second line centre point about 20 mm from a single tape until its power is cycled, when a CANopen reset does not clear it? Is there internal state set at power-up, for example the interference field compensation of variants 2/4/5/7, the polarity detection, or a calibration, that could cause this?
- Does the supply ramp-up matter, for example after an unclean power loss or a slow rise of the 24 V supply? Is there a recommended power-up sequence, or a minimum off time?
- Is there an SDO command, other than a power cycle, that resets this state?
- Would different settings prevent it: variant 3 instead of 4, a higher min. level (2025h), or different first/last levels (202Dh:01/02)?
- Is a firmware update available that addresses this?

We can send the vehicle trip logs, which record the line centre points at 50 Hz for each affected trip, and the full SDO read-out. Next time the fault appears, we can capture the raw hall values (2000h) before power-cycling the sensor, if that would help.

Kind regards,
[name, company, contact]
