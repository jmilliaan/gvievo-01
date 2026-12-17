# MLS "ghost" track: one tape read as two (AGV-2, AGV-1)

After some power-ups, the SICK MLS reports two tracks about 17-21 mm apart on a single 25 mm north tape. It lasts
until the sensor's power is cycled; NMT Reset Node and a service restart do not clear it. The double reading
keeps J-N's order from being taken, and on 17 Dec it turned both AGVs left at J-S towards STU (AGV-2 09:04,
AGV-1 13:51).

- Software guards (gvievo-sub 1e4a283, gvievo-main 89a012d): a hold on a doubled tape (DOUBLE_TRACK_M) and a
  stop at J-N before J-S (CHAIN_HEAD_LATE_M). Alarm LINE_DOUBLE_TRACK: power-cycle the AGV standing on the tape.
- Polarity lock 202Dh:05 = 1 (bba084c): kept, but it did NOT prevent the ghost (AGV-2 14:17, live polarity north).
- Cause still open: SICK support request in `sick-support-request.md`.

Files:
- `sick-support-request.md`: the draft to SICK (add AGV-1's serial and firmware, and your contact details).
- `agv2-mls-sdo-readout-20261217.txt`: AGV-2's MLS identity and settings, read by SDO with the service stopped.
- `agv2-pass-att-jn-js-x2-20261217.jsonl.gz`: a healthy MANUAL pass ATT -> J-N -> J-S -> X2 and back
  (tools/mls_record.py, line centre points with wheel counts). J-N splits cleanly over 0.4 m; J-S opens 7 cm later.
- `../operating_instructions_mls_en_im0076568.pdf`: the SICK manual (8.4.5 track optimisation, 8.4.6 diverters).

Check a sensor by hand: `tools/mls_check.sh "label"` (read-only, 5 s: ONE TRACK or DOUBLE, plus polarity).
