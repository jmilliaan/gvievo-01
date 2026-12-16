# Home page for machine operators, and a 1 s START press

Owner, 2026-12-10. Sections 1 to 6: built in `f877b04`, running on AGV-2 since 2026-12-10. Section 7 (gap fix):
planned, not built. The AGVs' panels are 1024x768, not the 1280x720 written below.

## 1. Who reads the screen

| Reader | When | Needs |
|---|---|---|
| **Home/station operator** | No trip, at HOME, at ATT | Ready / not localized / position, trolleys to prepare |
| **Machine operator** | A trip is on, ATT left | Which machine, what to do with the trolley, which button |

So the page has two faces. With no trip it stays as today. During a trip it is one full-height trip view; Position,
At home, line position and the standing list are not on it. The tile keeps priority for what must not be hidden:

1. Emergency, FAULT, and needs-a-restart: today's tile, with the machine added ("di BTU 1").
2. The trip view.
3. Today's tile.

A lost scan match (a LOC_ warning) during a trip does not take over: the AGV drives on tape and wheels then. It stays
on the Alarms page. A hold or fault that really stops the AGV still shows.

A "Detail" button shows today's page for 30 s. The engineer's "More" section stays below.

## 2. The trip view

One huge machine name (about a third of the height, readable from several metres), one action, numbered steps.

    +--------------------------------------------------------------+
    | BERHENTI DI                                        AUTO      |
    |                                                              |
    |   BTU 1                                 [panel drawing,      |
    |                                          START ringed green] |
    |   TUKAR TROLI                                                |
    |   1. Lepas troli kosong                                      |
    |   2. Pasang troli penuh                                      |
    |   3. Menjauh, lalu TEKAN & TAHAN START (hijau) 1 detik       |
    |                                                              |
    | Berikutnya: HOME                                             |
    +--------------------------------------------------------------+

| Situation | Colour | Big | Explainer |
|---|---|---|---|
| Driving to a machine | green | MENUJU **BTU 1** | Jangan menghalangi jalur AGV. |
| Stopped, swap | yellow | **BTU 1** | TUKAR TROLI. 1 Lepas troli kosong. 2 Pasang troli penuh. 3 START |
| Stopped, two facing machines | yellow | **BTU 24 + BTU 15** | TUKAR TROLI DI KEDUA MESIN, then one START |
| Stopped, release, more releases to come | yellow | **MRU 1** | LEPAS SATU TROLI. Troli lain tetap terpasang. START |
| Stopped, release, **U-turn next** | yellow, black/yellow border | **STU 9** + U-turn icon | AGV AKAN BERPUTAR DI SINI. 1 Lepas SEMUA troli, jauhkan dari AGV. 2 Semua orang mundur. 3 START |
| Warning horn before the U-turn, and turning | yellow border, icon animated | AGV BERPUTAR | JANGAN MENDEKAT |
| Stopped, take | yellow | **STU 9** | AMBIL TROLI PENUH. 1 Pasang troli. 2 START |
| Horn after START | green | AGV AKAN JALAN | Menjauh dari AGV. |
| Scanner field occupied | yellow | ADA HALANGAN, **BTU 1** small | Jauhkan orang / barang. AGV jalan sendiri. |
| Waiting for the other AGV | yellow | MENUNGGU AGV LAIN | Jangan tekan apa pun. AGV jalan sendiri. |
| Any other hold | today's tile | + machine | + Panggil operator AGV. |
| Last machine done | green | KEMBALI KE HOME | Jangan menghalangi jalur AGV. |
| ATT (home operator) | yellow | **ATT: PASANG 2 TROLI** | Untuk BTU 2, BTU 1. START |
| HOME after a trip (home operator) | yellow | **LEPAS SEMUA TROLI** | START. AGV tidak bergerak. |

START line, always the last step: **Menjauh dari AGV, lalu TEKAN & TAHAN tombol HIJAU (START) 1 detik.** At a machine:
"Klakson berbunyi, lalu AGV jalan." Nothing on the page starts the AGV.

When a START at a stop is refused, the reason shows under the steps.

**U-turn icon:** inline SVG, the AGV from above with a circular arrow. CW and CCW are two drawings, not one mirrored by
CSS (the label "SEARAH JARUM JAM" / "BERLAWANAN ARAH JARUM JAM" goes with each). The direction comes from the trip's own
U-turn (`Trip.uturn()["direction"]`), never from a table of machines. All eight machine U-turns are CW today; CCW is
drawn and tested, not yet met on the floor.

**When "U-turn next" is true:** this stop is the release of the trip's farthest machine. A pair's first release is not.

## 3. Where the data comes from

The page knows only `stop_where` ("R3-14") today. Parsing the trip's display text is fragile, so `LineState.msg` gets four
fields (APPEND ONLY), filled by the job from `Trip.plan` and `served`:

| Field | Example |
|---|---|
| `serve_machines` | "BTU1", "BTU24 BTU15"; the machine now or next; "" none |
| `serve_work` | attach, swap, release, take, home |
| `serve_stopped` | true parked at it, false on the way |
| `serve_uturn` | "cw" / "ccw" if the next START leads to a U-turn, or one is running; else "" |

`trip_machines` ("BTU2 BTU1") is a fifth, for ATT's trolley count. The server decides the view (`alarms.trip_view()`,
beside `home_tile()`), the page draws it.

The message change needs an `amr_interfaces` build on each AGV, then a restart. With an install not rebuilt, the node
skips the fields and the page shows today's tile (the `hasattr` pattern already used for `start_held`).

## 4. START held 1 s

In `panel_io.PanelAdapter`, so every user of START gets it: new optional profile key `panel.start_hold_s`, 0 when absent
(today's behaviour), 1.0 in both profiles, allowed 0 to 3.

- The START edge is published once the button has been held for the time, timed on fresh DIO images from its own press.
- It fires while still held, once per press. Letting go early does nothing.
- An invalid or stale image, RESET held, or the edge guard's "another input changed" cancels it: press again.
- A button already down at power-up never counts (as today).
- E-stop and RESET are unchanged and immediate.

**One thing it breaks unless changed:** At home from the panel (START + RESET, 1 s) waits for the START edge, which would
now come late or never. `HomeCombo` takes its own edge from `start_held` instead, so it stays 1 s.

It applies everywhere START is used: machines, ATT, HOME confirm, resume after a hold.

**Already started on AGV-1 (reported by its session, 2026-12-10):** uncommitted edits there add the same key,
`panel.start_hold_s`, at 0.5 s, with tests. Build from that diff (reviewed against the rules above) rather than a second
version, and set 1.0 on both.

## 5. Work

| # | Item | Files |
|---|---|---|
| 1 | START hold + HomeCombo | `panel_io.py`, `home_combo.py`, `line_follow_node.py`, `config.py`, both profiles |
| 2 | LineState fields | `LineState.msg`, `job.py`, `trip.py`, `line_follow_node.py` |
| 3 | View decision, Indonesian text | `alarms.py`, `adapter.py` |
| 4 | Trip view, icons | `home.html`, `amr.css` |
| 5 | Operation manual, RUNBOOK: 1 s START, new screens | docs |

Tests: hold 0.9 s no / 1.0 s once / tied down / image gap / RESET held / combo still 1 s; every row of section 2 from
a real compiled trip (swap, facing pair, release pair, take, CW, CCW); emergency and fault still win; a screenshot of each
view at 1280x720 with nothing below the fold.

Order: 3 and 4 first with fake data, screenshots to the owner for the wording, then 1 and 2, then floor checks on AGV-2,
then AGV-1 (after its shared-map switch, so one change at a time).

Floor check, AGV-2: short tap does nothing; 1 s starts; START+RESET at home still works; one ROW3 trip; one STU7-10 trip
with the U-turn screen; E-stop pressed at a machine shows the emergency tile.

## 6. For the owner

1. Trolley wording at a swap: empty off then full on? Assumed from the contract.
2. Does the 1 s also apply at HOME and ATT? Assumed yes, one rule everywhere.

## 7. Gap fix (2026-12-10, planned, not built)

### 7.1 Going to ATT (owner)
"ATT" means nothing to a machine operator. Driving there: `MENUJU` / **POSISI TROLI KOSONG** (two big lines).
Field hold on the way: "Menuju posisi troli kosong". Parked there: top line POSISI TROLI KOSONG, big
**PASANG n TROLI** as now. `alarms.trip_view()` only.

### 7.2 Holds in Indonesian
A trip hold that `trip_view()` does not know falls back to the English tile. Instead, yellow **AGV BERHENTI**,
top line "Menuju BTU 1" / "Di BTU 1", one cause line and one action:

| Hold cause | Cause line | Action |
|---|---|---|
| `operator` | Tombol RESET ditekan. | Menjauh, lalu START |
| `estop`, emergency NORMAL again | Tombol darurat sudah dilepas. | Pastikan aman, lalu START |
| `manual` | Selektor di MANUAL. | Panggil operator AGV. |
| `off_tape`, `relocate`, `position` | AGV keluar jalur / posisi tidak pasti. | Panggil operator AGV. |
| `payload`, `trolley` | Troli belum dipastikan lepas. | Panggil operator AGV. |
| anything else, unknown causes too | AGV perlu diperiksa. | Panggil operator AGV. |

Only the first two draw START. A FAULT, an ERROR row and an active emergency keep the red tile. Detail still
shows the English tile for the AGV's own operator.

### 7.3 Red tile during a trip
Emergency and fault tiles get one extra line: "Di / menuju BTU 1. Panggil operator AGV." `home_tile()` returns it as
`where`; no fresh line state, no line.

### 7.4 A refused START says why
- At a stop the reason is only in LineState.message's text. In a hold that waits for Start a refused press is dropped
  with no reason shown and no event. So the job must report it.
- `LineState.msg`, APPEND ONLY: `string start_refused`, a code: field, tape, position, drives, supply, trolley, panel,
  manual, lease, other. Set by a refused press or a cancelled warning; cleared by the next press, by the job leaving
  that hold, and after 15 s.
- `job.py`: one helper, called from `_start`, `_station_tick`, `_hold_tick`, `_recover_tick`, `_premove_cancel`. The
  codes come from beside `_prerequisite()`'s texts, never from parsing them. The station's `OrderState.start_refused_*`
  (contract) does not change. Motion rules do not change.
- Page, red line under the steps: "START ditolak: ada orang atau barang di dekat AGV." (field), "...: selektor harus di
  AUTO." (manual), "...: garis tidak terbaca." (tape), otherwise "...: panggil operator AGV."

### 7.5 U-turn at a swap, take or attach: no fix needed
In both shared missions a U-turn always comes straight after the trip's last release, which already warns. Add a test
over both missions that fails if that ever stops being true.

### 7.6 Order
1. Web only (7.1, 7.2, 7.3, 7.5): `alarms.py`, `home.html`, `amr.css`, `test_trip_view.py`. Screenshots at 1024x768 to
   the owner for the wording. Restart when idle.
2. 7.4: message, job, node, page, tests. `amr_interfaces` build, then restart when idle. An install not rebuilt shows no
   reason (the `hasattr` pattern).
3. Operation manual and RUNBOOK; then AGV-1.

Floor check, AGV-2: the ATT leg's text; Reset mid-trip; MANUAL mid-trip; E-stop at a machine then released; START with
somebody in the field at a stop.
