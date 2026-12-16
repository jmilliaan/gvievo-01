# Home page for machine operators, and a 1 s START press

Owner, 2026-12-10. Plan only, nothing built. Both AGVs.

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

**2026-12-16 (owner): 0.3 s on AGV-1** (6 DIO scans at 20 Hz); the page then says "sebentar" instead of a time.
At home (START + RESET) is 0.5 s, was 1 s.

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
