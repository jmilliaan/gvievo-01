"""The rear fields on the LINE layer: warned about and logged, never acted on here (cmd_mux stops)."""
import types

from amr_line import trip_log as tl


def test_the_node_reads_missing_data_as_lost_and_never_clear():
    from amr_line import line_follow_node as lf

    cls = next(c for c in vars(lf).values() if isinstance(c, type) and "_rear_field" in vars(c))
    msg = types.SimpleNamespace(occupied=False, data_ok=True, detail="", field=1,
                                nearest_m=float("nan"), bearing_deg=float("nan"))

    def read(m, age=0.0):
        return cls._rear_field(types.SimpleNamespace(_rf=m, _rf_t=100.0 - age), 100.0)

    assert read(msg) == (True, False, "")
    assert read(None)[:2] == (False, True) and read(msg, age=0.3)[:2] == (False, True)
    msg.data_ok, msg.occupied, msg.detail = False, True, "the rear scan is stale"
    assert read(msg) == (False, True, "the rear scan is stale")
    msg.data_ok, msg.nearest_m, msg.bearing_deg = True, 0.734, 95.0
    assert read(msg) == (False, False, "rear straight field occupied at 0.73 m, left")


def test_a_rear_row_reaches_the_trip_log():
    """AGV-1's port: nothing sent a row through the node's own builder."""
    from amr_line import job as lj
    from amr_line import line_follow_node as lf

    cls = next(c for c in vars(lf).values() if isinstance(c, type) and "_trip_log_rear" in vars(c))
    rows = []
    m = types.SimpleNamespace(data_ok=True, field=1, hitch_max_deg=2.04, beams=9, nearest_m=0.5,
                              bearing_deg=float("nan"))
    n = types.SimpleNamespace(_rf=m, _rf_logged=None, job=types.SimpleNamespace(state=lj.RUNNING, followed_m=1.234),
                              triplog=types.SimpleNamespace(add=lambda k, **f: rows.append(dict(f, k=k))))
    cls._trip_log_rear(n, 1.0, False, "x")
    cls._trip_log_rear(n, 1.1, False, "x")
    assert len(rows) == 1 and rows[0]["k"] == "rear" and rows[0]["near"] == 0.5 and rows[0]["bearing"] is None
    rows.append({"k": "tick", "job": "RUNNING", "t": 1.05})
    assert any("rear fields" in x for x in tl.rear_lines(rows))


def test_the_trip_report_sums_the_occupied_time():
    rows = [{"k": "tick", "job": "RUNNING", "t": 0.02 * k} for k in range(500)]
    rows += [{"k": "rear", "t": 0.0, "clear": True, "why": "", "field": 0},
             {"k": "rear", "t": 4.0, "clear": False, "why": "x", "field": 1, "travel": 2.0},
             {"k": "rear", "t": 6.0, "clear": True, "why": "", "field": 1}]
    text = "\n".join(tl.rear_lines(rows))
    assert "occupied 2.0 s of 10 s running, 1 times" in text and tl.rear_lines([]) == []
