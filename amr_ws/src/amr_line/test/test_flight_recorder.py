"""amr_line.flight_recorder: the last seconds of ticks, written on demand, pruned."""
import csv
import os

from amr_line import flight_recorder as fr  # noqa: E402


def test_keeps_the_last_span_and_writes_a_csv(tmp_path):
    r = fr.FlightRecorder(str(tmp_path), span_s=1.0, rate_hz=10.0, keep=2)
    assert r.dump("nothing yet") is None
    for i in range(25):
        r.add(t=i, job="RUNNING", engine="run", e_used_mm=i, extra="ignored")
    path = r.dump("DONE track lost: the tape", now=0)
    rows = list(csv.DictReader(open(path)))
    assert [int(x["t"]) for x in rows] == list(range(15, 25))
    assert os.path.basename(path).endswith("done-track-lost--the-tape.csv")
    for k in range(3):
        r.dump(f"kink {k}", now=k + 1)
    assert len(os.listdir(r.dir)) == 2


def test_measured_rpm_and_torque_columns_follow_the_setpoints(tmp_path):
    r = fr.FlightRecorder(str(tmp_path))
    r.add(t=1, left_rpm="1200", right_rpm="-1200", left_rpm_act="1185", right_rpm_act="",
          left_tq_pct="61.2", right_tq_pct="")
    f = fr.FIELDS
    assert f.index("right_rpm") + 1 == f.index("left_rpm_act")
    assert f[f.index("left_rpm_act"):f.index("left_rpm_act") + 4] == (
        "left_rpm_act", "right_rpm_act", "left_tq_pct", "right_tq_pct")
    row = next(csv.DictReader(open(r.dump("x", now=0))))
    assert (row["left_rpm_act"], row["right_rpm_act"], row["left_tq_pct"]) == ("1185", "", "61.2")
