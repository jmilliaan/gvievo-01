"""The simulated towed trolley, against the vehicle's own field evaluation (amr_base.rear_fields)."""

import json
import math

import numpy as np
import pytest

from amr_base import rear_fields as rf
from amr_sim.towed_trolley import TowedTrolley

with open(rf.PATH) as fh:
    DOC = json.load(fh)
KINDS = sorted(DOC["trolley_1_reference"]["types"])
HALF, N = math.radians(105.5), 1267
ANGLES = np.linspace(-HALF, HALF, N)
MOUNT = (-0.3229, 0.0, math.pi)


def test_an_unknown_type_is_refused():
    with pytest.raises(ValueError, match="one of A"):
        TowedTrolley(DOC, "Z")


def test_the_trolley_swings_to_the_left_in_a_left_turn_and_the_lidar_sees_it_there():
    t = TowedTrolley(DOC, "A")
    for _ in range(400):
        t.move(0.02, 0.4, 0.15)
    assert 0.2 < t.phi < t.stop
    r = t.ranges(ANGLES, *MOUNT)
    k = int(np.argmin(r))
    assert MOUNT[1] + r[k] * math.sin(ANGLES[k] + math.pi) > 0.0, "nearest wheel on the vehicle's left"


@pytest.mark.parametrize("kind", KINDS)
def test_a_trip_with_a_trolley_never_occupies_the_fields_by_itself(kind):
    """Straight at normal and high speed, both turns: the hitch angle is found from odometry alone."""
    t, x = TowedTrolley(DOC, kind), rf.RearFields(rf.Fields.load(), 4, 2)
    rng, now, seen = np.random.default_rng(0), 0.0, set()
    legs = [(0.45, 0.0, 25), (0.9, 0.0, 5), (0.4, 0.27, 5), (0.45, 0.0, 25), (0.9, 0.0, 5), (0.4, -0.27, 5),
            (0.9, 0.0, 15)]
    for v, w, secs in legs:
        for k in range(int(secs / 0.02)):
            now += 0.02
            t.move(0.02, v, w)
            x.odom(now, now, v, w)
            if k % 3 == 0:
                r = t.ranges(ANGLES, *MOUNT)
                r[~np.isfinite(r)] = 6.0
                x.scan(now, r + rng.normal(0.0, 0.01, N), -HALF, 2 * HALF / (N - 1), 0.05)
                occupied, ok, why = x.tick(now)
                if now > 0.2:
                    assert ok, why
                    assert not occupied, (kind, round(now, 1), round(math.degrees(t.phi), 1), x.field)
                    seen.add(x.field)
    assert seen == {rf.TURNING, rf.STRAIGHT}
