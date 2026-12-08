"""A hold never moves the junction state (2026-12-03, AGV-2 BTU5: a protective-field stop on J-N's split took
J-N and faulted J-S). The job hands the tape held=True in every held path - the hold, and the warning of a
resume from it - and held=False only while driving. The tape's side: test_site_chain (drive_with_hold)."""
from test_line_authority import inputs, make, run

from amr_line import job as lj


def spy(job):
    calls = []
    real = job.tape.steer

    def steer(sensor, tags, followed_mm, held=False):
        calls.append((job.state, held))
        return real(sensor, tags, followed_mm, held=held)

    job.tape.steer = steer
    return calls


def test_a_running_tick_steers_unfrozen():
    job = run(make())
    calls = spy(job)
    job.tick(inputs(now=102.0))
    assert job.state == lj.RUNNING and calls and all(not held for _s, held in calls), calls


def test_every_hold_tick_and_its_resume_warning_steer_frozen():
    job = run(make())
    calls = spy(job)
    job.tick(inputs(now=102.0, field_clear=False, torque_off=True))
    assert job.state == lj.HOLD and job.hold_cause == "field"
    for k in range(1, 20):
        job.tick(inputs(now=102.0 + 0.02 * k, field_clear=False, torque_off=True))
    t = 102.4
    while job.state == lj.HOLD and t < 110.0:  # the field clears: it resumes by itself, through the warning
        t += 0.02
        job.tick(inputs(now=t))
    assert job.state in (lj.ARMED, lj.RUNNING), job.reason
    held_states = {s for s, held in calls if held}
    assert lj.HOLD in held_states, calls
    assert all(held for s, held in calls if s in (lj.HOLD, lj.ARMED)), [c for c in calls if not c[1]]


def test_a_hold_for_a_person_steers_frozen_too():
    job = run(make())
    calls = spy(job)
    job.tick(inputs(now=102.0, drives_fresh=False))
    assert job.state == lj.HOLD
    for k in range(1, 10):
        job.tick(inputs(now=102.0 + 0.02 * k))
    assert calls and all(held for s, held in calls if s == lj.HOLD), calls
