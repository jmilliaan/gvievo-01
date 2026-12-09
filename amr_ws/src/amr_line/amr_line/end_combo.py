"""End trip from the panel: Reset held END_HOLD_S under AUTO (manuals/trip-recovery-plan.md D2, owner
2026-12-09). Pure and clock-fed: monotonic seconds in, one "fire" out per hold.

A short Reset during a trip holds it and keeps it (job._reset_keeps_trip). Holding the same button on
ends it on purpose, as End trip on the Run page does:

    AUTO       only. Under MANUAL, Start + Reset held is At home (home_combo): Start held here starts over
    edges      Reset counts only from its own rising edge on a valid image: a level held since the
               baseline (a button tied down or stuck at power-up) never does
    once       one fire per hold; Reset is let go before the next can start
    anything   the panel invalid, the selector at MANUAL, Start held, Reset released: start over

It decides nothing about motion: the caller asks the job to end the trip, which it refuses with no
trip under way. Ending a trip only stops things.
"""

END_HOLD_S = 3.0


class EndPress:
    def __init__(self, hold_s=END_HOLD_S):
        self.hold_s = float(hold_s)
        self._since = None      # Reset's rising edge time while still held
        self._fired = False

    def tick(self, now, valid, auto, start_held, reset_held, reset_edge):
        """One panel message. True once, when Reset alone has been held hold_s under AUTO."""
        if not reset_held:
            self._since, self._fired = None, False
            return False
        if not valid or not auto or start_held:
            self._since = None
            return False
        if reset_edge and self._since is None and not self._fired:
            self._since = float(now)
        if self._fired or self._since is None:
            return False
        if now - self._since >= self.hold_s:
            self._fired = True
            return True
        return False
