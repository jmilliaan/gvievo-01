"""End trip from the panel: Reset alone held END_HOLD_S, selector AUTO or MANUAL
(manuals/trip-recovery-plan.md D2, owner 2026-12-09; 1.2 s and MANUAL too: owner 2026-12-22). Pure and
clock-fed: monotonic seconds in, one "fire" out per hold.

A short Reset during a trip holds it and keeps it (job._reset_keeps_trip). Holding the same button on
ends it on purpose, as End trip on the Run page does:

    alone      Start held with it starts over: under MANUAL, Start + Reset is At home (home_combo).
               Letting go of Start afterwards does not count either: Reset needs a new press
    edges      Reset counts only from its own rising edge on a valid image: a level held since the
               baseline (a button tied down or stuck at power-up) never does
    once       one fire per hold; Reset is let go before the next can start
    anything   the panel invalid, Start held, Reset released: start over

It decides nothing about motion: the caller asks the job to end the trip, which it refuses with no
trip under way. Ending a trip only stops things.
"""

END_HOLD_S = 1.2


class EndPress:
    def __init__(self, hold_s=END_HOLD_S):
        self.hold_s = float(hold_s)
        self._since = None      # Reset's rising edge time while still held
        self._fired = False

    def tick(self, now, valid, start_held, reset_held, reset_edge):
        """One panel message. True once, when Reset alone has been held hold_s."""
        if not reset_held:
            self._since, self._fired = None, False
            return False
        if not valid or start_held:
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
