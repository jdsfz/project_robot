"""
D disconnect policy (T-C D reply #90): when a lost D link switches auto mode off.

Agreed with D (docs/parts/D_대시보드/협업요청.md, P1): 10 s after the D connection is lost,
auto mode goes off (no new dispatch), the open mission goes on, and a reconnect does not
switch auto mode on again.

C 임의, 다른 파트 미합의 (C's own reading of the points D's answer leaves open):

- The 10 s start when C closes the connection. A closed socket is noticed at once. A
  silent loss (cable, frozen D) is first noticed by d_link.IDLE_TIMEOUT_SEC: 5 s without
  a line, so auto mode goes off about 15 s after the last data.
- Exactly 10 s counts as expired. The clock is monotonic, not ROS time.
- "Connected" is an accepted request connection. D has no authentication, so any TCP
  client counts, and any reconnect before 10 s ends the outage. A connection refused as
  busy does not count.
- Never connected in this run of C, or d_tcp_enable false: the policy does nothing. (After
  a restart of C auto mode is off anyway, reason restart.)
- While expired, auto_on over the ROS test service is refused too.
- The operator (or D) switches auto mode on again after the reconnect.

No ROS, socket or DB here. The TCP thread reports up() and down() at the moment they
happen; the executor asks. So a slow executor cannot miss an outage that ended before it
looked, and queued link events never decide.
"""

import threading
import time

LIMIT_NS = 10 * 1_000_000_000


class DOutage:
    """Thread-safe record of the current outage and of the auto-offs still to be saved."""

    def __init__(self, limit_ns=LIMIT_NS, clock=time.monotonic_ns):
        self.limit_ns, self.clock = limit_ns, clock
        self._lock = threading.Lock()
        self._down_ns = None     # when the connection was lost; None: connected or never
        self._counted = False    # this outage has expired and is counted in _owed
        self._owed = 0           # expired outages whose auto-off is not saved yet

    def _expired(self, mono):
        """Under the lock: whether the present outage has expired; count it once."""
        if self._down_ns is None or mono - self._down_ns < self.limit_ns:
            return False
        if not self._counted:
            self._counted, self._owed = True, self._owed + 1
        return True

    # ------------------------------------------------------------ TCP thread
    def up(self):
        """D connected. An outage that had expired by now still owes its auto-off."""
        with self._lock:
            self._expired(self.clock())
            self._down_ns, self._counted = None, False

    def down(self):
        """D's connection was closed, by either side."""
        with self._lock:
            self._down_ns, self._counted = self.clock(), False

    # -------------------------------------------------------------- executor
    def blocked(self, mono):
        """Whether auto mode must stay off now: expired outage, or its off not saved."""
        with self._lock:
            return self._expired(mono) or self._owed > 0

    def settle(self, mono, turn_off):
        """
        Call turn_off() -> bool once per expired outage; again later if it failed.

        Return None when nothing was owed, else what turn_off returned. It runs outside
        the lock, so it may ask blocked().
        """
        with self._lock:
            self._expired(mono)
            owed = self._owed
        if not owed:
            return None
        saved = bool(turn_off())
        if saved:
            with self._lock:
                self._owed -= owed      # one expiring meanwhile stays owed
        return saved
