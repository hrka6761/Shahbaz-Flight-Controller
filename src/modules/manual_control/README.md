# Manual Control Gate

The module accepts only commands from the authenticated peer that currently owns the control lease. Both the command sample timestamp and the periodically refreshed `LinkStatus.timestamp` are checked against the Flight Controller monotonic clock; future-dated, expired, or stale snapshots fail closed.

Roll, pitch, and yaw are range-checked in [-1, 1], then receive deadzone, cubic expo, and a configured slew limit. Throttle is range-checked in [0, 1]. Sequence numbers must be non-zero and strictly increasing. A regressing monotonic clock causes the current command to be rejected rather than producing a large slew step.

After a link-loss interval above three seconds, WifiLink raises `LinkStatus.awaiting_takeover`. The gate latches that state and accepts no buffered stick command until WifiLink clears it after an explicit, accepted `MAV_CMD_USER_1` ownership claim. The first accepted stick command must also be fresh and belong to the newly active authenticated peer. The module does not infer a takeover from a client-supplied flag; the accepted control-lease state is the authority.

## Host verification

`manual_control_test.cpp` covers deadzone shaping, duplicate and stale commands, stale/future link snapshots, owner identity, axis/throttle bounds, accepted takeover, 50 non-zero commands while takeover remains pending, and monotonic-clock regression. Host tests do not establish end-to-end app-to-controller takeover integration; that remains part of the system integration work in T8.5.


The manual-control sequence window is reset when `LinkStatus.control_lease_generation` changes. This makes replay protection session-scoped even when a reconnect reuses the same client ID; `awaiting_takeover` remains a compatibility fallback for Host fixtures without a generation value.
