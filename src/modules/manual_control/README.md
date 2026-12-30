# Manual Control Gate

The module accepts only commands from the authenticated peer that currently owns the control lease. Both the command sample timestamp and the periodically refreshed `LinkStatus.timestamp` are checked against the Flight Controller monotonic clock; future-dated, expired, or stale snapshots fail closed.

Roll, pitch, and yaw are range-checked in [-1, 1], then receive deadzone, cubic expo, and a configured slew limit. Throttle is range-checked in [0, 1]. Sequence numbers must be non-zero and strictly increasing. A regressing monotonic clock re-latches takeover rather than allowing a large slew step.

After a link-loss interval above three seconds, old buffered commands are rejected until a fresh, valid command from the authenticated control owner explicitly carries `takeover_requested`. Invalid or stale packets cannot clear the latch. This module is a pure Host-testable gate; system integration must ensure that the takeover request bit is set only after the Commander/Wi-Fi control-claim path has accepted the operator's explicit request.

## Host verification

`manual_control_test.cpp` covers deadzone shaping, duplicate and stale commands, stale/future link snapshots, owner identity, axis/throttle bounds, conscious takeover, 50 non-zero commands without takeover, and monotonic-clock regression. Host tests do not establish end-to-end application takeover integration; that requires the integration work in T7.4/T8.5.
