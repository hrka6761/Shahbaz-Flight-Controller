# Commander

Header-only policy layer currently supplies arm gating, explicit landing requests, status timing, and a failsafe state machine. `tick()` receives monotonic timestamps and sensor/link validity from its caller. It does not subscribe to uORB, publish `LedControl`, or actuate the land controller itself; integration remains required before flight use.
