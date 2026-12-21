# EKF Aid Sources

`EkfModule` combines the relative barometric altitude with downward ToF HAGL using a configurable smooth transition and signal quality weighting. A stale/invalid ToF falls back to fresh barometer altitude; a stale/invalid barometer rejects the position output. ToF HAGL remains a separate `hagl_m` quantity and is not conflated with local NED `z_m`.

The transition bounds must be selected from measured overlap behavior and sensor conditions. Vertical velocity aid, delayed measurement replay, and full uORB/WorkQueue module integration remain outstanding.
