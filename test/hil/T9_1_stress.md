# T9.1 — Propeller-free bench stress record

Run only after T8.5 is accepted. Remove all propellers, secure the frame, and have an independent power cutoff available. Log firmware/board revisions, operator, supply setup and raw PWM/serial traces.

1. Establish idle baseline for rate-control period, p99 jitter, overrun count, I2C error count and per-core CPU load.
2. Apply sustained Wi-Fi traffic and second-client connection attempts while manually tilting the secured frame in roll ±, pitch ± and yaw ±.
3. For each axis, compare measured PWM deltas with the allocator sign table and motor map. Do not infer correctness from motor spin alone.
4. Disarm during activity and verify outputs return to the measured safe state.

| Criterion | Result |
|---|---|
| Rate-control jitter under Wi-Fi load | pending; must be <1.5 ms |
| Overruns | pending; must be 0 |
| Six-axis PWM sign matrix | pending; attach trace |
| Disarm safe output | pending; attach trace |
| I2C errors and resets | pending; report counts |
