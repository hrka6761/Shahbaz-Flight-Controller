# ESC PWM Safety Gate

Four normalized motor channels map to GPIO4–GPIO7 through the platform PWM backend. Frequency, minimum, idle, maximum, disarmed pulse, and command age are all explicit configuration fields; no ESC pulse values are presumed calibrated. Output requires an armed, valid, unlocked state, a complete valid motor mask, finite `[0,1]` values, and a fresh sample timestamp. Invalid, stale, disarmed, or locked commands request the configured disarmed pulse.

Measure the actual ESC signal rate and pulse behavior in T8.3 with propellers removed before selecting production configuration.
