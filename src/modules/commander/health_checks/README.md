# Commander Health Checks

Arm readiness requires fresh valid IMU, MS5611 air data, VL53L0X range, valid attitude and vertical estimates, an authenticated connected link, and a valid application heartbeat. SHT30 is intentionally not an arm prerequisite. The evaluator returns a bitmask so the caller can report each failed check.
