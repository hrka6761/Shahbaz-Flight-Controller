# Commander Health Checks

Arm readiness requires fresh valid IMU, MS5611 air data, VL53L0X range, valid attitude and vertical estimates, an authenticated connected application link, and a valid GCS heartbeat. Wi-Fi association alone is insufficient. SHT30 is intentionally not an arm prerequisite.

Each required sensor sample must have a non-zero monotonic sample timestamp that is neither future-dated nor older than the configured maximum age (250 ms by default). The periodically refreshed `LinkStatus.timestamp` is checked separately from its last-heartbeat `timestamp_sample`; WifiLink remains authoritative for heartbeat timeout and authentication state. The evaluator returns a failure bitmask so the caller can report each failed check. A stale timestamp sets the aggregate `StaleData` bit and a source-specific bit (`ImuStale`, `BarometerStale`, `TofStale`, `AttitudeStale`, `VerticalEstimateStale`, or `LinkStale`), while invalid sensor and link states set their dedicated bits.

## Host verification

`health_checks_test.cpp` checks each required sensor and estimator prerequisite independently, rejects Wi-Fi association without an application heartbeat, and covers stale/future sensor and link timestamps plus zero monotonic time. SHT30 is not consulted by this evaluator and therefore cannot independently block arming.
