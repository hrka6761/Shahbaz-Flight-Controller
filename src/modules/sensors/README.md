# Sensor Management

`DataValidator` checks finite values, caller-supplied physical bounds, monotonic sample age, and repeated unchanged values with a caller-selected tolerance and timeout. `VehicleIMU` applies sensor calibration/FRD rotation and emits coherent `SensorCombined` values with elapsed sample interval. `VehicleAirData` computes relative pressure altitude from an explicit ground reference; it does not depend on SHT30.

The current core is deterministic and independent of concrete sensor drivers. Full per-sensor stuck thresholds, 1 kHz integration fidelity, uORB publication, and host integration scenarios remain to be verified.
