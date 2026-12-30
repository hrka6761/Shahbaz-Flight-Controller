# Commander and Failsafe Policy

## Communications loss

A missing valid GCS heartbeat for **more than 3 seconds** enters `CommsLostHold`; the five-minute timer starts at that exact transition timestamp. Recovery requires all three conditions: a valid heartbeat, an accepted explicit takeover, and a fresh command. Without recovery, the machine requests `LandAfterTimeout` after 300 seconds from the hold-entry timestamp.

## Sensor failures

- **VL53L0X invalid while MS5611 is valid:** report the sensor fault; remain on the barometric path. ToF does not independently trigger landing.
- **MS5611 invalid:** immediately enter the emergency descent path, independently of the communications timer. Until a fresh, finite ToF sample in the configured 0.03–2.0 m software range is available, expose a NED-down `+0.3 m/s` vertical-speed setpoint. This is a target, not a measured or guaranteed descent rate.
- **Fresh valid ToF after barometer failure:** enter `TofFinalLand` and expose the accepted range sample for the final-landing controller. Stale, future-dated, non-finite or out-of-range ToF samples are never exposed. If ToF becomes stale again while the barometer remains failed, return to the open-loop descent-setpoint stage.
- **MPU6050 invalid:** enter `CriticalUndefined`. The v1 policy does not infer a safe automatic motor action or force an immediate four-motor cut.
- **VL53L0X unavailable or stale during barometer failure:** remain in the +0.3 m/s NED-down descent-setpoint stage; never consume the stale range. Only a fresh, valid in-range ToF sample advances to final landing. This setpoint is not proof of safe physical descent and requires HIL validation.
- **SHT30 failure:** not an input to Commander control policy and does not change flight control.

The output also carries an independent reason code: `CommunicationsLoss`, `BarometerFailure`, `TofFailure`, `ImuFailure`, or `BarometerFailure`; a ToF-only fault with a healthy barometer is reported without initiating landing. The +0.3 m/s value is only a setpoint. The software range bounds are provisional and require T4.3/HIL confirmation; neither the range nor the setpoint is evidence of physical descent performance.

## Commander lifecycle

Arming requires a passing `HealthResult` and an explicit arm call. Auto takeoff and auto land require explicit requests. A valid `VehicleLandDetected` landed indication disarms in the same Commander tick when `Landing` is active.

Flight time starts only on a valid `landed: true -> false` edge while armed. Time spent armed on the ground is excluded. Confirmed landing or explicit disarm freezes the final duration; the next liftoff edge resets it.

## Status LEDs

Green is requested only while the application link is fresh, connected and heartbeat-valid and Commander is not in failsafe. Red blinking is requested for an invalid/stale/lost application link or active failsafe. RSSI quality alone—including `Critical`—does not initiate landing.

## Host verification

`commander_test.cpp` uses deterministic monotonic timestamps to cover the 3-second boundary, 5-minute hold, recovery gating, immediate barometer-failure response, ToF freshness/range transitions, undefined sensor combinations, IMU critical handling, same-tick landing disarm, liftoff-edge flight timing, explicit AUTO requests, LED policy and actuator-fault latching.

Host tests validate state and output contracts only. They do not prove the real actuator response, ToF operating range, 0.3 m/s physical descent rate, LED electrical behavior or flight stability. The runtime uORB/WorkQueue adapter and system composition remain part of the integration work in T8.5.
