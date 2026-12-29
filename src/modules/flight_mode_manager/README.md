# Flight Mode Manager

The FlightModeManager generates a local NED TrajectorySetpoint from the
validated manual setpoint, current EKF state, landing detector, link state and
Commander status. It writes no actuator, torque, thrust, arm or disarm topic.

## Tasks

- **ManualAltitude:** roll/pitch sticks become bounded tilt setpoints and yaw
  becomes a relative yaw-rate command. The throttle axis is centered at 0.5;
  above center commands climb (negative NED vz), below center commands descent
  (positive NED vz). When the height stick returns to its deadzone, the task
  captures the current z once and holds that target until the next stick move.
  Stale or disconnected manual input is replaced by a neutral local altitude
  hold; cached stick values are never replayed. Descent speed is limited to the
  configured crawl speed close to the ground.
- **Takeoff:** only a fresh, explicit VehicleCommand::Takeoff selects the task.
  It captures the current z and requests a configurable height gain. Once the
  vehicle is within the target tolerance and vertical speed is settled, it
  returns to ManualAltitude hold. PositionControl recognizes the upward
  trajectory as a takeoff request and applies the same spoolup/ramp safety gate.
- **Descend:** selected by the explicit Land command or Commander Landing
  navigation state. It commands positive NED vertical speed, reduces to crawl
  speed near HAGL zero, and reports landing completion only after a fresh
  VehicleLandDetected::landed indication. Commander remains responsible for
  motor disarm.
- **FailsafeHold:** selected when Commander publishes CommsLostHold. It locks
  the current EKF z, keeps tilt at zero and ignores manual input. It remains
  active until Commander reports successful explicit takeover or transitions
  to Landing after its failsafe hold timeout.

## Failsafe ownership and recovery

Commander owns the 3 s no-heartbeat entry threshold and 5 min hold timer.
FlightModeManager does not run a second, competing timeout. On successful
recovery, ManualControl must accept the explicit takeover request, publish a
fresh ManualControlSetpoint, and Commander must return VehicleStatus.nav_state
to Manual before the manager restores manual control. Recovery also requires
the authenticated active-client identity, a non-stale link, and a fresh stick
setpoint; the pre-loss command is never replayed. Old setpoints are never
replayed.

The initial heartbeat grace period before Commander enters CommsLostHold is
also safe: if stick data becomes stale, ManualAltitudeTask generates neutral
attitude and locks the current altitude rather than holding an old tilt or
vertical-speed request.

## Fixed memory

Task objects live in a small fixed-size union. Mode changes explicitly destroy
the active trivial task and use placement construction in the union. Tasks
cannot own heap resources; no std::variant, std::function or dynamic container
is used in the control path. TaskUnion is compile-time bounded to 64 bytes.

## Runtime module

FlightModeManagerModule subscribes to ManualControlSetpoint,
VehicleLocalPosition, VehicleAttitude, VehicleLandDetected, LinkStatus,
VehicleStatus and VehicleCommand. Topic callbacks only wake a WorkItem on the
supplied flight-control WorkQueue. A 20 ms periodic wake checks freshness even
when publishers stop. Invalid/stale EKF, attitude or Commander status causes
an invalid TrajectorySetpoint to be published instead of reusing old data.

The module is an orchestration layer; Commander still owns arming, disarming,
the failsafe timer and the authorization to recover control. PositionControl
owns collective thrust; AttitudeControl and RateControl own their respective
inner loops.

## Verification limits

Host tests cover manual altitude lock/release, climb/descent signs, near-ground
crawl, explicit takeoff/land, takeoff completion, failsafe hold, takeover
recovery, Commander-to-task mapping, static task storage, uORB/WorkQueue
publishing, stale input expiry and callback-registration failure. Host tests do
not validate the 3 s/5 min timers themselves (Commander tests own those), Wi-Fi
handover behavior on physical phones, actual descent stability, or HIL/flight
performance. Those remain system-level validation.
