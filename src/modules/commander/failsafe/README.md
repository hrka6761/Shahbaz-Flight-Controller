# Failsafe policy

No heartbeat for more than 3 s enters `CommsLostHold`; the 5 min timer starts on that transition. Recovery requires a valid heartbeat, explicit takeover, and a fresh command. Barometer loss starts an independent descent setpoint (+0.3 m/s NED); fresh in-range ToF advances to final landing. Simultaneous barometer/ToF or IMU loss enters `CriticalUndefined` without claiming a safe motor action. The 0.3 m/s value is a setpoint only. ToF range/age defaults need hardware validation.
