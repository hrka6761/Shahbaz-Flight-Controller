# Flight Mode Manager

The manager keeps one of four task objects in a fixed union: manual altitude, explicit takeoff, descent, or failsafe hold. Selection uses placement construction and fixed storage. Manual altitude maps throttle displacement to vertical speed and locks the current NED altitude when the stick returns to center. Failsafe hold commands zero tilt and holds vertical altitude only; it does not hold horizontal position.

Task switching allocation counts, integration with the takeoff ramp, and the complete failsafe timing/state policy remain to be tested.
