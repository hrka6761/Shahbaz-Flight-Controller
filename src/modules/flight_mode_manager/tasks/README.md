# Flight Tasks

The four in-place task types produce `TrajectorySetpoint` values from validated position and manual inputs. Manual altitude and takeoff/failsafe initialization fail when z is invalid. Descend uses a positive NED-down vertical-speed command. Rates, cruise/descent speeds, and transitions require project parameter bindings and integration tests.
