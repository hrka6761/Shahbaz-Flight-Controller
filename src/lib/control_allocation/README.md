# Quad Control Allocation

`QuadAllocator` maps normalized body roll, pitch and yaw torque demands through a configurable four-row mixing matrix. The default symbolic Quad-X rows are `[+R,-P,+Y]`, `[-R,-P,-Y]`, `[+R,+P,-Y]`, and `[-R,+P,+Y]`. The physical motor order and yaw/torque signs are not asserted by this symbolic mapping; they must be measured on the assembled frame with propellers removed.

## Allocation priority

1. Roll and pitch are scaled together only when their combined motor span exceeds the available unit range. Their relative demand is preserved.
2. Collective thrust is shifted only as much as required to fit the motor interval left by roll/pitch.
3. Yaw is scaled into the remaining headroom; it is the first rotational axis sacrificed.
4. Motor commands are bounded to `[0,1]`.

The result reports per-axis positive/negative saturation flags, roll/pitch and yaw retained scales, achieved mean motor command, and a limiting reason. The matrix is rejected unless all coefficients are finite, each control column has bidirectional authority, and the three columns are linearly independent. A failed reconfiguration leaves the last accepted matrix intact.

The allocator uses wider intermediate arithmetic to keep finite float demands bounded through desaturation. Thrust demand must be in `[0,1]`; non-finite inputs and out-of-range thrust are rejected with an invalid result.
