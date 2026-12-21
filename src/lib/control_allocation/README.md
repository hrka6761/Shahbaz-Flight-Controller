# Quad Control Allocation

`QuadAllocator` maps normalized roll, pitch, yaw, and thrust demand through a configurable four-row mixing matrix. The default symbolic Quad-X rows are `[+R,-P,+Y]`, `[-R,-P,-Y]`, `[+R,+P,-Y]`, and `[-R,+P,+Y]`; the physical yaw and thrust signs must be confirmed on the assembled frame with props removed.

Allocation desaturates roll/pitch first, shifts collective thrust into the remaining motor range, then scales yaw to fit. Motor outputs are clamped to `[0,1]`; positive/negative saturation flags are returned by axis for the rate controller. A symbolic matrix can be injected in unit tests.
