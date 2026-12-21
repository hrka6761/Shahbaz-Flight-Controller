# Manual Control Gate

The module accepts only valid link/heartbeat state, fresh Flight Controller receive timestamps, and increasing sequence numbers. Roll/pitch/yaw receive deadzone, cubic expo, and a configured slew limit; throttle remains normalized in `[0,1]`. After a link-loss interval above three seconds, old buffered commands are rejected until a fresh command explicitly requests conscious takeover.
