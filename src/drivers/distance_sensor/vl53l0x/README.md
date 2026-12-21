# VL53L0X Result Contract

This task layer validates decoded range results and optional XSHUT control. It intentionally does not issue sensor register initialization commands because the project has not identified the exact module revision/register sequence. The integration must supply a verified status, quality, physical min/max range, and timestamps. Out-of-range, stale, invalid-status, or zero-quality readings produce an invalid message with no retained distance.

GPIO13 XSHUT is only configured when a GPIO backend is explicitly passed. GPIO1/INT is not used.
