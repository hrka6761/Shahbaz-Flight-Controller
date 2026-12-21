# Cooperative Work Queue

`WorkQueue` is a fixed-capacity (32 item) deadline queue with no runtime allocation. A platform task should call `run_one(now_us)` repeatedly and wait/yield when it returns false. Queue users inject a mutex and monotonic clock function; tests can inject `FakeClock` for deterministic deadlines.

`ScheduleNow`, `ScheduleDelayed`, `ScheduleOnInterval`, and `ScheduleClear` provide deduplicated scheduling, deadlines, recurring execution, and cancellation. The queue removes an item while holding its mutex, then calls `Run()` after unlocking. One consumer task per queue guarantees serialized callbacks; callbacks must remain bounded and must not block. Destroying a work item removes any pending entry, so the queue and clock context must outlive the work item.

`WorkQueueManager` maps the six standard queue IDs (`I2c0`, `Estimator`, `RateControl`, `FlightControl`, `Comms`, `System`) to queues. Registration is intended for startup before concurrent use. `ModuleBase` provides explicit start/stop state checks and a status hook.

The unit tests cover deterministic delayed and interval deadlines, duplicate scheduling, cancellation, and module lifecycle. Host CTest and scheduling concurrency/integration verification remain required before marking T2.3 passed.
