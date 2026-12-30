# Cooperative Work Queue

## Queue contract

`WorkQueue` uses fixed storage for 32 entries and performs no runtime allocation. Its scheduling state is protected by the injected `platform::Mutex`. There is one serialized consumer per queue: `run_one(now_us)` returns false while another consumer is executing a callback. Callbacks run outside the queue lock and must be bounded and non-blocking.

`ScheduleNow`, `ScheduleDelayed`, `ScheduleOnInterval`, and `ScheduleClear` support immediate, delayed, periodic, and cancellation operations. Duplicate schedules coalesce to the earliest pending deadline. Periodic deadlines are measured from callback completion; a zero interval and an overflowing absolute deadline are rejected.

Cancellation while an item is queued removes it. Cancellation while its callback is running also clears its periodic interval, preventing an automatic repeat after the callback returns. A callback may explicitly schedule itself again. A running item occupies one of the 32 capacity slots, so a periodic item always has room for its next entry unless it was explicitly queued by its callback.

The queue exposes its next deadline and a bounded timeout for `TaskNotify::wait()`. If task-context `schedule()` returns `WakeFailed`, the item remains queued; the caller must restore a functioning notification path and schedule the item again to retry the wakeup.

`WorkItem::ScheduleNowFromIsr()` is the only ISR scheduling entry point. It uses a fixed eight-slot pending array protected by an injected `platform::IsrCriticalSection`; it never takes the queue's task mutex or allocates memory. The ESP32-S3 backend implements this contract with a FreeRTOS `portMUX` critical section in task and ISR context, so the target does not rely on lock-free pointer or boolean atomics. Repeated events for one item coalesce. The queue notifies its runner using `TaskNotify::notify_from_isr()`. A queue without an ISR critical-section provider rejects ISR scheduling with `WakeFailed`. If ISR notification fails, the pending item remains in the fixed queue; an already-armed periodic deadline can wake the runner and drain it. Drivers should therefore keep a bounded periodic fallback when they rely on this path. `ScheduleClear()`, detach, runner stop, and item destruction are task-context operations; the owning interrupt source must be disabled before the work item or queue is destroyed.

## Task runner

`WorkQueueRunner` binds one queue to one `platform::Rtos` task, one `TaskNotify`, and one completion `BinarySemaphore`. It repeatedly runs due work, then waits either until the next deadline or until new work is scheduled. Notifications prevent a newly scheduled item from being missed while the runner is waiting. `stop(timeout_us)` requests task exit and waits for completion; it must be called by the lifecycle-owning task, not by a callback or ISR.

Task name, stack size, priority, and core affinity are supplied by the caller. Core affinity, task priority, and stack sizing must be selected only after target task inventory and measurements; this component does not assign a policy. The queue, runner, notification, completion semaphore, and all work items must outlive the task. An item must not be destroyed while its `Run()` callback is in flight; `ScheduleClear()` cancels future work but is not a join operation.

## Queue manager and module lifecycle

`WorkQueueManager` maps the six standard queue IDs (`I2c0`, `Estimator`, `RateControl`, `FlightControl`, `Comms`, `System`) to non-owning queue references. Register queues during single-threaded startup before concurrent use.

`ModuleBase` provides explicit start/stop state checks. Lifecycle calls belong to one controlling task and are not internally synchronized. A derived `on_start()` must roll back any partially acquired resources if it fails; a running module must be stopped before destruction.

## Verification scope

Host tests cover deterministic deadlines, duplicate scheduling, periodic execution, cancellation during a callback, single-consumer serialization, fixed capacity, ISR coalescing/notification failure, runner wake/stop, and MPU6050 DRDY delivery using Host fakes. This verifies portable scheduling semantics, not an actual interrupt context, ESP-IDF ISR priority/yield behavior, target task timing, stack high-water marks, watchdog behavior, electrical integrity, or flight readiness.
