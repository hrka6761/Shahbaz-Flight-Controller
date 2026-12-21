# uORB Middleware

This directory contains a fixed-storage, latest-value publish/subscribe core for the flight controller.

## Components

- `Topic<T>` stores one trivially copyable message snapshot and a 64-bit publication generation. It allocates no memory. Construct it with a stable `TopicId`, a mutex for message data, and a separate mutex for callback registration/dispatch.
- `Subscription<T>` tracks the last generation copied by one consumer. `update()` copies the newest available value; intermediate publications may be coalesced, as expected for latest-value topics.
- `SubscriptionInterval<T>` applies a minimum time between successful receives. A publication that arrives inside the interval remains available for a later call.
- `SubscriptionCallbackWorkItem<T, WorkItem>` calls `WorkItem::ScheduleNow()` synchronously on publication and unregisters on destruction.
- `TopicRegistry<N>` stores non-owning topic pointers in a fixed-size table. Topics and all injected mutexes must outlive their users.

## Thread-safety and callback rules

Every copy, generation read, stale check, and message replacement is protected by the data mutex. Callback table access and dispatch are serialized by the callback mutex. `publish()` releases the data mutex before invoking callbacks, so a callback may read the just-published value.

Callbacks execute synchronously while callback dispatch is serialized. They must be short and must not publish to the same topic or register/unregister callbacks on it; either operation would try to acquire the already-held callback mutex. `unsubscribe()` waits for any in-flight callback dispatch to finish. Mutex implementations must be valid in the calling task context; this API is not ISR-safe unless the injected implementations explicitly provide that guarantee.

`is_stale(max_age_us, now_us)` uses the message's `timestamp_sample`. Unpublished data, a clock value earlier than the sample timestamp, and data older than the supplied age are stale. The caller supplies `now_us` so the topic remains independent of a platform clock.

## Tests

`test/unit/uorb_test.cpp` covers initial state, latest-value generations, sample age, interval gating, typed registry lookup, immediate work-item callback behavior, and a producer with two concurrent consumers over 100,000 publications. Run this suite on Host with the project's CMake/CTest configuration and ThreadSanitizer separately from ASan/UBSan.
