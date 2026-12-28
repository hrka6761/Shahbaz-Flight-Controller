# uORB Middleware

This directory contains a fixed-storage, latest-value publish/subscribe core for the flight controller.

## Components

- `Topic<T>` stores one trivially copyable message snapshot and a 64-bit publication generation. Its message and callback tables have fixed storage and perform no heap allocation. Construct it with a stable `TopicId`, a data mutex, and a distinct callback mutex; passing the same non-recursive mutex for both is invalid.
- `Subscription<T>` tracks the last generation copied by one consumer. `update()` copies the newest available value; intermediate publications may be coalesced, as expected for latest-value topics. A subscription instance is single-consumer state and must not be updated concurrently from multiple threads.
- `SubscriptionInterval<T>` applies a minimum time between successful receives. A publication that arrives inside the interval remains available for a later call. Like `Subscription<T>`, each instance belongs to one consumer.
- `SubscriptionCallbackWorkItem<T, WorkItem>` calls `WorkItem::ScheduleNow()` synchronously on publication and unregisters on destruction.
- `TopicRegistry<N>` stores non-owning topic pointers in a fixed-size table. Topics and all injected mutexes must outlive their users. Registration and typed lookup do not allocate; lookup checks the exact message and callback-capacity specialization before casting.

## Thread-safety and callback rules

Every copy, generation read, stale check, and message replacement is protected by the data mutex. Callback table access and dispatch are serialized by the callback mutex. `publish()` releases the data mutex before invoking callbacks, so a callback may read the just-published value.

Callbacks execute synchronously while callback dispatch is serialized and the callback mutex is held. They must be short and bounded, and must not perform blocking waits or I/O; they may read the just-published topic because the data mutex has already been released. They must not publish to the same topic, register/unregister callbacks on it, or re-enter a callback-dispatch path that can cycle back to the same topic. `unsubscribe()` waits for any in-flight callback dispatch to finish, so it must not be called from that topic's callback. Mutex implementations must be valid in the calling task context; this API is not ISR-safe unless the injected implementations explicitly provide that guarantee.

`is_stale(max_age_us, now_us)` uses the message's `timestamp_sample`. Unpublished data, a clock value earlier than the sample timestamp, and data older than the supplied age are stale. The caller supplies `now_us` so the topic remains independent of a platform clock.

## Allocation and subscription ownership

All uORB-owned storage is bounded at compile time: one message snapshot per topic, a fixed callback-slot array per topic, and a fixed pointer array in `TopicRegistry<N>`. After topics, registry entries, subscriptions and callback registrations are initialized, topic publish/copy, registry lookup, subscription bookkeeping and callback-slot management perform no uORB-owned C++ heap allocation. Because callbacks execute synchronously inside `publish()`, user callbacks must also remain allocation-free to preserve an allocation-free end-to-end publish path. The Host safety tests count scalar, array and aligned C++ allocation calls while repeatedly publishing, receiving and looking up a topic with a non-allocating callback; they also cover callback-slot exhaustion, stale callback handles, registry capacity and waiting for in-flight dispatch during unsubscription.

A `Subscription<T>` and `SubscriptionInterval<T>` contain mutable per-consumer generation/timing state. Do not share one subscription instance across concurrent consumers; construct one subscription per consumer. Topic message access and callback dispatch are synchronized by the injected mutexes.

## Tests

`test/unit/uorb_test.cpp` covers initial state, latest-value generations, sample age, interval gating, typed registry lookup, immediate work-item callback behavior, and a producer with two concurrent consumers over 100,000 publications. `test/unit/uorb_safety_test.cpp` covers steady-state allocation, callback-slot/token boundaries, registry capacity and in-flight unsubscribe. Run this suite on Host with the project's CMake/CTest configuration. Run the uORB concurrency and allocation tests in a separate ThreadSanitizer build as documented in `cmake/README.md`; TSan must not be combined with ASan/UBSan.
