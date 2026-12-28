# Parameter Middleware

## Registry contract

ParameterRegistry<N> stores a fixed number of named float and int32 parameters. Definitions carry a default and inclusive minimum/maximum. Handles (ParamFloat and ParamInt) provide typed get() and validated set() operations. Invalid, out-of-range, and non-finite float values leave the prior value unchanged.

The registry uses fixed storage and performs no dynamic allocation. Parameter names are ASCII NVS keys and are limited to 15 characters, matching ESP-IDF NVS. The reserved key __param_version cannot be used as a parameter name.

## Concurrency and updates

Construct the registry with two distinct platform::Mutex instances: a state mutex and an update mutex. Both must also be distinct from the update topic's data and callback mutexes.

The state mutex protects definitions, values, generation and save flags. The update mutex serializes definitions, setters, load/save operations and synchronous update publication. A setter releases the state mutex before publishing, so a ModuleParams::updateParams() callback may safely read parameter handles. The update mutex remains held through publication to preserve notification order across concurrent setters.

ParameterUpdate carries a nonzero registry generation. A changed value publishes one valid update; setting the current value again does not publish. The callback executes synchronously in the publisher's context. updateParams() must be short and may read current values, but must not mutate this registry, call its persistence operations, or publish recursively to the same update topic.

Definitions should be completed during startup. Handles are non-owning and remain valid only while their registry exists.

## Persistence

save_all(true) records a deferred request without writing storage. Call on_disarmed() after disarming to save it. Failed writes and failed commits keep the request pending, so on_disarmed() can retry.

Persistence uses __param_version and commits one consistent snapshot through platform::Storage. The update mutex prevents setters or definitions from interleaving with a save/load transaction. The state mutex is not held during storage I/O.

load_all() stages all values in fixed local storage. A matching version is required; a missing or mismatched version applies defaults and returns VersionMismatch. Missing, wrong-type, non-finite, and out-of-range individual values keep their defaults. If a storage I/O error occurs while reading any entry, no staged values are applied and the live registry remains unchanged. Loaded changes publish one ParameterUpdate after the complete snapshot is applied.

Signed int32 values are persisted through their 32-bit representation. New float writes use typed 32-bit NVS blobs, so NVS can distinguish them from integer values. For migration, the ESP32-S3 backend also reads legacy float bit patterns written by earlier firmware through nvs_set_u32(). Persisted floats are accepted only when finite and inside their configured bounds.

## Module parameter refresh

ModuleParams subscribes to ParameterUpdate and calls the derived module's updateParams() synchronously for each valid notification. The callback can read all current parameter values because the registry state lock is released before publication. It must not write parameters or trigger another publication on the same topic.

## Verification

Host tests cover defaults, lookup, key constraints, bounds, NaN rejection, versioned save/load, save deferral and retry after commit failure, atomic rollback after read failure, invalid persisted values, update notifications, and concurrent set/get/publication ordering. Run the full Host CTest suite and the parameter concurrency tests in the separate Linux ThreadSanitizer configuration.
