# Parameter Middleware

`ParameterRegistry<N>` stores a fixed number of named `float` and `int32` parameters. Each definition carries a default and inclusive minimum/maximum. Handles (`ParamFloat` and `ParamInt`) provide typed `get()` and validated `set()` operations; invalid, out-of-range, and non-finite float values leave the prior value unchanged.

Changing a value publishes a valid `ParameterUpdate` with a monotonically increasing registry generation. `ModuleParams` subscribes to that topic and calls the derived module's `updateParams()` synchronously for each valid notification. Keep this callback short; it runs in the publisher's context.

`save_all(true)` records a deferred request without writing storage. Call `on_disarmed()` after disarming to save it. Persistence writes `__param_version`, then each named parameter, and commits through `platform::Storage`. `load_all()` first restores defaults, accepts values only when the stored version matches, and ignores missing or invalid values while preserving safe defaults. A missing/mismatched version returns `VersionMismatch`.

Definitions and handles are intended to be created during startup. The registry does not allocate memory. Host tests cover defaults, lookup, bounds, NaN rejection, versioned save/load, deferred save while armed, and update notifications. Run CTest on Host before treating the task as passed.
