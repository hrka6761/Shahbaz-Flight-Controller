# T9.4 — Failsafe acceptance evidence

## Stage A: non-flight evidence

Complete FakeClock/unit and integrated bench tests first. Keep propellers removed for HIL bench work. Record exact clock source, tick resolution and firmware commit.

| Scenario | Expected | Result |
|---|---|---|
| heartbeat gap <=3 s | no automatic landing; stale commands rejected | pending |
| first tick after >3 s gap | enter COMMS_LOST_HOLD and start timer | pending |
| reconnect without takeover | remain in hold; old commands never execute | pending |
| explicit takeover plus fresh command | resume only with current command | pending |
| no recovery through 5 min from hold entry | enter controlled landing | pending |
| landed during landing | disarm after landed indication | pending |

## Software-only verification (not flight acceptance)

Host/FakeClock tests cover the failsafe state and timing boundaries before any propeller-on test:

- Exactly 3.000 seconds without a valid heartbeat remains outside COMMS_LOST_HOLD; the first monotonic tick strictly beyond the timeout enters hold.
- The five-minute landing timer begins at hold entry, remains monotonic, and cannot be shortened by a backwards clock observation.
- Recovery is rejected without a fresh heartbeat, explicit takeover, and a fresh command. All three conditions are required.
- Commander remains armed in Landing when a landed flag is stale or invalid; disarm follows only after a fresh valid landed-detector sample.

These Host/FakeClock checks do not establish radio-loss timing, real scheduler behavior, aircraft descent, physical landing, or motor disarm on the aircraft. Stage B remains blocked by G0-G7, accepted T9.3 evidence, a separate safety review, and operator approval.

## Stage B: flight protocol gate

Do not perform flight scenarios until G0–G7 are accepted, T9.3 passes, a dedicated T9.4 plan is reviewed, the user and safety observer approve it, and an independent abort path is available. The project specification excludes battery energy proof; do not imply five-minute hover is guaranteed for every battery state.

Flight evidence fields: aircraft/app/firmware revisions, battery state and operating procedure, test area/weather, observer/operator, abort method, event timestamps, link logs, estimator validity and landing/disarm record. Results: pending.
