# T8.5 — Boot integration evidence

Run with all propellers removed. Record firmware commit, ESP-IDF version, board and module revisions, console log, reset reason, CPU usage by core, stack high-water mark by task, queue overruns and allocation counter.

| Stage | Expected evidence | Result |
|---|---|---|
| NVS/HRT/GPIO/I2C/PWM init | named stage log; PWM remains disarmed | pending |
| uORB and parameter load | subscriptions/topics and parameter CRC/count | pending |
| driver to Commander startup order | timestamped ready/failure sequence | pending |
| injected init failure | outputs remain disarmed and failing stage is visible | pending |
| 30 minute dual-core run | no watchdog/reset/stack overflow; logs retained | pending |
| resource margins | every task stack >=25%; control Core 1 CPU <65%; no flight-path malloc after boot | pending |

Do not install propellers or attempt flight as part of this test.
