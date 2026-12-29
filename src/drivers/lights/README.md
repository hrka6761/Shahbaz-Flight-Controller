# Status LEDs

## GPIO mapping

| Signal | GPIO | Active level | Meaning |
|---|---:|---|---|
| Green LED | 10 | HIGH | Link and heartbeat are both valid |
| Red LED | 11 | HIGH | Link or heartbeat is invalid |

The two pins drive separate NPN 2N2222 transistor stages. Each LED has its
own base resistor (1 kΩ), base-to-ground pull-down (22 kΩ), and series LED
resistor (220 Ω). The emitter is connected to GND, the collector to the LED
cathode, and the LED anode through its 220 Ω resistor to 3V3. All grounds are
common. GPIO HIGH turns its transistor and LED on; GPIO LOW turns them off.

## Behavior

- At boot, initialization configures GPIO10 and GPIO11 as outputs and drives
  both low. Initialization reports a GPIO error rather than claiming success
  if configuration or either initial write fails.
- When both link validity and heartbeat validity are true, green stays on and
  red stays off.
- When either input is false, green is off and red blinks 500 ms on / 500 ms
  off (a 1 Hz full blink cycle). The first red phase is on.
- The outputs are mutually exclusive. No separate Arm, Disarm, or generic
  fault pattern is generated; these LEDs indicate link/heartbeat status only.

StatusLeds::update() takes a monotonic timestamp in microseconds. The caller
must invoke it periodically while the red warning is active so that the blink
continues; it does not block or create a timer/task. The blink phase restarts
when the warning becomes active again. If the supplied timestamp moves
backwards, the red phase is safely restarted.

## Verification boundary

Host tests use FakeGpio and explicit timestamps to verify boot-off state,
both valid/invalid input combinations, green steady state, the 500 ms red
phases, warning restart, and mutual exclusion. The physical two-transistor
circuits, LED polarity/current, and GPIO output levels on the ESP32-S3 remain
to be checked under the no-propeller HIL procedure in test/hil/T8_3_outputs.md.
