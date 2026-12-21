# Link Status LEDs

Only two link states are displayed. A valid link and heartbeat turn GPIO10 green on and GPIO11 off. Any invalid or lost link turns green off and blinks GPIO11 red with a 500 ms on/off period. No armed, disarmed, or other fault pattern is encoded. GPIO HIGH lights the LED through the documented transistor circuit.
