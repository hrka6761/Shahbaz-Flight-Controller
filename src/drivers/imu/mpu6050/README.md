# MPU6050 Driver

The driver probes address `0x68`, checks `WHO_AM_I`, configures the 1 kHz divided sample path with DLPF, ±2000 deg/s gyro, ±8 g accelerometer, and data-ready interrupt. It reads the 14-byte accel/temperature/gyro burst beginning at `ACCEL_XOUT_H` and converts to m/s² and rad/s. Outputs become valid only after a successful complete transaction.

The GPIO12 ISR callback only latches a pending flag. A platform integration should schedule the I²C work item from an ISR-safe notification path and call `read_sample()` in task context; a periodic task can use it as the missed-DRDY fallback. The driver does not access I²C inside the ISR. Axis rotation/calibration is delegated to the sensor-calibration layer.
