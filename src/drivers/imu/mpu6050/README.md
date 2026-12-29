# MPU6050 Driver

## Responsibility

This driver probes the MPU6050 at the configured 7-bit I²C address (default
`0x68`), configures the measurement ranges and DLPF, and reads one coherent
14-byte accelerometer/temperature/gyroscope burst from `ACCEL_XOUT_H`.
Register access is performed through the shared `I2CDevice` helper.

## Configuration and units

- `WHO_AM_I` is checked against `0x68` before configuration.
- `PWR_MGMT_1=0x01` selects the X-gyro PLL clock.
- `CONFIG=0x03` enables the selected DLPF setting. With DLPF enabled, the
  gyro output rate is 1 kHz; `SMPLRT_DIV=0` preserves that 1 kHz sensor ODR.
- Gyroscope range is ±2000 deg/s (16.4 LSB/(deg/s)); accelerometer range is
  ±8 g (4096 LSB/g).
- Acceleration is converted to m/s² and angular rate to rad/s. Raw full-scale
  int16 values set each message's `clipping` flag.
- Die temperature is converted with `TEMP_OUT / 340 + 36.53 °C`.
- Accel, temperature and gyro bytes are captured in one 14-byte I²C burst.
  Outputs remain invalid if the transaction or conversion fails.

The 1 kHz value is the sensor's configured output data rate, not proof that the
firmware can fetch every sample at that rate. The present ESP32-S3 I²C backend
is configured for 100 kHz; bus throughput, service latency, sample drops and
jitter must be measured and resolved in HIL task T8.2 before claiming an
effective 1 kHz stream. Do not silently raise the bus speed without checking
the physical pull-ups and waveform.

## Data-ready scheduling

The GPIO12 data-ready ISR only latches an atomic flag and calls
`WorkItem::ScheduleNowFromIsr()`. That bounded path uses fixed atomic pending
slots and a platform `TaskNotify::notify_from_isr()`; it does not take the
WorkQueue mutex or access I²C. The ISR-safe notifier must be implemented by the
target FreeRTOS backend in T8.1. The default platform implementation fails
closed until that backend exists.

`MPU6050WorkItem` runs the 14-byte read in the `wq:i2c0` task context and
forwards valid `SensorAccel` / `SensorGyro` messages plus temperature through
a bounded callback. The callback is the integration point for uORB publication;
the low-level driver does not depend on uORB. A 1 ms periodic WorkQueue
deadline is retained as a fallback if a DRDY event is missed or notification
fails. Failed I²C reads do not invoke the sample callback.

For shutdown, stop the WorkQueueRunner, call `MPU6050::deinit()` to disable
the sensor interrupt and unregister GPIO12, then stop/destroy the work item.
The bus and GPIO backend must outlive the driver; the work item must outlive
any ISR or task that could still reference it.

## Axis convention and hardware gate

The driver returns measurements in the sensor's native axis order, already
converted to SI units. Bias/scale calibration and the nominal
`BoardForwardXComponentsUp` rotation to vehicle FRD belong to the
sensor-calibration / `VehicleIMU` layer. The physical board orientation and
axis signs have not been verified. Before enabling the IMU for flight, verify
all six directions (+X, −X, +Y, −Y, +Z, −Z) on the installed module and record
the evidence in HIL task T8.2.

## Verification

Host tests cover the register sequence, identity rejection, coherent burst
parsing, SI scale, temperature conversion, clipping, NACK fail-safe behavior,
ISR-to-WorkQueue scheduling, periodic fallback, and GPIO ISR teardown. These
tests use fakes; they do not prove physical wiring, actual sample rate, axis
signs, or electrical integrity.
