## ۱. جدول ردیابی کلان پیشرفت (Master Progress Tracker)

راهنمای وضعیت: `[ ]` شروع‌نشده | `[~]` در حال انجام | `[x]` تکمیل‌شده و Pass | `[!]` مسدود/نیازمند بررسی

| Task ID | فاز | عنوان کوتاه | وابستگی‌ها | نوع تست | نیاز سخت‌افزاری | وضعیت | یادداشت / تاریخ تکمیل |
|---|---|---|---|---|---|---|---|
| `T0.1` | 0 | تدوین استانداردهای C++، ایمنی بلادرنگ و مستندسازی ریشه | — | بازبینی ایستا / Schema Check | ندارد | `[~]` | اسناد و بازبینی ایستا آماده‌اند؛ پذیرش کاربر هنوز ثبت نشده است |
| `T0.2` | 0 | زیرساخت CMake و GoogleTest برای تست روی Host | `T0.1` | Host Build & Smoke Unit | ندارد | `[!]` | پیاده‌سازی انجام شد؛ CMake/CTest و کامپایلر C++ در محیط فعلی موجود نیستند، اجرای build/test و ثبت Pass ناممکن است |
| `T0.3` | 0 | پیکربندی اسکلت ESP-IDF و نگاشت بورد `esp32s3_n16r8` | `T0.1`, `T0.2` | Cross-Compile Build Verification | ندارد (بدون فلش) | `[ ]` | |
| `T1.1` | 1 | قراردادهای `platform/include/` و شبیه‌ساز Host برای تست | `T0.2` | Unit (Host) | ندارد | `[ ]` | |
| `T1.2` | 1 | کتابخانه ریاضی، کواترنیون و فیلترها (`src/lib/mathlib/`) | `T0.2` | Unit (Host) | ندارد | `[ ]` | |
| `T1.3` | 1 | کتابخانه ابزارهای سیستم (`Hysteresis`, `RingBuffer`, `Perf`, `CRC`) | `T1.1` | Unit (Host) | ندارد | `[ ]` | |
| `T2.1` | 2 | تعریف قراردادهای موضوعات uORB شهباز (`msg/`) | `T0.1`, `T1.2` | Unit (Host) | ندارد | `[ ]` | |
| `T2.2` | 2 | هسته Pub/Sub بدون تخصیص پویا (`src/middleware/uorb/`) | `T1.1`, `T2.1` | Unit + Concurrency (Host) | ندارد | `[ ]` | |
| `T2.3` | 2 | صف‌های کار تعاونی و `ModuleBase` (`src/middleware/work_queue/`) | `T1.1`, `T2.2` | Unit + Integration (Host) | ندارد | `[ ]` | |
| `T2.4` | 2 | سیستم پارامترها و `ModuleParams` (`src/middleware/parameters/`) | `T1.1`, `T2.2` | Unit (Host) | ندارد | `[ ]` | |
| `T3.1` | 3 | کلاس‌های پایه درایور و `LedController` (`src/lib/drivers/`) | `T1.2`, `T2.2`, `T2.3` | Unit (Host) | ندارد | `[ ]` | |
| `T3.2` | 3 | کتابخانه کالیبراسیون و چرخش حسگرها (`src/lib/sensor_calibration/`) | `T1.2`, `T2.4` | Unit (Host) | ندارد | `[ ]` | |
| `T3.3` | 3 | کتابخانه کنترل PID و نرخ زاویه‌ای (`src/lib/pid/`) | `T1.2` | Unit (Host) | ندارد | `[ ]` | |
| `T3.4` | 3 | کتابخانه تخصیص کنترل و ضد-اشباع (`src/lib/control_allocation/`) | `T1.2`, `T2.4` | Unit (Host) | ندارد | `[ ]` | |
| `T4.1` | 4 | منطق درایور IMU `MPU6050` روی Host (`src/drivers/imu/mpu6050/`) | `T3.1` | Unit (Host + Mock I2C/ISR) | ندارد | `[ ]` | |
| `T4.2` | 4 | منطق درایور بارومتر `MS5611` روی Host (`src/drivers/barometer/ms5611/`) | `T3.1` | Unit (Host + Mock I2C) | ندارد | `[ ]` | |
| `T4.3` | 4 | منطق درایور فاصله‌سنج `VL53L0X` روی Host (`src/drivers/distance_sensor/vl53l0x/`) | `T3.1` | Unit (Host + Mock I2C/GPIO) | ندارد | `[ ]` | |
| `T4.4` | 4 | منطق درایور دما/رطوبت `SHT30` روی Host (`src/drivers/hygrometer/sht30/`) | `T1.3`, `T3.1` | Unit (Host + Mock I2C) | ندارد | `[ ]` | |
| `T4.5` | 4 | منطق خروجی ESC و گیت ایمنی (`src/drivers/pwm_out/`) | `T2.1`, `T2.2`, `T2.3`, `T2.4`, `T3.1` | Unit (Host + Mock PWM) | ندارد | `[ ]` | |
| `T4.6` | 4 | منطق درایور LED وضعیت سبز/قرمز (`src/drivers/lights/`) | `T2.1`, `T2.2`, `T2.3`, `T3.1`| Unit (Host + Mock GPIO) | ندارد | `[ ]` | |
| `T5.1` | 5 | ماژول مدیریت و اعتبارسنجی حسگرها (`src/modules/sensors/`) | `T2.1`, `T2.3`, `T2.4`, `T3.2` (+ `T4.1`–`T4.4` برای تست یکپارچه)| Unit + Integration (Host) | ندارد | `[ ]` | |
| `T5.2` | 5 | هسته فیلتر کالمن نگرش و محور عمودی (`src/modules/ekf/core/`) | `T1.2`, `T1.3`, `T2.1` | Unit (Host) | ندارد | `[ ]` | |
| `T5.3` | 5 | ترکیب بارومتر و ToF + ماژول EKF (`src/modules/ekf/aid_sources/`, `ekf/`) | `T2.1`, `T2.3`, `T2.4`, `T5.1`, `T5.2`| Unit + Integration (Host) | ندارد | `[ ]` | |
| `T5.4` | 5 | ماژول تشخیص فرود (`src/modules/land_detector/`) | `T2.1`, `T1.3`, `T2.3`, `T2.4`, `T5.3`| Unit + Integration (Host) | ندارد | `[ ]` | |
| `T6.1` | 6 | ماژول کنترل نرخ زاویه‌ای (`src/modules/mc_rate_control/`) | `T2.1`, `T2.3`, `T2.4`, `T3.3`, `T5.1`, `T5.4` | Unit + Integration (Host) | ندارد | `[ ]` | |
| `T6.2` | 6 | ماژول کنترل نگرش کواترنیونی (`src/modules/mc_att_control/`) | `T2.1`, `T1.2`, `T2.3`, `T2.4`, `T5.3`| Unit + Integration (Host) | ندارد | `[ ]` | |
| `T6.3` | 6 | ماژول کنترل ارتفاع و رمپ برخاستن (`src/modules/mc_pos_control/`) | `T2.1`, `T1.2`, `T2.3`, `T2.4`, `T5.3`, `T5.4`| Unit + Integration (Host) | ندارد | `[ ]` | |
| `T6.4` | 6 | مدیریت حالت‌های پرواز (`src/modules/flight_mode_manager/`) | `T2.1`, `T2.3`, `T2.4`, `T5.3`, `T6.3`| Unit + Integration (Host) | ندارد | `[ ]` | |
| `T6.5` | 6 | ماژول تخصیص کنترل و شبیه‌سازی حلقه بسته (`src/modules/control_allocator/`) | `T3.4`, `T6.1`–`T6.4` | Integration (Host Closed-Loop) | ندارد | `[ ]` | |
| `T7.1` | 7 | پروتکل Wi-Fi، انحصار تک‌گوشی، Heartbeat و تله‌متری (`src/modules/wifi_link/`) | `T1.3`, `T2.1`, `T2.2`–`T2.4`, `T5.1` | Unit + Integration (Host) | ندارد | `[ ]` | |
| `T7.2` | 7 | ماژول کنترل دستی و رد فرمان منقضی (`src/modules/manual_control/`) | `T2.1`, `T1.3`, `T2.3`, `T2.4`, `T7.1`| Unit + Integration (Host) | ندارد | `[ ]` | |
| `T7.3` | 7 | بررسی‌های سلامت و پیش‌شرط‌های Arm (`src/modules/commander/health_checks/`) | `T2.1`, `T2.2`, `T2.4`, `T5.1`, `T5.3`, `T7.1`| Unit (Host) | ندارد | `[ ]` | |
| `T7.4` | 7 | ماژول Commander و ماشین حالت Failsafe 3s/5m (`src/modules/commander/`) | `T2.1`, `T4.6`, `T5.4`, `T6.4`, `T7.2`, `T7.3`| Unit + Integration (Host) | ندارد | `[ ]` | |
| `T8.1` | 8 | پیاده‌سازی FreeRTOS و HAL سخت‌افزاری ESP32-S3 (`platform/esp32s3/`) | `T2.1`, `T0.3`, `T1.1`, `T2.3`, `T2.4`| Hardware/HIL (ESP32-S3) | بله (برد ESP32-S3) | `[ ]` | |
| `T8.2` | 8 | یکپارچه‌سازی و تست HIL باس مشترک I²C و ۴ حسگر (`wq:i2c0`) | `T2.1`, `T4.1`–`T4.4`, `T8.1`| Hardware/HIL | بله (ESP32-S3 + 4 حسگر) | `[ ]` | |
| `T8.3` | 8 | یکپارچه‌سازی و تست HIL خروجی ۴ ESC و ۲ LED وضعیت | `T2.1`, `T4.5`, `T4.6`, `T8.1`| Hardware/HIL (بدون ملخ) | بله (ESP32-S3 + ESC/LED) | `[ ]` | |
| `T8.4` | 8 | پیاده‌سازی Wi-Fi transport مطابق پروتکل مصوب و اتصال به `wifi_link` | `T2.1`, `T7.1`, `T8.1`| Hardware/HIL | بله (ESP32-S3 + اندروید/کلاینت تست) | `[ ]` | |
| `T8.5` | 8 | مونتاژ کامل `main/` و بوت یکپارچه فریمور روی دو هسته | `T2.1`, `T6.5`, `T7.4`, `T8.2`–`T8.4`| Integration + HIL | بله (ESP32-S3 کامل بدون ملخ) | `[ ]` | |
| `T9.1` | 9 | تست رومیزی (Bench HIL - بدون ملخ) فشار، زمان‌بندی Real-time و ایمنی موتور | `T8.5` | Hardware/HIL | بله (سخت‌افزار کامل بدون ملخ) | `[ ]` | |
| `T9.2` | 9 | اعتبارسنجی ارتباطی میدانی (۵۰m LoS، تأخیر $\le 50\text{ ms}$، ۲ گوشی، RSSI، LED) | `T9.1` | Hardware/HIL Field | بله (کوادکوپتر + ۲ گوشی) | `[ ]` | |
| `T9.3` | 9 | اعتبارسنجی پروازی مهارشده و آزاد (تثبیت، Altitude Hold $\pm 0.5\text{ m}$ در شرایط محیطی و محدوده ارتفاع تعریف‌شده، برخاست/فرود) | `T9.2` | Flight Test | بله (کوادکوپتر آماده پرواز + محیط امن) | `[ ]` | |
| `T9.4` | 9 | اعتبارسنجی نهایی Failsafe قطع ارتباط (۳ ثانیه، ۵ دقیقه، بازیابی و فرود خودکار) | `T9.3` | Flight Test | بله (کوادکوپتر + اپلیکیشن اندروید) | `[ ]` | |


