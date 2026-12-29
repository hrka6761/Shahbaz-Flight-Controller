# ثبت بازبینی و تأیید گیت‌ها

## G2 — درایورها، مدیریت حسگر، EKF و تشخیص فرود روی Host

- **وضعیت:** `PASS — CLOSED`
- **تاریخ تصمیم:** 2026-12-29
- **دامنه:** معیارهای Host و نرم‌افزاری تسک‌های `T4.1` تا `T4.4` و `T5.1` تا `T5.4`.
- **تصمیم کاربر:** کاربر پس از ارائهٔ گزارش شواهد و توضیح محدودیت‌های باقی‌مانده، صریحاً بسته‌شدن G2 را تأیید کرد.
- **نسخهٔ نهایی بررسی:** `main` در commit `fa7369c2dda7d87c156102593d938254cc588489`.
- **CI روی همین `main`:** GitHub Actions run `52530618136` — هر سه job موفق.

### شواهد تسک‌ها

| تسک | PR ادغام‌شده | شواهد Host / CI |
|---|---:|---|
| `T4.1` — MPU6050 | #9 | Host ASan/UBSan `163/163 PASS`؛ TSan `35/35 PASS`؛ ساخت ESP32-S3 موفق |
| `T4.2` — MS5611 | #10 | Host ASan/UBSan `173/173 PASS`؛ TSan و ساخت ESP32-S3 موفق |
| `T4.3` — VL53L0X | #11 | Host ASan/UBSan `181/181 PASS`؛ TSan و ساخت ESP32-S3 موفق؛ مسیرهای Mock I²C/GPIO، status/quality و خطا پوشش داده شدند |
| `T4.4` — SHT30 | #12 | Host ASan/UBSan `190/190 PASS`؛ TSan و ساخت ESP32-S3 موفق |
| `T5.1` — Sensor management | #15 | Host ASan/UBSan `215/215 PASS`؛ TSan و ساخت ESP32-S3 موفق |
| `T5.2` — EKF core | #16 | Host ASan/UBSan `226/226 PASS`؛ TSan و ساخت ESP32-S3 موفق |
| `T5.3` — Barometer/ToF aiding | #17 | Host ASan/UBSan `247/247 PASS`؛ TSan `39/39 PASS`؛ ساخت/Verify/Artifact برای ESP32-S3 موفق |
| `T5.4` — Land detector | #18 | Host ASan/UBSan `263/263 PASS`؛ TSan `39/39 PASS`؛ ساخت/Verify/Artifact برای ESP32-S3 موفق |

### اجرای یکپارچهٔ نهایی روی main

Run `52530618136` روی commit `fa7369c2dda7d87c156102593d938254cc588489` همهٔ بررسی‌ها را با موفقیت گذراند:

- Host ASan/UBSan و کل CTest: `263/263 PASS`.
- Middleware TSan: `39/39 PASS`.
- ESP32-S3 با ESP-IDF v5.4.4: Build موفق، بررسی خروجی Firmware موفق و Artifact با موفقیت بارگذاری شد.

### محدودیت‌ها و موارد خارج از دامنهٔ G2

1. **G2 فقط Gate نرم‌افزاری/Host است.** تأیید این Gate مجوز تست HIL، اتصال باتری/ESC، نصب ملخ یا پرواز نیست.
2. آزمون فیزیکی MPU6050، نرخ/jitter واقعی باس، backend واقعی FreeRTOS و bring-up ESP32-S3 در `T8.1` و `T8.2` باقی می‌مانند.
3. شناسایی revision ماژول VL53L0X واقعی، آزمون سطح/نور و تأیید سیم‌کشی XSHUT در `T8.2` باقی می‌مانند. تست‌های Mock/Host مورد نیاز G2 موفق بوده‌اند.
4. آستانه‌های Land Detector بر اساس `achieved_thrust` فعلی (میانگین فرمان موتور پس از slew، نه اندازه‌گیری نیروی فیزیکی) باید پیش از استفادهٔ پروازی با منحنی موتور/ESC کالیبره شوند.
5. این تصمیم فقط G2 را می‌بندد؛ G3 تا G7 هرکدام معیارها و تأیید مستقل خود را دارند.

**نتیجه:** معیارهای نرم‌افزاری و Host مربوط به G2 با شواهد CI پاس شده و بسته‌شدن Gate با تأیید صریح کاربر در 2026-12-29 ثبت شد.
