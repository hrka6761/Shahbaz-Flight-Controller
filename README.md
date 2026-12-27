# Shahbaz Flight Controller

شهباز یک فریمور کنترل پرواز برای کوادکوپتر است. هدف نسخهٔ ۱ (MVP) کنترل مستقیم از اپلیکیشن اندروید از راه Wi-Fi، تثبیت پرواز روی خود پرنده، حفظ ارتفاع، برخاستن/فرود دستی و خودکار و نمایش وضعیت پرواز است. محدوده و معیارهای محصول در [`docs/shahbaz_PRD_v1.md`](docs/shahbaz_PRD_v1.md) تعریف شده‌اند.

## معماری و قراردادها

برد معرفی‌شده برای پروژه ESP32-S3-WROOM-1 N8R2 با ESP-IDF و FreeRTOS است. کد پرواز از طریق رابط‌های مستقل در `platform/include/` با سخت‌افزار کار می‌کند. `main/` سامانه را راه‌اندازی می‌کند؛ `src/modules/` منطق سطح‌بالا را اجرا می‌کند؛ پیام‌های `msg/` و میان‌افزار `src/middleware/uorb/` ارتباط ماژول‌ها را فراهم می‌کنند؛ درایورها در `src/drivers/` و کتابخانه‌های مشترک در `src/lib/` هستند. جزئیات ESP32-S3 در `platform/esp32s3/` و پیکربندی فعلی بورد در `boards/esp32s3_n16r8/` قرار می‌گیرند.

طبق [صفحه محصول](https://thecaferobot.com/store/esp32-s3-wroom-1-development-board)، برد عرضه‌شده N8R2 با Flash برابر ۸ MB و PSRAM برابر ۲ MB است؛ [دیتاشیت Espressif](https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf) هر دو حافظه این مدل را Quad SPI معرفی می‌کند. نوشته روی ماژول فیزیکی هنوز تأیید نشده است. پیکربندی فعلی پروژه برای N16R8 با Flash برابر ۱۶ MB و PSRAM هشت‌مگابایتی Octal است؛ پیش از فلش روی برد معرفی‌شده باید پیکربندی اصلاح و Firmware دوباره ساخته شود.

محورها و واحدها مطابق قرارداد معماری هستند: فریم محلی NED با محور Down مثبت، فریم بدنه FRD و واحدهای SI. حلقه‌های حساس پرواز پس از راه‌اندازی حافظه پویا تخصیص نمی‌دهند و نباید به API اختصاصی ESP-IDF وابسته شوند.

## ساختار اصلی

| مسیر | مسئولیت |
|---|---|
| `boards/` | پیکربندی سخت‌افزاری بوردها |
| `cmake/` | ابزارها و ماژول‌های پیکربندی ساخت |
| `docs/` | نیازمندی، سیم‌کشی، معماری و برنامه/وضعیت توسعه |
| `main/` | نقطه ورود و راه‌اندازی فریمور |
| `msg/` | قرارداد پیام‌های بین‌ماژولی |
| `platform/` | رابط مستقل از سخت‌افزار و پیاده‌سازی پلتفرم |
| `src/drivers/` | درایور حسگرها، خروجی‌ها و LED |
| `src/lib/` | کتابخانه‌های مشترک ریاضی و کنترل |
| `src/middleware/` | uORB، صف کار و پارامترها |
| `src/modules/` | منطق سامانه و پرواز |
| `test/` | آزمون‌های Host و HIL |

## توسعه

مرجع انتخاب کار و ترتیب توسعه [`docs/DEVELOPMENT_ROADMAP_v1.md`](docs/DEVELOPMENT_ROADMAP_v1.md)، شرح و معیار پذیرش تسک‌ها [`docs/TASK_LIST_FlightController_v1.md`](docs/TASK_LIST_FlightController_v1.md)، و وضعیت جاری [`docs/TASK_TRACKER_FlightController_v1.md`](docs/TASK_TRACKER_FlightController_v1.md) است. هر تسک با Host-first و TDD انجام می‌شود و تنها پس از اجرای آزمون‌های تعریف‌شده، بازبینی و ثبت شواهد قابل پذیرش است.

قرارداد زبان و قواعد کدنویسی در [`CODING_STANDARDS.md`](CODING_STANDARDS.md) و لایه‌بندی سامانه در [`ARCHITECTURE.md`](ARCHITECTURE.md) آمده‌اند. برای ساخت و آزمون Host به CMake 3.20+، کامپایلر C++17 و دسترسی شبکه در پیکربندی اول نیاز است تا GoogleTest دریافت شود:

```powershell
cmake -S . -B build -DSHAHBAZ_BUILD_HOST=ON -DSHAHBAZ_ENABLE_SANITIZERS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

ASan و UBSan با GCC/Clang فعال می‌شوند. جزئیات و محدودیت MSVC در [`cmake/README.md`](cmake/README.md) آمده است.

برای هدف سخت‌افزاری، ESP-IDF 5.4.4 را فعال کنید و از ریشه پروژه `idf.py set-target esp32s3` و سپس `idf.py build` را اجرا کنید. تنظیمات بورد در `boards/esp32s3_n16r8/` قرار دارد؛ بیلد متقاطع تا در دسترس بودن سورس ESP-IDF قابل تأیید نیست.

## مستندات

مستندات مرجع سخت‌افزار و سیم‌کشی در [`docs/shahbaz_hardware_wiring_v1.md`](docs/shahbaz_hardware_wiring_v1.md) است. تصویرهای شماتیک SVG و PNG نیز کنار آن قرار دارند.
