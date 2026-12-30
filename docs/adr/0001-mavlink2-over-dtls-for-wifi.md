# ADR-0001: پروتکل استاندارد ارتباط Wi-Fi شهباز

- **وضعیت:** پذیرفته‌شده برای پیاده‌سازی
- **تاریخ:** 2026-12-29
- **دامنه:** T7.1 و T8.4، با قرارداد کلاینت برای مخزن `Shahbaz-Android-Controller`

## زمینه

نسخهٔ اول شهباز به ارتباط مستقیم Wi-Fi/UDP بین ESP32-S3 و اپلیکیشن Android نیاز دارد. الزامات محصول عبارت‌اند از کنترل انحصاری توسط یک گوشی، Heartbeat معتبر، تشخیص کیفیت سیگنال، فرمان دستی، فرمان‌های Arm/Takeoff/Land و تله‌متری با اعتبار صریح داده‌ها.

پیاده‌سازی قبلی PR #26 یک قالب UDP، handshake و ترکیب رمزنگاری اختصاصی ایجاد می‌کرد. با وجود موفقیت CI، تست بردارهای استاندارد HMAC/PBKDF2/HKDF به‌تنهایی امنیت ترکیب پروتکل جدید را اثبات نمی‌کند. آن طراحی با ADR حاضر supersede شده است. مخزن رسمی Android اکنون یک کتابخانهٔ transport اولیه بر پایهٔ Bouncy Castle و MAVLink Kotlin دارد و CI آن سبز است؛ با این حال، هنوز handshake واقعی با ESP32-S3 و interoperability تأیید نشده است.

## تصمیم

### 1. قالب پیام و فرمان: MAVLink 2

از **MAVLink 2 با dialect رسمی `common`** برای پیام‌های پروازی استفاده می‌شود. در نسخهٔ اول، framing، CRC، شناسهٔ پیام‌ها، serialization و command acknowledgement اختصاصی ساخته نمی‌شوند.

پیام‌های پایه:

| نیاز شهباز | پیام/سرویس MAVLink |
|---|---|
| Heartbeat گوشی و Flight Controller | `HEARTBEAT` |
| کنترل دستی | `MANUAL_CONTROL` |
| فرمان‌های Arm/Disarm/Takeoff/Land | `COMMAND_LONG` + `COMMAND_ACK` با `MAV_CMD`های استاندارد |
| وضعیت و ارتفاع | `ALTITUDE` |
| دادهٔ زندهٔ IMU | `HIGHRES_IMU` |
| فشارسنج | `SCALED_PRESSURE` |
| فاصله‌سنج ToF | `DISTANCE_SENSOR` |
| RSSI و کیفیت لینک | `NAMED_VALUE_FLOAT/WIFI_RSSI` و `NAMED_VALUE_INT/WIFI_QUAL` (1=Good, 2=Weak, 3=Critical) |
| مدت پرواز | `NAMED_VALUE_INT/FLIGHT_MS` |
| درخواست مالکیت کنترل | `COMMAND_LONG` با `MAV_CMD_USER_1` و پارامتر قراردادی مستند |

از پیام‌های `common` استفاده می‌شود؛ در v1 dialect خصوصی جدید ساخته نمی‌شود. mapping نهایی واحدها، علامت محورها، مقادیر نامعتبر و نرخ انتشار باید با تست‌های golden-vector در هر دو سمت قفل شود.

### 2. امنیت انتقال: DTLS 1.2 روی UDP

لایهٔ UDP با **DTLS 1.2 و PSK** محافظت می‌شود. این لایه مسئول احراز هویت peer، محرمانگی، صحت پیام و جلوگیری از بازپخش در سطح datagram است. ترافیک MAVLink فقط پس از تکمیل موفق handshake و از داخل session معتبر پردازش می‌شود؛ UDP plaintext یا fallback ناامن پذیرفته نمی‌شود.

Cipher suite هدف برای ارزیابی بین دو پیاده‌سازی:

`TLS_DHE_PSK_WITH_AES_128_GCM_SHA256`

در backend ESP32 این suite به‌صورت صریح محدود شده است. DHE از گروه ثابت RFC 3526 / MODP Group 14 با اندازه 2048 بیت استفاده می‌کند؛ کلاینت Android باید دقیقاً همین suite و گروه را پشتیبانی کند. Build واقعی و مذاکرهٔ suite در تست بین‌پلتفرمی هنوز باید اثبات شود. در صورت ناسازگاری، suite جایگزین فقط با مستندات رسمی هر دو کتابخانه، تحلیل امنیتی و تست بین‌پلتفرمی پذیرفته می‌شود؛ مذاکره به cipher ناشناخته یا ناامن مجاز نیست.

در ESP-IDF v5.4.4، گزینه‌های DTLS و PSK به‌صورت پیش‌فرض فعال نیستند. تنظیمات Mbed TLS باید صریح باشند و حداقل این قابلیت‌ها را پوشش دهند: DTLS 1.2، PSK modes، DHE-PSK، DHM و AES-GCM. پشتیبانی cookie/HelloVerify برای کاهش DoS، timeout/retransmission و anti-replay باید بر اساس API همان نسخه پیاده‌سازی و آزموده شود.

### 3. اعتبارنامه

همان رمز WPA2 SoftAP برای PSK در DTLS استفاده می‌شود؛ رمز دوم از کاربر درخواست نمی‌شود. رمز باید ASCII قابل‌چاپ، با طول ۳۲ تا ۶۳ نویسه و entropy بالا باشد؛ طول به‌تنهایی entropy را ثابت نمی‌کند و provisioner باید آن را از CSPRNG تولید کند. backend فعلی این محدوده و charset را رد/قبول می‌کند، اما هنوز provisioner امن و storage/rotation آن به composition root متصل نشده است. مخزن Android باید همان رشته‌ای را که برای اتصال Wi-Fi استفاده می‌کند به کلاینت DTLS بدهد و آن را در حد امکان با Android Keystore محافظت کند. PSK identity در قرارداد backend فعلی به‌شکل `shahbaz:<device_id>` ساخته می‌شود؛ شناسهٔ دستگاه secret نیست و نباید به‌جای PSK استفاده شود.

هیچ handshake سفارشی، nonce transcript، PBKDF/HKDF اختصاصی، HMAC packet tag یا الگوریتم رمزنگاری دست‌ساز در `wifi_link` ساخته نمی‌شود. الگوریتم‌ها و مدیریت کلید را کتابخانهٔ استاندارد DTLS انجام می‌دهد.

### 4. مالکیت کنترل و Heartbeat

احراز هویت DTLS به‌تنهایی مجوز کنترل نیست. هر peer پس از DTLS می‌تواند Heartbeat بفرستد؛ وضعیت اتصال معتبر فقط پس از دریافت `HEARTBEAT` تازه از همان peer برقرار می‌شود.

`SessionManager` در Flight Controller مالک کنترل را با شناسهٔ opaque همان DTLS peer نگه می‌دارد. API ورودی از نوع `DtlsPeerSession` است؛ این handle سازندهٔ عمومی ندارد و فقط `shahbaz::platform::esp32s3::DtlsServer` پس از handshake موفق می‌تواند آن را بسازد؛ handle از نوع move-only است تا مالکیت capability بین transport taskها کپی نشود (در تست‌ها از mock factory استفاده می‌شود). اولین Heartbeat معتبر، `sysid/compid` GCS را به همان session مقید می‌کند و source متفاوت در ادامه رد می‌شود. اولین peer احراز‌شده‌ای که درخواست کنترل معتبر `MAV_CMD_USER_1` ارسال کند مالک می‌شود. تا زمان آزادسازی یا قطع/انقضای session مالک فعلی، تمام فرمان‌های کنترلی peerهای دیگر رد می‌شوند؛ برای claim مشغول/peer غیرمالک `COMMAND_ACK/MAV_RESULT_TEMPORARILY_REJECTED`، پارامتر نامعتبر `MAV_RESULT_DENIED` و command پشتیبانی‌نشده `MAV_RESULT_UNSUPPORTED` ارسال می‌شود. peer دوم می‌تواند برای مشاهده متصل بماند، ولی مجاز به کنترل نیست.

`RSSI` به سه سطح GOOD/WEAK/CRITICAL طبقه‌بندی می‌شود. ورود به CRITICAL فقط هشدار است و به‌تنهایی نباید فرمان فرود یا تغییر حالت پرواز تولید کند. آستانه‌ها تا زمان اندازه‌گیری واقعی قابل تنظیم و غیرقطعی هستند.

### 5. اعتبار و تازگی تله‌متری

پیاده‌سازی encoder در شاخهٔ T7.1 اکنون این mappingها را دارد: `HIGHRES_IMU` از `SensorCombined` با NaN/`fields_updated`؛ `SCALED_PRESSURE` با Pa→hPa و °C→centi-°C؛ `ALTITUDE.altitude_relative` با ارتفاع مثبت‌روبه‌بالا؛ `DISTANCE_SENSOR` با m→cm و orientation رو به پایین؛ `HYGROMETER_SENSOR` با centi-°C/centi-%؛ `NAMED_VALUE_INT/FLIGHT_MS`؛ `NAMED_VALUE_FLOAT/WIFI_RSSI` و `NAMED_VALUE_INT/WIFI_QUAL`. نمونه‌های stale یا future بر اساس ساعت monotonic حذف می‌شوند. تله‌متری مشترک با `broadcast_telemetry()` و مقادیر مختص هر station مانند RSSI با `send_telemetry_to_peer()` ارسال می‌شوند تا مقدار یک گوشی برای گوشی دیگر افشا/اشتباه نشود. حدود freshness پیش‌فرض قابل تنظیم‌اند و باید با نرخ واقعی حسگر/برد در T8.4/HIL تأیید شوند.

- مقادیر ناموجود/نامعتبر طبق قرارداد پیام MAVLink با مقدار invalid استاندارد (برای نمونه NaN در فیلدهای شناور یا `fields_updated` در `HIGHRES_IMU`) اعلام می‌شوند.
- نمونهٔ منقضی نباید به‌صورت دادهٔ زنده منتشر شود؛ کلاینت نیز stale شدن هر stream را بر اساس زمان دریافت خودش تشخیص می‌دهد.
- SHT30 در v1 فقط دادهٔ محیطی اختیاری است و نباید پیش‌شرط Arm یا ورودی کنترل پرواز شود.
- mapping ارتفاع باید با قرارداد NED/ارتفاع نسبت به نقطهٔ برخاستن در PRD سازگار باشد؛ نام فیلد MAVLink به‌تنهایی جایگزین آزمون علامت/واحد نیست.

## تقسیم مسئولیت تسک‌ها

### T7.1 — لایهٔ کاربردی و سیاست لینک

- پیاده‌سازی MAVLink 2 common parser/encoder و mapping به پیام‌های داخلی شهباز؛ هستهٔ `WifiLink` در PR #27 اضافه شده است.
- مدیریت مالکیت انحصاری بر اساس handle نوع‌دار DTLS peer، Heartbeat، source identity ثابت، RSSI و تازگی داده‌ها؛ core به‌صورت fixed-memory و single-executor طراحی شده است.
- component مستقل `wifi_link` در ESP-IDF v5.4.4 build/link شود؛ `WifiLink.cpp` یک compile-time probe با static assertions دارد تا headers و کلاس‌های MAVLink روی toolchain واقعی ESP32-S3 کامپایل شوند. این probe اجرا نمی‌شود و اثبات runtime یا DTLS نیست.
- unit/integration tests روی Host با DTLS peer mock؛ این mock فقط مرز API را می‌آزماید و اثبات DTLS یا امنیت transport نیست.
- استفاده از کتابخانهٔ C رسمی MAVLink v2 و قفل‌کردن commit آن به‌صورت dependency ثابت.

### T8.4 — SoftAP، UDP و DTLS واقعی

کلاس `DtlsPeerSession` در T7.1 handle امن مرز API را تعریف می‌کند. backend اولیهٔ `DtlsServer` در `platform/esp32s3/` روی شاخهٔ T8.4 افزوده شده است؛ این کد SoftAP WPA2، UDP endpoint routing، contextهای مستقل DTLS، cookie/anti-replay، suite و DHE group pinning و تحویل plaintext احرازشده را پیاده می‌کند. commit فعلی فریمور `d4d2aa180ce5aac3120a83f8c265b707dbe5417e` در CI با Host ASan/UBSan (378/378)، TSan (41/41) و ESP-IDF v5.4.4 ESP32-S3 build/firmware artifact با موفقیت تأیید شده است. کلاینت Android نیز در commit `007315595955a342782b4273c0b539a483490b77` ایجاد و CI آن شامل Kotlin compile، unit tests، lint و assemble با موفقیت اجرا شده است. هیچ‌یک از این build/testها اثبات handshake واقعی یا رفتار رادیویی نیستند. backend در `app_main` فعال نیست؛ provisioner و composition root باید جداگانه متصل شوند.

- پیاده‌سازی SoftAP رمزدار، UDP peer management و DTLS 1.2 server در `platform/esp32s3/`؛ backend فعلی از یک socket مشترک و queue/context ثابت و مستقل برای هر endpoint استفاده می‌کند.
- ارائهٔ یک secure peer transport به `wifi_link`؛ جزئیات socket/DTLS در ماژول policy قرار نمی‌گیرد.
- فعال‌سازی پیکربندی Mbed TLS مورد نیاز در ESP-IDF v5.4.4؛ DTLS 1.2، PSK، DHE-PSK، DHM، AES-GCM و TLS server role به‌صورت explicit در `sdkconfig.defaults` تنظیم شده‌اند.
- تست‌های handshake، PSK اشتباه، datagram دست‌کاری‌شده، replay، packet loss، timeout، دو peer و اندازه‌گیری CPU/RAM/latency؛ فرم تفصیلی در `test/hil/T8_4_wifi.md` ثبت شده است و هنوز pending است.
- interoperability با Android client باید قبل از اعلام تکمیل T8.4 اثبات شود.

### کلاینت Android

مخزن رسمی کلاینت `hrka6761/Shahbaz-Android-Controller` اکنون شاخهٔ `task/t8.4-dtls-android-client` و PR #1 دارد. کتابخانهٔ `transport` از Bouncy Castle 1.87 برای DTLS 1.2 و `mavlink-kotlin` 1.2.14 برای MAVLink common dialect استفاده می‌کند؛ suite روی `TLS_DHE_PSK_WITH_AES_128_GCM_SHA256` و گروه DH روی RFC 3526 MODP Group 14 pin شده‌اند. socket به Android `Network` انتخاب‌شده برای SoftAP bind می‌شود و fallback به شبکهٔ پیش‌فرض/plaintext ندارد. CI Android run `52713253593` شامل Kotlin compile، unit tests، lint و assemble روی commit قبلی موفق است. commit جدید `c465953707c4c0f5e29fe7dd988d6ba204c61387` یک cross-library Host DTLS loopback اضافه می‌کند: کلاینت Bouncy Castle در برابر `ssl_server2` از همان Mbed TLS commit قفل‌شده در ESP-IDF v5.4.4. اجرای CI آن `52715313800` هنوز pending است؛ حتی پس از Pass شدن، این تست اثبات runtime روی برد یا interoperability رادیویی نیست. در teardown ابتدا DTLS close_notify ارسال و سپس UDP socket بسته می‌شود. تست روی گوشی فیزیکی و handshake واقعی با ESP32-S3 هنوز انجام نشده است.

## معیارهای پذیرش

### Merge لایهٔ کاربردی T7.1

1. تست‌های Host برای MAVLink parser/encoder، mapping پیام‌ها، جهت محورها/واحدها، command ACK، مالکیت دو peer، قفل source identity، ارسال unicast تله‌متری هر peer، heartbeat expiry و invalid/stale telemetry پاس شوند.
2. فقط API نوع‌دار `DtlsPeerSession` ورودی را بپذیرد؛ مسیر boolean/plaintext یا fallback ناامن در لایهٔ کاربردی وجود نداشته باشد.
3. CI شامل Host ASan/UBSan، Middleware TSan و Build/Verify firmware فعلی ESP32-S3 موفق باشد؛ `WifiLink.cpp` باید در component مستقل `wifi_link` واقعاً compile/link شود. این build به‌تنهایی نباید به‌عنوان اثبات اجرای DTLS/SoftAP تلقی شود.
4. هیچ framing، crypto یا dialect اختصاصی در لایهٔ MAVLink ساخته نشود.

### تکمیل transport در T8.4 و Android

1. Build واقعی ESP-IDF v5.4.4 با DTLS/PSK فعال موفق باشد و `DtlsServer` فقط پس از handshake موفق handle بسازد.
2. تست بین‌پلتفرمی Android ↔ ESP32-S3 ثابت کند که PSK و cipher suite دقیقاً مشترک‌اند و handshake، رمزگشایی، Heartbeat، کنترل و تله‌متری کار می‌کنند.
3. PSK اشتباه، datagram دست‌کاری‌شده، replay، timeout و قطع transport هیچ اثر کنترلی نداشته باشند.
4. CPU/RAM/latency و رفتار packet loss روی برد اندازه‌گیری شود؛ هیچ ادعای HIL، Wi-Fi واقعی یا پرواز بدون اندازه‌گیری مربوطه ثبت نشود.

## منابع مرجع

- [PX4 MAVLink architecture](https://docs.px4.io/main/en/mavlink/)
- [MAVLink 2 protocol](https://mavlink.io/en/guide/mavlink_2.html)
- [MAVLink common messages](https://mavlink.io/en/messages/common.html)
- [MAVLink manual control](https://mavlink.io/en/services/manual_control.html)
- [MAVLink command protocol](https://mavlink.io/en/services/command.html)
- [PX4 message signing limitations](https://docs.px4.io/main/en/mavlink/message_signing) — signing authenticates but does not encrypt; DTLS is selected for transport confidentiality as well.
- [ESP-IDF v5.4.4 Mbed TLS configuration](https://github.com/espressif/esp-idf/blob/v5.4.4/components/mbedtls/Kconfig)
- [DTLS 1.2, RFC 6347](https://datatracker.ietf.org/doc/html/rfc6347)
- [MAVLink Kotlin generator/library](https://github.com/divyanshupundir/mavlink-kotlin)
- [Bouncy Castle Java TLS/DTLS](https://github.com/bcgit/bc-java/tree/main/tls/src/main/java/org/bouncycastle/tls)
