# آزمایشگاه خودروی خودران — خطیابی در Webots

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](./LICENSE)

## تمرین شهری با ربات چهارچرخ ATLAS 30

[فیلم ۳۷ ثانیه‌ای با سرعت ۲٫۴ برابر](docs/media/atlas30/course.mp4) · [راهنمای فارسی و تصاویر](docs/URBAN.md) · [English guide](docs/ATLAS30.md)

[![ورود ربات به تونل](docs/media/atlas30/tunnel.jpg)](docs/media/atlas30/course.mp4)

برای اجرای مسیر کامل از `tools/urban full sign` و برای بررسی ۱۱ سناریو از `tools/test-urban` استفاده کنید.

## خطیاب

[README انگلیسی](README.md) · [راهنمای کامل فارسی](docs/GUIDE_FA.md)

[ساخت C++](docs/CPP_BUILD.md) · [مقایسهٔ Python و C++](docs/CPP_VS_PYTHON.md) · [راهنمای فنی فارسی](docs/DEEP_DIVE_FA.md)

کنترلری برای Webots R2027a که خط سیاه باریک ۴۵ میلیمتری را با یک دوربین جلو و
کنترل pure pursuit دنبال میکند. هر فریم ثبت میشود تا سرعت، حافظه، تشخیص و خطای
ردیابی بعداً قابل بررسی باشد.

**وضعیت فعلی:** نقشه مسیر بازی به طول ۱۵٫۳۶ متر است (رسیدن به انتها یک «گذر»
محسوب میشود و سپس Supervisor ماشین را برمیگرداند). دو نهایی YOLO به **۲ گذر،
۰ خروج از مسیر، ۱۰۰٪ تشخیص و RMS ۳۸٫۶ میلیمتر** رسید.

## از کجا شروع کنم؟

| هدف | بروید به |
| --- | --- |
| فقط ثابت کنم تشخیص خط کار میکند، بدون Webots | [آزمون تشخیص](#۲-آزمون-تشخیص-در-ده-ثانیه) |
| ماشین را در Webots برانم | [اجرای ماشین](#۳-اجرای-ماشین) |
| headless اجرا کرده و گزارش را ببینم | [اجرای headless](#۳-اجرای-ماشین) |
| پنجره زنده دوربین را باز کنم | [پنجره زنده](#۳-اجرای-ماشین) |
| مدل YOLO را دوباره آموزش دهم | [گردش کار YOLO](#۶-گردش-کار-yolo) |
| علت اشکال دوربین را کامل بفهمم | [راهنمای فارسی](docs/GUIDE_FA.md) |

## ۱. پیشنیازها

ابتدا Webots R2027a و [uv](https://docs.astral.sh/uv/getting-started/installation/) را نصب کنید. دستورها را در PowerShell از ریشهٔ مخزن اجرا کنید.

```powershell
uv venv --python 3.11 .venv
uv pip install --python .venv/Scripts/python.exe numpy opencv-python psutil
if (-not (Test-Path .env)) { Copy-Item .env.example .env }
```

این وابستگی‌ها برای کنترلر کلاسیک، نمایشگر و آزمون آفلاین کافی‌اند. فایل `requirements.txt` محیط اولیه با CUDA را ثبت می‌کند. متغیرهای محیطی بر `.env` اولویت دارند.

## ۲. آزمون تشخیص در ده ثانیه

این نمایش قطعی، همان خط مرکزی را یکبار روی زمینه سیاه و یکبار روی زمینه سفید
رندر میکند، مسیر ادراک واقعی را روی هر دو اجرا میکند و نقطه سبزی روی مرکز خط
تشخیصدادهشده میگذارد.

```powershell
.venv\Scripts\python.exe tools\demo_line_detection.py --no-window
# همراه پنجره زنده OpenCV:
.venv\Scripts\python.exe tools\demo_line_detection.py
# آزمون آشکارساز YOLO:
.venv\Scripts\python.exe tools\demo_line_detection.py --detector yolo --no-window
```

خروجی `logs/probe/line_detection_demo.png` است. عنوان بالا تنها زمانی `PASS`
مینویسد که هر دو فریم مرکز خطی با اطمینان حداقل `VERIFY_MIN_CONFIDENCE`
(پیشفرض ۰٫۴۵) پیدا کرده باشند. نتیجه معمول در حالت classical اطمینان ۰٫۹۹۶
در هر دو فریم است. فریمها مصنوعیاند و Webots اجرا نمیشود.

## ۳. اجرای ماشین

### رابط گرافیکی Webots

در همین PowerShell وباتس را باز کنید تا کنترلر با پایتون محیط مجازی اجرا شود. برای نصب سفارشی، `WEBOTS_HOME` را روی پوشهٔ نصب بگذارید.

```powershell
if (-not $env:WEBOTS_HOME) { $env:WEBOTS_HOME = 'C:\Program Files\Webots' }
$webots = Join-Path $env:WEBOTS_HOME 'msys64\ucrt64\bin\webotsw.exe'
$env:PATH = "$PWD\.venv\Scripts;$(Split-Path $webots);$env:PATH"
$env:LINE_FOLLOWER_ARGS = "--viewer"
& $webots --mode=realtime worlds\s_curve.wbt
```

در Webots دکمهٔ Play را بزنید تا مسیر بلند S اجرا شود. برای مسیر اصلی، در دستور بالا از `worlds\test_track.wbt` استفاده کنید. نام پوشهٔ آخرین اجرا در `logs/latest.txt` ثبت می‌شود. در آن پوشه، `frames.jsonl`، `run.json` و گزارش‌های Markdown و JSON را پیدا می‌کنید. برای تغییر محل ذخیره، `PATH_LOG_ROOT` را تنظیم کنید.

اگر Webots را از منوی Start باز می‌کنید، مسیر کامل `.venv/Scripts/python.exe` را در تنظیمات مفسر Python وارد کنید. پس از تغییر مسیر یا کالیبراسیون، `tools/build_world.py` را با پایتون محیط مجازی اجرا کنید. برای شروع دوباره، Reload World را بزنید.

### اجرای headless

ابتدا متغیرهای `$webots` و `PATH` را طبق بخش رابط گرافیکی تنظیم کنید.

```powershell
$env:LINE_FOLLOWER_ARGS = "--max-steps 200 --detector classical --tag demo"
& $webots --mode=fast --batch --stdout --stderr worlds\test_track.wbt
```

گاهی Webots پس از اتمام کنترلر در حالت `--batch` باز میماند؛ فایلهای گزارش
قبل از آن نوشته شدهاند.

### گزارش زندهٔ دوربین

![گزارش زنده با نقطهٔ سبز تشخیص روی تصویر دوربین جلو، ورودی تشخیص‌گر و ماسک سفید خط روی زمینهٔ سیاه](docs/images/live-camera-preview.png)

این نمونه با یک فریم مصنوعی و تشخیص‌گر کلاسیک EM ساخته شده است.

برای مسیر **۲۵٫۹۳ متری** با سه تغییر مسیر، `worlds/s_curve.wbt` را باز کنید. هنگام اجرا
داخل نمای سه‌بعدی Webots کلیک کنید و با **U/J** سقف سرعت، با **I/K** حد فاصلهٔ
هدف فرمان، با **R** بازنشانی تنظیمات و با **T** ثبت گزارش را کنترل کنید.
[راهنمای مسیر S، تصاویر دوربین و آزمون سرعت](docs/S_CURVE_TEST.md)

دستور اجرای گرافیکی پایتون، پنجرهٔ **Autonomous Car - Vision Lab** را با اولین
فریم باز می‌کند. در تصویر دوربین جلو، منحنی مسیر با رنگ کهربایی و یک نقطهٔ
سبز روی خط تشخیص‌داده‌شده نمایش داده می‌شود. نمای بالا، ماسک تشخیص را به
صورت خط سفید روی زمینهٔ سیاه نشان می‌دهد. گزارش زنده سرعت، فرمان چرخ‌ها،
پیشرفت، اعتماد تشخیص، خطای عرضی، زمان پردازش و زاویهٔ دوربین را نشان می‌دهد.
برای اجرای YOLO، `--detector yolo` را به `LINE_FOLLOWER_ARGS` اضافه کنید.

کلیدهای `1`، `2` و `3` به ترتیب شبکه، منحنی و نقطه را روشن یا خاموش
می‌کنند. با `s` تصویر گزارش ذخیره می‌شود. `q` یا `Esc` اجرا را به پایان
می‌رساند تا گزارش نهایی نوشته شود. در هر دو نسخهٔ پایتون و C++، HUD وباتس
سرعت هدف، نرخ چرخش و فرمان چرخ‌ها را نیز نمایش می‌دهد.

تصویر تقویتشده همان چیزی است که ادراک میبیند — کنتراست (CLAHE) و وضوح
(unsharp) قبل از تشخیص در هر دو نسخه پایتون و C++ اعمال میشود. رزولوشن
۶۴۰x۴۸۰ باقی میماند. تنظیمات در `.env` (مقادیر پیشفرض):

```ini
ENHANCE_ENABLED=true
ENHANCE_CLIP_LIMIT=2.0
ENHANCE_TILES_X=8
ENHANCE_TILES_Y=6
ENHANCE_UNSHARP_AMOUNT=0.6
ENHANCE_UNSHARP_SIGMA=1.0
ENHANCE_UNSHARP_RADIUS=3
VIEW_SHOW_GRID=true
VIEW_SHOW_ENHANCED=true
```

برای بازگشت به رفتار دوربین خام، `ENHANCE_ENABLED=false` بگذارید.

### اطلاعات برنامه و محافظ نقطه شروع

کنترلر اطلاعات اجرا را در چهار جا نشان می‌دهد:

- **HUD در Webots** — پروژه، فایل واقعی جهان، کنترلر/آشکارساز، هش منبع،
  مانت دوربین، وضعیت ردیابی، اعداد تشخیص (`det_conf`، `mask_px`، `infer_ms`)،
  وضعیت دوربین و زمانها (`vision_ms`، `frame_ms`، `enhance_ms`، تغییرات
  CLAHE و وضوح) در گوشهٔ بالا-چپ نمای سه‌بعدی.
- **بلوک viewer** — همان اطلاعات پروژه/جهان/محافظ/وضعیت/تشخیص/زمانها در
  پنجره OpenCV هنگام فعالبودن `--viewer`.
- **بنر کنسول** — هنگام شروع، همراه مسیر کامل فایل جهان.
- **وضعیت دوره‌ای** — هر `SIM_STATUS_EVERY` گام (پیش‌فرض ۲۰۰).

هنگام شروع، کنترلر موقعت ربات را با نقطه شروع مقایسه می‌کند. اگر جهان در حین
اجرا ذخیره شده باشد، هشدار بلند `START POSE MISMATCH` چاپ می‌شود و ربات
**به نقطه شروع برگردانده می‌شود**. تلورانس‌ها `SIM_START_TOL_M`،
`SIM_START_Y_TOL_M`، `SIM_START_TOL_DEG` و `SIM_START_TILT_DEG` هستند.
برای خاموش کردن HUD مقدار `HUD_ENABLED=false` بگذارید؛ HUD فقط در GUI کار
می‌کند و در batch بی‌ضرر است.

دقیقاً این جهان را باز کنید:
`C:\Users\farza\Documents\autonomous-car-lab-webots\worlds\test_track.wbt`.
اگر مسیر کنسول شامل `autonomous-car-lab` باشد ولی `autonomous-car-lab-webots`
نداشته باشد، نسخهٔ قدیمی را باز کرده‌اید که دوربین و کنترلر متفاوتی دارد.

## ۴. تنظیمات و کلیدها

گروههای تنظیمات در `.env`:

| گروه | شامل |
| --- | --- |
| `PATH_*` | جهان، مسیر خط، دیتاست، وزنها، لاگ و Webots |
| `CAM_*`, `VEH_*`, `BEV_*` | مانت و میدان دید دوربین، عرض ماشین، شبکه bird's-eye |
| `SEG_*`, `FIT_*`, `CTRL_*` | مدل خط، برازش مقاوم، بهره pure pursuit |
| `YOLO_*`, `LOG_*`, `REPORT_*` | تشخیص، لاگ و شاخصها |
| `SIM_*`, `GATE_*`, `VERIFY_*`, `WORLD_*` | پیشفرض دو، دروازه انتقال، آزمون و هندسه جهان |
| `ENHANCE_*` | تقویت تصویر دوربین: CLAHE + unsharp (فعال بصورت پیشفرض، ۶۴۰x۴۸۰) |
| `VIEW_*` | پنجره زنده: رنگ، موقعیت، کلیدها و عکس |
| `HUD_*` | HUD در Webots: فعال‌سازی، موقعیت، رنگ و دورهٔ به‌روزرسانی |

`config.txt` یادداشت قدیمی نقشه است؛ منبع واقعی `tools/build_world.py` به همراه
`.env` است. `.env` واقعی را وارد Git نکنید.

کلیدهای کنترلر از طریق `LINE_FOLLOWER_ARGS` تنظیم میشوند:

| کلید | کار |
| --- | --- |
| `--max-steps N` | توقف پس از N گام و نوشتن گزارش |
| `--detector classical\|yolo` | آشکارساز (پیشفرض `classical`) |
| `--model PATH` | وزن segmentation مربوط به YOLO |
| `--viewer` | باز کردن پنجره زنده |
| `--debug-frames` | ذخیره دورهای تصاویر bird's-eye |
| `--capture-frame P` | نوشتن یک فریم دوربین در PPM |
| `--capture-at-step N` | صبر تا آماده شدن رندرر |
| `--capture-only` | توقف پس از ذخیره فریم |
| `--capture-poses DIR` | ذخیره ۴۰ حالت و توقف |
| `--no-reset` | عدم بازگشت به نقطه شروع |
| `--tag NAME` | پسوند پوشه لاگ |
| `--path-json PATH` | جایگزینی فایل مسیر |

## ۵. نحوهٔ کار

```mermaid
flowchart LR
    A[فریم دوربین ۶۴۰x۴۸۰] --> A2[CLAHE + unsharp تقویت تصویر]
    A2 --> B[شبکه bird's-eye]
    B --> C{آشکارساز}
    C -->|classical| D[مدل سهجزئی خط/جاده/کف]
    C -->|YOLO| E[ماسک segmentation]
    D --> F[نقاط مرکز وزندار]
    E --> F
    F --> G[برازش درجه دوم: x = a*d^2 + b*d + c]
    G --> H[Pure pursuit + سرعت وابسته به اطمینان]
    A2 -.-> V[پنجره زنده: خام / تقویت / ماسک + شبکه]
    C -.-> HUD[HUD وباتس: تشخیص + زمانها]
```

دوربین Webots محور محلی **+X** را نگاه میکند، نه −Z. مانت ۴۰ درجه به پایین و
۲۷۰ درجه چرخش دور محور نوری دارد و `calibration.CAMERA_AXES` محورهای تصویر را
به چارچوب (راست، بالا، عقب) تبدیل میکند. پس از تغییر ثوابت دوربین جهان را دوباره
بسازید.

## ۶. گردش کار YOLO

برای اجرای مدل موجود، وابستگی‌های اختیاری را نصب کنید. آموزش با `--device 0` به GPU سازگار با CUDA نیاز دارد.

```powershell
uv pip install --python .venv/Scripts/python.exe ultralytics
.venv/Scripts/python.exe tools/demo_line_detection.py --detector yolo --no-window
```

مدل موجود `yolov8n-seg` با ۳۰ epoch و اندازه تصویر ۳۲۰ آموزش دیده است؛
پیشفرض `params.TRAIN` برابر ۶۰/۶۴۰ است، پس برای بازتولید باید کلیدها را بدهید.

```powershell
.venv\Scripts\python.exe tools\make_synth_data.py
.venv\Scripts\python.exe tools\train_yolo.py --epochs 30 --imgsz 320 --batch 8 --device 0
.venv\Scripts\python.exe tools\verify_perception.py --detector yolo
```

پیش از رانندگی با YOLO، فریمهای مختلفی از Webots بگیرید و دروازه انتقال را اجرا
کنید. این دروازه نرخ تشخیص (حداقل ۹۰٪)، اختلاف میانهٔ جانبی (کمتر از ۲۰
میلیمتر) و کسر فریمهای معتبر را میسنجد؛ آستانهٔ IoU ندارد.

```powershell
$env:LINE_FOLLOWER_ARGS = "--capture-poses logs/probe/poses --detector yolo"
& $webots --mode=fast --batch --stdout --stderr worlds\test_track.wbt
.venv\Scripts\python.exe tools\check_live_frames.py logs\probe\poses
```

## ۷. آزمون و نتایج فعلی

```powershell
.venv\Scripts\python.exe tools\verify_perception.py
.venv\Scripts\python.exe tools\verify_perception.py --detector yolo
```

هر دو آزمون آفلاین پنج حالت را میگذرانند.

| بررسی | نتیجه |
| --- | --- |
| اصلاح دوربین | اطمینان حدود ۰٫۹۹۹ و RMS حدود ۵ میلیمتر |
| مدل آموزشدیده | mAP50 ۰٫۹۷۸ / mAP50-95 ۰٫۸۹۳ |
| دروازه فریم زنده | ۴۰ حالت، ۱۰۰٪ تشخیص، اختلاف میانه ۹٫۱ میلیمتر |
| دو نهایی YOLO | **۲ گذر، ۰ خروج از مسیر، ۱۰۰٪ تشخیص، RMS ۳۸٫۶ میلیمتر** |

مانع نارنجی از `(0.225, 1.332)` به `(0.20, 1.65)`، کمی بیرون لبه جاده، منتقل
شد. دوهای قدیمیتر که در آنها مانع مسیر را مسدود میکرد فقط بهصورت محلی نگه
داشته شدهاند؛ جزئیات در راهنمای فارسی است.

## ۸. گزارش‌ها و لاگ‌ها

`report.md` و `report.json` در پایان هر اجرا نوشته می‌شوند و سرعت اندازه‌گیری‌شده،
سرعت فرمانی، زمان پردازش تصویر، مصرف حافظه، تأخیر و نرخ تشخیص YOLO،
پوشش برازش و خطای جانبی را ثبت می‌کنند. گزارش و HUD زبان کنترلر، روش تشخیص و نوع
تقویت تصویر را نشان می‌دهند. روش کلاسیک از EM استفاده می‌کند. در پایتون
OpenCV می‌تواند برای تیز کردن تصویر و نمایشگر استفاده شود. YOLO در پایتون
با Ultralytics/PyTorch و در C++ با ONNX Runtime اجرا می‌شود.

برای مقایسهٔ دو اجرای پایان‌یافته، نام پوشه‌ها را در دستور زیر جایگزین کنید.
برای سنجش تفاوت زبان‌ها، مسیر، روش تشخیص، تنظیمات مدل و سقف گام را یکسان بگیرید.

```powershell
.venv\Scripts\python.exe tools\run_report.py --compare logs\PY_RUN logs\CPP_RUN
```

برای اجرای دسته‌ای از `--max-steps N` استفاده کنید تا کنترلر پیش از بستن Webots
گزارش را بنویسد. گزارش اجراهای قدیمی با دستور زیر بازسازی می‌شود.

```powershell
.venv\Scripts\python.exe tools\run_report.py --all
```

## ۹. عیب‌یابی

| نشانه | راهحل |
| --- | --- |
| `python` نمیتواند numpy را وارد کند | از `.venv\Scripts\python.exe` استفاده کنید. |
| Webots بعد از اجرای batch باز میماند | طبیعی است؛ فایلهای report.md و report.json نوشته شدهاند. در صورت لزوم فرآیند را متوقف کنید. |
| پنجره viewer باز نمیشود | از `--mode=realtime` با GUI استفاده کنید؛ در headless از عکسها یا دمو استفاده کنید. |
| تغییرات `.env` اعمال نمیشوند | مطمئن شوید `.env.example` را کپی کرده و نام کلیدها دقیق است. |
| تصویر دوربین بعد از رانندگی کج است | احتمالاً جهان در حین اجرا ذخیره شده است. آن را Reload کنید یا `git restore worlds/test_track.wbt` بزنید؛ هرگز در حین اجرا ذخیره نکنید. |
| تصویر دوربین از ابتدا کج است | جهان را پس از تغییر ثوابت دوربین دوباره بسازید. |
| پیام `START POSE MISMATCH` میآید | جهان در حین اجرا ذخیره شده است؛ کنترلر خودش ربات را برمیگرداند، ولی جهان را Reload کنید و در حین اجرا ذخیره نکنید. |
| HUD دیده نمیشود | HUD فقط در GUI و با `--mode=realtime` و `HUD_ENABLED=true` کار میکند. |
| مسیر کنسول مربوط به پروژهٔ قدیمی است | `autonomous-car-lab-webots` را باز کنید، نه `autonomous-car-lab` را؛ نسخهٔ قدیمی دوربین و کنترلر متفاوتی دارد. |
| دمو `FAIL` میگوید | رنگهای صحنه سیاه/سفید را در `tools/demo_line_detection.py` بررسی کنید؛ آستانه اطمینان را کاهش ندهید. |

## ۱۰. ساختار پروژه

| مسیر | نقش |
| --- | --- |
| `tools/build_world.py` | تولید جهان و مسیر و هندسه نقشه |
| `worlds/test_track.wbt`, `worlds/test_track.path.json` | جهان ساختهشده و داده مسیر |
| `controllers/line_follower/` | ادراک، YOLO، کنترل، کالیبراسیون، لاگ، گزارش و viewer |
| `controllers/line_follower/models/` | وزنها و `training.json` |
| `config.py`, `.env.example` | بارگذار تنظیمات و پیشفرضها |
| `tools/make_synth_data.py`, `tools/train_yolo.py` | رندر دیتاست و آموزش |
| `tools/verify_perception.py`, `tools/check_live_frames.py` | آزمون آفلاین و دروازه انتقال |
| `tools/demo_line_detection.py` | دموی مقایسه تشخیص روی زمینه سیاه و سفید |
| `tools/run_report.py` | بازسازی گزارش دوها |
| `controllers/camera_probe*` | پروبهای توسعه با همان مسیر کالیبرهشده و viewer |
| `docs/GUIDE_FA.md` | توضیح کامل فارسی مراحل و اصلاح دوربین |
| `graphify-out/` | نمودار دانش ذخیرهشده مربوط به قبل از اصلاحات |

## ۱۱. نکات طراحی و محدودیتها

- تصمیمگیریمستقیم بر اساس پیکسل خام وجود ندارد؛ عدم قطعیت اطمینان و سرعت را
  بهآرامی کاهش میدهد.
- موقعت حقیقی در کنار تخمین مدل ثبت میشود؛ همین موضوع اشکال قدیمی دوربین را
  آشکار کرد.
- اجتناب از مانع جزو اهداف نیست؛ ماشین از کنار مانع منقلشده رد میشود.
- `graphify-out/GRAPH_REPORT.md` مربوط به قبل از اصلاحات است؛ در صورت نیاز
  نمودار دانش را دوباره بسازید.

## مشارکت

Issue و Pull Request پذیرفته می‌شود. لطفاً تغییرات را کوچک و متمرکز نگه دارید و بنویسید چه چیزی را تغییر داده‌اید و چگونه آن را بررسی کرده‌اید.

## مجوز

این پروژه تحت [مجوز MIT](./LICENSE) منتشر شده است — Copyright (c) 2026 Farzad Taherzade.
