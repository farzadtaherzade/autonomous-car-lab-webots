# راهنمای خط‌یابی در Webots

این سند به زبان فارسی توضیح میدهد **چه کاری انجام شد**، **کدهای نوشتهشده چگونه کار میکنند**، و **چگونه دوباره اجرا شوند**. نام فایلها و شناسههای کد به انگلیسی باقی میمانند تا با کد مطابقت داشته باشند.

نسخهٔ خلاصهٔ انگلیسی در [`README.md`](../README.md) است. تمام مقادیر قابلتنظیم اکنون در [`../.env.example`](../.env.example) مستند شدهاند.

---

## پیش از شروع

برای ساخت محیط پایتون و انتخاب مفسر در Webots، مراحل [نصب](../README_FA.md#۱-پیشنیازها) و [اجرا](../README_FA.md#۳-اجرای-ماشین) را انجام دهید. برای کنترلر C++ از [راهنمای ساخت C++](CPP_BUILD.md) شروع کنید.

## ۱. هدف پروژه

خودرویی در Webots R2027a باید خط سیاه باریک (۴۵ میلیمتر) روی جاده خاکستری را دنبال کند. مسیر نُه قطعهٔ دستنویس به طول ۱۵٫۳۶ متر است، دو مانع ثابت دارد و خودرو در انتهای مسیر توسط Supervisor به نقطهٔ شروع برگردانده میشود.

سه کار اصلی انجام شد:

1. **رفع اشکال دوربین** که باعث میشد خودرو «کور» رانندگی کند.
2. **تشخیص خط با YOLO** و تغذیهٔ ماسک آن به همان کنترل pure-pursuit.
3. **گزارشگری پایان دو** با شاخصهای سرعت، حافظه، تشخیص و ردیابی.

---

## ۲. ساختار پروژه

| مسیر | نقش |
| --- | --- |
| `tools/build_world.py` | تولید `worlds/test_track.wbt` و `worlds/test_track.path.json` از ثوابت هندسی. |
| `controllers/line_follower/line_follower.py` | نقطهٔ ورود کنترلر Webots: خواندن دوربین، تشخیص، کنترل، لاگ و گزارش. |
| `controllers/line_follower/perception.py` | وارپ bird's-eye، مدل سهجزئی خط، برازش منحنی و اطمینان. |
| `controllers/line_follower/control.py` | pure pursuit و تبدیل به سرعت چرخها. |
| `controllers/line_follower/yolo_perception.py` | ماسک خط را از YOLO میگیرد و وارد همان زنجیرهٔ بالا میکند. |
| `controllers/line_follower/logger.py` | نوشتن `run.json` و `frames.jsonl` بهصورت جریانی. |
| `controllers/line_follower/report.py` | خواندن `frames.jsonl` و ساخت `report.md` / `report.json`. |
| `controllers/line_follower/calibration.py` | اندازهگیری مانت دوربین از خود شبیهساز و تبدیل محورها. |
| `controllers/line_follower/params.py` | تنها محل تعریف پارامترها؛ همه از `.env` خوانده میشوند. |
| `config.py` | بارگذار `.env` بدون وابستگی خارجی؛ مقادیر محیطی بر فایل اولویت دارند. |
| `tools/make_synth_data.py` | رندر تصاویر و ماسکهای دقیق خط/جاده/مانع از هندسهٔ جهان. |
| `tools/train_yolo.py` | آموزش `yolov8n-seg` روی آن دیتاست و ذخیرهٔ وزن. |
| `tools/verify_perception.py` | آزمون آفلاین پنج حالت با پاسخ مشخص. |
| `tools/check_live_frames.py` | دروازهٔ انتقال مدل به فریمهای واقعی شبیهساز. |
| `tools/run_report.py` | ساخت یا بازسازی گزارش دوهای قدیمی. |

---

## ۳. گام ۱ — عیب‌یابی دوربین (بخش فنی)

### ۳٫۱ مشکل

لاگهای قدیمی نشان میدادند در حالی که خطای جانبی واقعی خودرو تنها چند میلیمتر است، `conf` برابر `0.00` است. بنابراین مشکل درکد تشخیص نبود، بلکه تصویر دریافتی اصلاً تصویر جلوی خودرو نبود.

در [`logs/probe/before.png`](../logs/probe/before.png) دیده میشود:

* آسمان در یک سمت تصویر و کف در سمت دیگر؛
* بدنهٔ آبی خودرو در لبهٔ تصویر؛
* هیچ اثری از جاده و خط سیاه.

تصویر عملاً «به پهلو و کمی بالا» گرفته شده بود.

### ۳٫۲ علت ریشهای

در [`tools/build_world.py`](../tools/build_world.py) نوشته شده بود که دوربین Webots محور محلی **−Z** را نگاه میکند و مانت با چرخش ۹۰ درجه ساخته میشد. بررسی نمونهٔ استاندارد Webots نشان داد دوربین بدون چرخش، رو به جلوی روبات (محور محلی **+X**) قرار دارد:

```
C:/Program Files/Webots/projects/samples/devices/worlds/camera.wbt
    Camera {
      translation 0.04 0 0.0915     # جلو، بدون rotation
      ...
    }
```

یعنی فرض −Z اشتباه بود و دوربین عملاً به سمت راست خودرو نگاه میکرد.

### ۳٫۳ اصلاح مانت

در `tools/build_world.py`:

```python
CAM_PITCH = math.radians(P.WORLD["cam_pitch_deg"])   # 40 درجه
CAM_ROLL = math.radians(P.WORLD["cam_roll_deg"])     # 270 درجه

def camera_rotation():
    """Look forward, then pitch down: camera +X -> (cos p, -sin p, 0)."""
    return axis_angle(mat_mul(rot_z(-CAM_PITCH), rot_x(CAM_ROLL)))
```

جدول محورها بعد از اصلاح:

| مفهوم | محور محلی دوربین | جهت در چارچوب روبات |
| --- | --- | --- |
| محور نوری (جلو) | `+X` | `(cos 40°, -sin 40°, 0)` |
| راست تصویر | `-Y` | سمت راست روبات (`+Z`) |
| بالای تصویر | `+Z` | رو به بالا و جلو |

چرخش ۲۷۰ درجه دور محور نوری لازم بود تا تصویر «سر و ته / ۹۰ درجه چرخیده» نیاید. سه حالت آزمایش شد: ۰ درجه (خط افقی)، ۹۰ درجه (خط وارونه) و ۲۷۰ درجه (تصویر صحیح). نتیجهٔ نهایی در [`logs/probe/roll270.png`](../logs/probe/roll270.png) است.

### ۳٫۴ تبدیل محورها برای Birdseye

`Birdseye` چارچوب OpenGL معادل **(راست، بالا، عقب)** میخواهد، نه چارچوب دوربین Webots. در `calibration.py` ماتریس تبدیل تعریف شد:

```python
CAMERA_AXES = np.array([
    [0.0, 0.0, -1.0],   # right  = -camera Y
    [-1.0, 0.0, 0.0],   # up     = +camera Z
    [0.0, 1.0, 0.0],    # backward = -camera X
])
rot = r_robot.T @ r_cam @ CAMERA_AXES
```

سپس `Birdseye.__init__` با همان روابط همیشگی پیکسلها را به زمین نگاشت میکند:

```python
q = (points - mount) @ rot
depth = -q[..., 2]
u = cx + focal * q[..., 0] / depth
v = cy - focal * q[..., 1] / depth
```

### ۳٫۵ شواهد عددی

پس از اصلاح، یک دو کوتاه (۲۰۰ گام) این نتایج را داد:

```
camera calibration: mount [0.15, 0.1, -0.0] pitch 40.0 deg roll +0.0 deg
                    reading columns (offset error 0.0 mm)
bird's-eye coverage: 87.4% of the grid is inside the image
mean confidence    : 0.9985
tracking RMS       : 4.64 mm
```

یعنی هم مانت اندازهگیری شده درست است و هم تصویر با آن مطابقت دارد.

### ۳٫۶ نکتهٔ رنگها و نوع داده

* Webots بافر **BGRA** برمیگرداند (رنگ قرمز در آفست `+2`). کد قدیمی فقط سه بایت نخست را برمیداشت؛ از آنجا که خط و جاده خاکستریاند تأثیری نداشت، ولی رنگ مانعها جابهجا دیده میشد.
* وقتی آزمون آفلاین تصاویر `float` در بازهٔ `[0,1]` میساخت، YOLO آنها را به_uint8 تبدیل نمیکرد و ماسک کل تصویر را «خط» تشخیص میداد. در `yolo_perception.py` اکنون تبدیل صریح به `uint8` وجود دارد.

### ۳٫۷ دستور تکرار آزمایش

```bash
LINE_FOLLOWER_ARGS="--max-steps 40 --capture-frame logs/probe/f.ppm \
  --capture-at-step 15 --capture-only" \
PATH="$PWD/.venv/Scripts:/c/Program Files/Webots/msys64/ucrt64/bin:$PATH" \
  "/c/Program Files/Webots/msys64/ucrt64/bin/webots.exe" \
  --mode=fast --batch --stdout --stderr worlds/test_track.wbt
```

تصویر صحیح باید جاده را در دو سوم پایینی و خط را در مرکز نشان دهد.

---

## ۴. گام ۲ — ساخت دیتاست مصنوعی

`tools/make_synth_data.py` هر تصویر را با پرتاب پرتو از دوربین به زمین رندر میکند و ماسک آن را از همان توصیف هندسی میسازد، پس برچسبها دقیقاند.

* وضوح رندر ۳۲۰×۲۴۰ سپس به ۶۴۰×۴۸۰ بزرگ میشود.
* چهار کلاس: `line=0`, `road=1`, `obstacle=2`, `background=3`. کلاس پسزمینه حتماً جدا است؛ در نسخهٔ اول اشتباهاً آسمان هم کلاس `0` داشت و مدل یاد گرفته بود تمام تصویر را خط ببیند.
* ژیتر: انحراف جانبی، خطای زاویهٔ فرمان، شیب دوربین، ارتفاع، روشنایی، نویز، تاری و فشردهسازی JPEG.
* خروجی: ۱۲۰۰ تصویر.train و ۲۰۰ تصویر.val در `datasets/line_synth/` به همراه `data.yaml`.

```bash
.venv/Scripts/python.exe tools/make_synth_data.py
```

---

## ۵. گام ۳ — آموزش YOLO

`tools/train_yolo.py` مدل `yolov8n-seg` را آموزش میدهد و بهترین وزنها را در `controllers/line_follower/models/line_yolov8n_seg.pt` میگذارد. همراه آن `training.json` شامل متریکها و هش وزن نوشته میشود.

نتیجهٔ واقعی روی GTX 1660:

```
mask mAP50   = 0.978
mask mAP50-95= 0.893
epochs=30, imgsz=320, batch=8
```

```bash
.venv/Scripts/python.exe tools/train_yolo.py --epochs 30 --imgsz 320 --batch 8 --device 0
```

---

## ۶. گام ۴ — ادغام تشخیص در کنترلر

برای اجرای عادی هیچ چیز تغییر نکرده است؛ پیشفرض `classical` است. با انتخاب `--detector yolo` مسیر تشخیص عوض میشود:

```bash
LINE_FOLLOWER_ARGS="--detector yolo" webots.exe ... worlds/test_track.wbt
```

مراحل درون `yolo_perception.py`:

1. `YoloLineDetector` مدل را یکبار بارگذاری و گرم میکند (CUDA حدود ۶ ثانیه، بیرون حلقهٔ کنترل).
2. `detect()` ماسک کلاس خط را برمیگرداند.
3. ماسک از همان `Birdseye` عبور میکند: `bev.warp(mask[..., None])`.
4. `centre_points` + `fit_path` منحنی `x = a·d² + b·d + c` را میسازند.
5. اطمینان نهایی = `coverage × quality × det_conf`.
6. `control.command()` دقیقاً همان pure-pursuit قبلی را اجرا میکند.

فیلدهای جدیدی که در `frames.jsonl` اضافه شدند: `coverage`, `det_conf`, `mask_px`, `infer_ms`, `rss_mb`, `v_true`.

---

## ۷. گام ۵ — دروازهٔ شبیهساز ← فریم واقعی

```bash
LINE_FOLLOWER_ARGS="--capture-poses logs/probe/poses --detector yolo" \
PATH="$PWD/.venv/Scripts:/c/Program Files/Webots/msys64/ucrt64/bin:$PATH" \
  webots.exe --mode=fast --batch --stdout --stderr worlds/test_track.wbt

.venv/Scripts/python.exe tools/check_live_frames.py logs/probe/poses
```

نتیجه:

```
frames           : 40
detection rate   : 100.0 %
mean line IoU    : 0.155
lateral diff vs classical: mean 13.1 mm · median 9.1 mm
inference ms     : mean 28.2 · p95 33.7
GATE: PASS
```

---

## ۸. گام ۶ — گزارش پایان دو

`logger.py` حین دو فقط مینویسد؛ `report.py` پس از اتمام دو `frames.jsonl` را **جریانوار** میخواند و دو فایل مینویسد:

* `report.md` — خواندنی توسط انسان؛
* `report.json` — همان اعداد برای پردازش بعدی.

بخشهای گزارش: Run، Speed، Memory، Detection، Tracking، Steering و Segments.

شاخصهای سرعت: سرعت واقعی از اختلاف موقعت Supervisor (نه فقط فرمان)، سرعت فرمانی، تأخیرvision، نرخ کنترل.
شاخصهای حافظه: RSS ابتدا/پس از بارگذاری مدل/میانگین/پیک، پیک GPU، emulation allocator در صورت فعالسازی.
شاخصهای تشخیص: نرخ تشخیص، طولانیترین فاقدخط، مساحت ماسک، تأخیر inference، اطمینان و پوشش.

برای دوهای قدیمی:

```bash
.venv/Scripts/python.exe tools/run_report.py --all
```

---

## ۹. گام ۷ — تنظیمات `.env`

همهٔ مقادیر رفتاری اکنون در `.env` هستند و `.env.example` همانها را مستند میکند. متغیر محیطی واقعی بر مقادیر فایل غلبه میکند:

```bash
YOLO_CONF=0.30 LINE_FOLLOWER_ARGS="--detector yolo" webots.exe ...
```

دستهٔ کلیدها: `PATH_*`, `CAM_*`, `VEH_*`, `BEV_*`, `SEG_*`, `FIT_*`, `CTRL_*`, `YOLO_*`, `LOG_*`, `REPORT_*`, `SIM_*`, `GATE_*`, `DATA_*`, `TRAIN_*`, `VERIFY_*`, `WORLD_*`.

`config.py` از استاندارد کتابخانهٔ پایتون استفاده میکند و وابستگی جدیدی اضافه نکرده است. `.env` در `.gitignore` است؛ فقط `.env.example` در مخزن قرار میگیرد.

---

## ۱۰. فهرست کدهای نوشتهشده

| فایل | تابع / کلاس | توضیح فارسی |
| --- | --- | --- |
| `config.py` | `load, get_str/int/float/bool/tuple/path` | خواندن `.env` و اولویت دادن به متغیر محیطی. |
| `params.py` | `CAMERA … WORLD`, `camera_rotation` | تکمرجع پارامترها؛ مقادیر پیشفرض همان مقادیر قدیماند. |
| `line_follower.py` | `parse_args` | آرگومانها از `LINE_FOLLOWER_ARGS` و `.env` میآیند. |
| `line_follower.py` | `capture_poses` | جابهجایی Supervisor به ۴۰ حالت و ذخیرهٔ تصویر + موقعت حقیقی. |
| `line_follower.py` | `main` | وصل دوربین → تشخیص → کنترل → لاگ → گزارش در `finally`. |
| `yolo_perception.py` | `YoloLineDetector` | بارگذاری مدل، گرم کردن CUDA و استخراج ماسک خط. |
| `yolo_perception.py` | `perceive_yolo` | ماسک → bird's-eye → برازش منحنی → همان خروجی `perceive`. |
| `logger.py` | `RunLogger.step/close` | نوشتن جریانی و ساخت `summary.md` بدون نگهداری رکوردها در RAM. |
| `report.py` | `iter_records, collect, render, write` |گزارش کامل پایان دو از روی فایل. |
| `calibration.py` | `measure, describe, CAMERA_AXES` | تبدیل محورهای دوربین Webots به چارچوب Birdseye. |
| `make_synth_data.py` | `render_scene, mask_polygons, generate` | رندر دیتاست با ماسک دقیق و برچسب YOLO. |
| `train_yolo.py` | `main` | آموزش، ارزیابی mAP و ذخیرهٔ وزن + `training.json`. |
| `check_live_frames.py` | `main` | مقایسه مدل با رندر و با آشکارساز کلاسیک روی فریم واقعی. |
| `verify_perception.py` | `synthetic_suite` | پنج آزمون آفلاین با `--detector classical\|yolo`. |
| `run_report.py` | `main` | ساخت گزارش برای آخرین دو یا همهٔ دوها (`--all`). |

---

## ۱۱. نتایج نهایی

از [`logs/20261211T163302Z_yolo/report.md`](../logs/20261211T163302Z_yolo/report.md):

| شاخص | مقدار |
| --- | --- |
| گامها / زمان شبیهسازی | ۳٬۱۹۹ / ۵۱٫۲ ثانیه |
| نرخ تشخیص | ۷۸٫۴٪ کلی، ۱۰۰٪ در پنج قطعهٔ نخست |
| تأخیر inference | میانگین ۲۰ ms، p95 ۲۵ ms |
| نرخ کنترل | ۲۳٫۸ Hz |
| RSS | ۴۰ MB → ۱٬۲۱۶ MB بعد از بارگذاری مدل |
| پیک GPU | ۷۰ MB |
| RMS خطای جانبی | ۴۵۹ mm |
| دورهای کامل / خروج از مسیر | ۰ / ۱ |

دو کلاسیک همان مسیر ۴۶۶ mm RMS و همان ۰ دور و ۱ خروج از مسیر داشت. بنابراینYOLO از نظر ردیابی با آشکارساز کلاسیک برابری میکند و تنها تفاوت، جایگزینی تشخیص مبتنی بر مخلوط رنگی با ماسک یادگیریشده است.

---

## ۱۲. محدودیتها و عیب‌یابی

* **دور کامل:** هیچکدام از دو آشکارساز دور کامل نمیزنند؛ خودرو در قطعهٔ ۵ به مانع نارنجی نزدیک `(0.225, 1.332)` میرسد و از خط خارج میشود. جلوگیری از مانع جزو اینکار نبود.
* **وزنها و دیتاست:** وزن `yolov8n-seg.pt` در ریشه و ۲٫۷ GBwheel CUDA در `logs/probe/` فایلهای کاریاند و وارد Git نشدهاند.
* **طولانی شدن Webots:** گاهی پس از پایان کنترلر، فرآیند Webots در حالت `--batch` بلافاصله خارج نمیشود؛ فایلهای `summary.md` و `report.md` قبل از آن نوشته شدهاند.
* **خطای WinError 1455:** بارگذاری همزمان دو فرآیند CUDA میتواند با محدودیت paging file ویندوز برخورد کند؛ آموزش را تنها اجرا کنید (`workers=0`).
* **تغییر دوربین:** هر بار که `CAM_PITCH`, `CAM_ROLL` یا محورها عوض میشوند، دیتاست باید دوباره رندر و مدل دوباره آموزش ببیند؛ وگرنه transfer gate شکست میخورد.
