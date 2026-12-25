# بداية شغل Michael وBola: Ubuntu + Raspberry Pi 5 + USB Camera

الحزمة مرحلة Bench للـVision، وتعمل قبل تجهيز العربية والمسار النهائي. لا تحتاج ROS أو ESP32 أو Motors لتشغيلها. الـROS packaging والـGround Mapping والتحكم في العربية مراحل لاحقة.

## 1. التجهيز على الـPi نفسه

الأوامر التالية تُنفّذ في Terminal على Ubuntu الموجود على الـPi، أو بعد الاتصال به عبر SSH. لا تنفّذها في Windows PowerShell.

```bash
cat /etc/os-release
uname -m
sudo apt update
sudo apt install -y python3-opencv python3-numpy v4l-utils usbutils unzip
python3 -c "import cv2, numpy; print('OpenCV:', cv2.__version__)"
lsusb
v4l2-ctl --list-devices
```

هذه البداية تستخدم حزم Ubuntu مع system Python. لو تستخدم virtual environment، اخرج منه لهذه الخطوات حتى يستطيع Python قراءة الحزم المثبتة بـapt. وجود الكاميرا في lsusb وحده لا يثبت أن الفيديو يعمل.

اختَر مسار Video Capture الخاص بكاميرتك من نتيجة الأمر السابق. قد تعرض الكاميرا أكثر من /dev/videoN؛ بعضها metadata وليس فيديو. رقم video0 مجرد مثال. اعرض الإمكانيات الفعلية:

```bash
v4l2-ctl -d /dev/video0 --all
v4l2-ctl -d /dev/video0 --list-formats-ext
```

لو ظهر Permission denied، افحص `ls -l /dev/video0` و`id`. إذا كان الجهاز تابعًا لمجموعة video وحسابك ليس عضوًا بها، نفّذ `sudo usermod -aG video "$USER"` ثم سجّل خروجًا ودخولًا، أو أعد اتصال SSH. لا تشغّل أدوات التصوير بـsudo لحل المشكلة.

فك ZIP في مجلد المنزل على الـPi ثم ادخل المجلد:

```bash
unzip AMR_Vision_Starter.zip
cd AMR_Vision_Starter
python3 vision.py --help
```

## 2. أول اختبار للكاميرا: نفّذه قبل أي Calibration

لو الـPi موصل بشاشة وواجهة Desktop:

```bash
python3 vision.py capture --source /dev/video0 --seconds 15 --every 2 --record
```

لو تستخدم SSH أو Ubuntu Server بدون Desktop:

```bash
python3 vision.py capture --source /dev/video0 --seconds 15 --every 2 --record --headless
```

الأداة تطلب 640x480 عند 15 FPS كنقطة بداية. هذه قيم مقترحة وليست متطلبات المادة، والكاميرا قد تتفاوض على غيرها. استخدم Resolution/FPS تدعمها كاميرتك وعدّل `--width` و`--height` و`--fps` عند الحاجة. الأداة تحفظ المقاس الفعلي في summary.json.

مع نافذة العرض: S تحفظ صورة وQ تنهي التشغيل. الأداة تحفظ في runs/capture/<وقت الجلسة>/:

- images/: الصور الأصلية، بدون رسومات فوقها.
- capture.avi: فيديو MJPG إذا استخدمت --record.
- frames.jsonl: أوقات استلام كل Frame على الكمبيوتر.
- summary.json: عدد الصور والإطارات، المقاس الفعلي ومعدل القراءة المحسوب.

التوقيت هو Host Receipt Time، وليس Sensor Exposure Time. الـAVI يستخدم FPS اسميًا ثابتًا، لذلك قد تختلف مدة تشغيله عن الزمن الفعلي لو الأداء بطيء؛ المرجع الزمني هو frames.jsonl. رقم processing_ms لاحقًا يقيس عملية الكشف فقط، وليس التأخير من الكاميرا حتى النتيجة. لا ننشر أي ادعاء بوجود Camera Latency مقاس من هذا الرقم.

لا تفتح نفس الكاميرا في أكثر من برنامج. توقف الأداة عند فشل قراءة Live Camera برسالة وخروج غير ناجح. لا يوجد ROS publisher أو safe-stop داخل هذه الحزمة.

**قبول أول جلسة:** الصور والفيديو قابلان للفتح، المقاس الفعلي معروف، لا يوجد فصل/تجمد أثناء الاختبار، وsummary.json محفوظ. دوّن موديل الكاميرا وإصدار Ubuntu والأداء المقاس.

## 3. Michael: Intrinsic Camera Calibration

ولّد لوحة A4:

```bash
python3 vision.py board
```

ستجد calibration/chessboard_A4.svg. اطبع A4 بنسبة 100% / Actual Size، بدون Fit to Page. اللوحة 10x7 مربعات، أي **9x6 Inner Corners**. القياس الاسمي للمربع 20 mm؛ قِس المربع بالمسطرة بعد الطباعة واستخدم القياس الفعلي. ثبّت الورقة على سطح مسطح. لا تستخدم الشاشة بدل اللوحة المطبوعة لادعاء معايرة فعلية موثوقة.

صوّر اللوحة في 20-30 وضعية حادة وواضحة: الوسط والأطراف، أحجام مختلفة، وميل حول أكثر من محور. ثبات الصور كلها في نفس الموضع لا يعطي Calibration جيدة. اترك الكاميرا ثابتة وحرّك اللوحة، ثم انتظر استقرارها قبل حفظ الصورة. لا تحتاج العربية أو طريقًا لهذه المرحلة.

```bash
python3 vision.py capture --source /dev/video0 --seconds 180 --out runs/calibration
```

في Desktop احفظ كل وضعية بـS، وأنهِ بـQ. عبر SSH استخدم `--headless --every 3` واحذف يدويًا الصور المهزوزة والمتكررة قبل الحساب. أبقِ إعدادات الكاميرا والمقاس ثابتة؛ افحص الـFocus والـZoom المتاحين بكاميرتك ولا تغيّرهما بعد المعايرة. مثال حساب النتيجة، مع استبدال SESSION باسم الجلسة الحقيقي:

```bash
python3 vision.py calibrate --images runs/calibration/SESSION/images --cols 9 --rows 6 --square-mm 20
```

استبدل 20 بالقياس الحقيقي لمربع الطباعة. الأداة ترفض أقل من 12 صورة قابلة للاستخدام وترفض خلط المقاسات. الرقم 12 حد اختياري في أداتنا وليس قاعدة بالمقرر.

الناتج calibration/camera.json يتضمن K وDistortion وRMS Reprojection Error والخطأ لكل صورة وCalibration ID. يظل quality_status=REQUIRES_REVIEW؛ عدد الصور أو RMS منخفض وحده لا يثبت الجودة. راجع الصور المستقلة، الخطوط المصححة، وتغطية أوضاع اللوحة. لا تحذف صورًا لمجرد تحسين الرقم دون فحص سبب الخطأ.

تغيير مكان تثبيت الكاميرا يغيّر Camera-to-Base Transform وGround Mapping. المعايرة الداخلية يمكن إعادة استخدامها فقط عند بقاء الكاميرا والعدسة/الـFocus والـZoom ووضع التصوير متوافقين. الأداة تتعمد رفض اختلاف المقاس بدل افتراض Scale صحيح.

## 4. Bola: Lane Detection قبل توفر المسار

ابدأ بالحالات الاصطناعية، ولا تحتاج كاميرا أصلًا:

```bash
python3 vision.py demo
python3 vision.py lanes --source runs/synthetic/lane_left.png --headless
```

في runs/synthetic تجد أمثلة وصور Overlay/Mask ونتائج JSON: منتصف الـLane، Lane يسار/يمين، ميل، خط واحد، لا خطوط، وثلاثة خطوط. الصور اصطناعية لا تثبت الأداء على الأرض الحقيقية ولا تمثل بيئة Gazebo.

بعد توفر مساحة صغيرة: ضع شريطين أسود على سطح فاتح، بينهما 40 cm وفق تعريف العرض المتفق عليه مع الفريق. لا تحتاج 10 m للبداية. سجّل عرض الشريط، ارتفاع الكاميرا وميلها، وثبتها على حامل مؤقت. جرّب إزاحات جانبية معلومة مع الحفاظ على الارتفاع والميل. المسار الكامل واختبارات العربية مرحلة لاحقة.

اختبار Live:

```bash
python3 vision.py lanes --source /dev/video0 --seconds 30 --headless
```

بعد مراجعة الـCalibration:

```bash
python3 vision.py lanes --source /dev/video0 --calibration calibration/camera.json --seconds 30 --headless
```

يمكن تمرير فيديو محفوظ بدل الجهاز. احذف --headless عند توفر Desktop لعرض Overlay مباشرة. النواتج داخل runs/lanes/<وقت الجلسة>/: lane.jsonl وlatest_overlay.png وlatest_mask.png.

خوارزمية البداية: Grayscale ثم Gaussian Blur ثم حد للون الداكن داخل ROI سفلي؛ تجمع مواضع الشريط عبر صفوف متعددة وتلائم حدودًا مستقيمة. حد السواد الافتراضي 75؛ يمكن ضبطه بـ`--threshold 90` حسب صوركم. هذا ضبط تجريبي، وليس Model Training.

### تحديد منطقة الفحص حسب وضع الكاميرا

أُضيف إعدادان: `--roi-top` و`--roi-bottom` كنسب من ارتفاع الصورة من الأعلى إلى الأسفل. الافتراضي 0.55 إلى 0.92. يظهر إطار سماوي يحدد منطقة الفحص على الـOverlay. تحتاج المنطقة ارتفاعًا لا يقل عن 32 Pixel. يظهر في JSON عدد الصفوف ذات الدليل الكافي `boundary_rows` من أصل `sampled_rows`.

في اللقطة الحقيقية التي أرسلها Michael يوم 13 ديسمبر، الشريطان ظاهران تقريبًا في منتصف الصورة ثم يخرجان من الجانبين، بينما المنطقة الافتراضية تفحص أسفل ذلك. قيمة Threshold=75 التقطت الشريط بالفعل؛ السبب لم يكن نقص المعايرة أو عدم سواد الشريط. الاختبار على اللقطة نفسها وجد 0/16 صفوفًا مقبولة بالإعداد الافتراضي و16/16 عند استخدام المنطقة التالية:

```bash
python3 vision.py lanes --source /dev/video0 --seconds 30 --roi-top 0.38 --roi-bottom 0.53
```

عبر SSH أو لعزل مشاكل واجهة العرض أضف `--headless`. القيم 0.38 و0.53 تخص موضع الكاميرا في هذه اللقطة فقط؛ راجع الـOverlay بعد تحريك الحامل. لا يتغير قبول المشهد إلى valid=true إلا إذا استوفت الحدود شروط العدد والهندسة نفسها. لا تتغير عتبة السواد أو متطلبات الحدين في هذا التعديل.

تغيير ROI يغيّر صف قياس الإزاحة. لا تقارن Pixel Errors من منطقتين مختلفتين كأنهما عند نفس Lookahead الأرضي، ولا تستخدم هذا الضبط كبديل لـGround Mapping أو تحقق التحكم. الصور الحقيقية المستخدمة في المراجعة غير مضمنة في ZIP.

**حدود مقصودة:** تحتاج حدودًا مستقيمة ظاهرة على سطح فاتح. لا تستنتج موضع Lane من خط واحد. ترفض الحالات الغامضة المكتشفة عند وجود أكثر من حدين، ولا تنفّذ Target Lane Selection أو Lane Switching. الظلال والتفاصيل السوداء قد تربكها؛ valid=true ليس ضمانًا لصحة المشهد، وconfidence قيمة Heuristic وليست احتمالًا معايرًا. أضف حالات فشل حقيقية للـDataset وطوّرها قبل ربطها بالتحكم.

## 5. معاني الخرج قبل Ground Mapping

| الحقل | المعنى |
|---|---|
| lateral_error_px | مركز الصورة ناقص مركز Lane عند صف القياس؛ موجب إذا كان مركز Lane إلى يسار الصورة |
| heading_image_rad | ميل مركز Lane داخل الصورة؛ موجب إذا مال اتجاهه إلى يسار الصورة عند النظر للأمام؛ ليس Heading أرضيًا |
| lateral_error_m | null دائمًا في هذه الحزمة |
| heading_error_rad | null دائمًا في هذه الحزمة |
| metric_valid | false دائمًا حتى تنفيذ Ground Mapping ومعايرة المحاور |
| valid | توافر شروط الخوارزمية المبدئية لهذا الإطار |
| confidence | درجة تجريبية مبنية على تغطية الصفوف وخطأ الملاءمة |
| host_received_unix_ns | وقت استلام الإطار على الـPi، وليس وقت تعريض الكاميرا |
| processing_ms | زمن حساب Lane Detection لهذا الإطار فقط |

مركز الصورة مرجع تشخيصي في هذه المرحلة، وليس دليلًا أنه يطابق محور العربية. لا تمرر الأرقام الحالية كأمتار أو Heading حقيقي إلى Makarios. الاتفاق النهائي المطلوب يشمل Frame وSign وLookahead وTimestamp وTimeout. يتم لاحقًا تنفيذ Transform من صورة مصححة إلى أرض مستوية بقياسات معروفة، ثم Camera-to-Base Alignment، ثم التحقق ضد إزاحات وزوايا فعلية. لا يُفترض عدد ثابت من Pixels لكل متر عبر الصورة المنظورية.

## 6. اختبار البرنامج وتسليم أول مرحلة

```bash
python3 -B -m unittest -v test_vision
```

الاختبارات تشمل إشارات الإزاحة، اتجاه الميل الصوري، فقد/التباس الحدود، منطقة داكنة كبيرة، رفض Calibration بمقاس مختلف، رفض Dataset ناقص، واسترجاع Intrinsics من صور Chessboard اصطناعية ذات كاميرا معلومة. الاختبارات لا تقيس أداء كاميرتك أو الـPi.

تسليم Michael: صور Calibration الأصلية، الإعدادات، camera.json بعد مراجعتها، صور قبل/بعد Undistortion، وسجل الأداء. تسليم Bola: أمثلة Mask/Overlay، Dataset وحالات فشل، وتعديلات موثقة على الخوارزمية. تسليم مشترك: تشغيل مكرر على نفس الصور مع تفسير valid/confidence. لا تكتبوا أن Ground Mapping أو ROS أو Task 1/2 مكتمل بهذه الحزمة.

الترتيب: Camera Bring-up → Intrinsic Calibration + Segmentation → Mock-track Tests → Ground Mapping → Robustness → ROS Integration → Physical Tasks.

## المصادر الرسمية

- OpenCV Camera Calibration: https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html
- OpenCV VideoCapture: https://docs.opencv.org/4.x/d8/dfe/classcv_1_1VideoCapture.html
- Raspberry Pi USB webcams / V4L2: https://www.raspberrypi.com/documentation/accessories/camera-software.html
