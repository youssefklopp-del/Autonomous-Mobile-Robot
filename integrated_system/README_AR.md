> Baseline Workbench reference. For the integrated version, use `INTEGRATION_AND_DELIVERY_GUIDE_EN.md`, `docs/ROS_INTERFACE_INTEGRATED.md` and `validation/VALIDATION_REPORT.md`.

# شغل Michael وBola قبل جاهزية العربية

ابدأ بهذا الملف. تفاصيل ما تم اختباره وما لم يتم اختباره موجودة في VALIDATION.md. النسخة الجديدة في Workbench منفصلة عن Starter؛ لا تنقل ملفات متفرقة فوق النسخة القديمة.

المكتوب هنا يجهز أدوات شغلكم واختباراتها. لا يعني أن القياسات والتجارب الواقعية تمت بالفعل: اختبار ROS على جهازك، جمع Dataset، معايرة العدسة وقياسات الأرض خطوات عملية ما زالت مطلوبة. يمكن عمل بعضها الآن على الحامل المؤقت، بينما القياسات المرتبطة بالعربية تحتاج تثبيتها النهائي.

هذه حزمة Workbench مستقلة، مبنية على Ubuntu 24.04 وROS 2 Jazzy. الكاميرا والـPi والمسار الكروكي يكفون لتطوير واختبار جزء كبير من الـVision. لا ندّعي أن ضبط التجربة المؤقتة هو معايرة العربية أو إثبات نجاح Task 1/2.

## ما تغير عن Starter؟

- كشف عدة حدود عبر تتبع صفوف الصورة وملاءمة Robust، مع Morphological Cleaning.
- Threshold يدوي أو Otsu، وROI بملف إعداد مستقل لكل وضع كاميرا.
- اختيار Single Lane أو طلب Left/Right عند ظهور ثلاثة حدود، مع رفض الغموض.
- تصفير صلاحية الخرج عند فقد الخطوط أو تقادم الصورة؛ لا تُعاد آخر إزاحة صحيحة كأنها حديثة.
- EMA للإزاحة والميل الصوري على الإطارات الصالحة فقط، وتُصفّر عند الفقد أو تغيير الهدف.
- أدوات نقاط وGround Mapping وقياس أمتار وHeading أرضي مع منطقة تحقق وLookahead ثابت.
- كشف اختلاف Resolution وMount ID وPixel Space وIntrinsics ID عند استخدام التحويل.
- Dataset Evaluation وملفات نتائج وتوقيت، وحزم ROS برسالة مخصصة وWatchdog.
- تظل أوامر Starter القديمة في vision.py متاحة للتسجيل والـIntrinsic Calibration. أوامر Workbench الجديدة في workbench.py.

## حالة ما نعرفه عن أجهزتكم

المستخدم أكد عمل Pi 4 وكاميرا USB على Ubuntu، وحدد Ubuntu 24.04 وROS 2 Jazzy. نجح Cheese بعد إيقاف برنامج كاميرا قديم تابع لـarticubot_one. ونجح تسجيل Starter: 177 إطارًا و13 صورة عند 640x480 في نحو 30 ثانية؛ معدل دورة القراءة والحفظ نحو 5.87 FPS. هذه ليست نتيجة Benchmark للحزمة الجديدة ولا زمن تأخير كاملًا للكاميرا.

لقطة المسار الكروكي تُظهر الشريطين في منتصف الصورة؛ لذلك bench.json يستخدم ROI 0.38-0.53 كتجهيز مؤقت للتجربة نفسها. نقل الكاميرا يوجب مراجعة ROI والتحويل، ولا يوجب إعادة كتابة الخوارزمية. مبدئيًا لا توجد معايرة أمتار مفعلة.

## ابدأ بدون ROS

على الـPi، اقفل Cheese وأي كاميرا Node أخرى قبل فتح الكاميرا من Workbench. لا تشغّل Starter وWorkbench وusb_cam على نفس الكاميرا في نفس الوقت.

```bash
cd ~/Downloads/AMR_Vision_Workbench
python3 workbench.py doctor
python3 -B -m unittest -v test_workbench test_vision
python3 workbench.py demo
xdg-open runs/workbench_demo
```

نجاح الاختبارات يعني نجاح الحالات المحددة فقط. الصور التجريبية والقياسات المولدة اصطناعية بالكامل. لا تُضمّن صور المنزل الحقيقية في الحزمة.

تجربة المسار الكروكي بالإعدادات المؤقتة:

```bash
python3 workbench.py run --config ros2_ws/src/amr_vision/config/bench.json --source /dev/video0 --seconds 30 --save-samples
```

الوضع الافتراضي بلا نافذة لتجنب مشاكل Qt وPipeWire السابقة. أضف --display فقط لو أردت عرضًا مباشرًا على Desktop. النواتج في runs/workbench/<جلسة>/:

- estimates.jsonl: نتيجة كل إطار.
- effective_config.json: الإعداد الفعلي المستخدم؛ احتفظ به مع النتيجة.
- summary.json: أعداد الإطارات، نسبة Valid، متوسط وP95/P99 زمن المعالجة، ومعدل الدورة.
- latest_overlay.png وlatest_mask.png، ومجلد samples عند تفعيل --save-samples يحفظ Raw/Mask/Overlay كل ثانية تقريبًا.

التوقيت المستقل من USB هو Host Receipt وليس Exposure Timestamp. processing_ms يستبعد القراءة وكتابة الملفات والعرض؛ loop_fps يتضمنها. لا تسمّه Camera Latency. قياس الحمل CPU والـSensor-to-Output Delay يحتاج مراقبة إضافية على الجهاز الحقيقي.

## خطة إنجاز بولا الآن

1. اجمع صورًا وفيديوهات من المسار الكروكي الحالي، مع حفظ إعدادات كل وضع كاميرا.
2. اختبر الإزاحة يمين/يسار، الميل، إضاءة قوية وضعيفة، انعكاس الورقة، ظل، انقطاع شريط، خط واحد، وفقد المسار. لا تختبر صورة واحدة فقط.
3. راجع Mask وOverlay، ثم اضبط Threshold أو اختبر Otsu في ملف إعداد منفصل. الخوارزمية لا تفهم معنى الطريق؛ تفاصيل سوداء أخرى قد تسبب False Positive.
4. علّم الصور يدويًا بملف CSV وسجّل Expected Valid/Invalid وأخطاء الإزاحة المتاحة.
5. اقبل Invalid عند غياب الأدلة. Single-line fallback غير منفّذ عمدًا؛ لا نفترض Lane Width دون تحويل موثوق.

مثال تجربة Otsu؛ ليس ضمانًا لتحسن كل مشهد:

```bash
python3 workbench.py run --config ros2_ws/src/amr_vision/config/bench.json --threshold-mode otsu --source /dev/video0 --seconds 30 --save-samples
```

## خطة إنجاز Michael الآن

1. أدوات Intrinsic Calibration موجودة: vision.py board ثم capture ثم calibrate. يمكن جمع صور اللوحة عند توفرها؛ تركيب الكاميرا على العربية غير مطلوب لحساب K/Distortion. تأجيل اللوحة حاليًا لا يمنع Segmentation أو تجهيز الأدوات، لكنه يترك المعايرة الفعلية غير مكتملة.
2. وثّق Camera Model، Resolution، Focus/Zoom، وارتفاع/ميل الحامل المؤقت. Intrinsics تعتمد على الكاميرا ووضعها البصري؛ Ground Mapping وExtrinsics تعتمد على التثبيت.
3. جهّز Ground Mapping على الكروكي بقياسات حقيقية مستقلة، أو اترك metric_valid=false إلى أن تتوفر القياسات. لا تدخل أرقامًا افتراضية وتسمّيها Calibration.
4. شغّل اختبارات الفشل والتقييم، ثم Build وتشغيل ROS على Jazzy. الحزمة لا تتحكم في موتورات.

## Ground Mapping على الكروكي، بدون انتظار العربية

راجع GROUND_MAPPING_AR.md. الكود يحول نقاط صورة سطح مستوٍ إلى X للأمام وY لليسار بالأمتار. مصدر الإحداثيات قياسات مسطرة أو شبكة مقاسة، وليس مجرد عدد Pixels. الإطار في هذه المرحلة bench_ground وcontrol_ready=false.

الملف النموذج فيه null عمدًا حتى لا يُستخدم كمعايرة فعلية. بعد قياس النقاط:

```bash
python3 workbench.py pick --image PATH_TO_RAW_IMAGE.png --out calibration/bench_points.json
python3 workbench.py ground --points calibration/bench_points.json --out calibration/bench_ground.json
```

ثم عدّل ground_file في نسخة إعداداتك ليشير إلى الملف الصحيح. المسارات النسبية تُفسّر نسبةً لمكان ملف الإعداد، وليس لمجلد الـTerminal. مثلًا لو إعدادك calibration/bench_measured.json وبجواره bench_ground.json، تكون ground_file = "bench_ground.json". احتفظ بـmount_id نفسه بين ملف الإعداد والتحويل.

## تقييم Dataset

استخدم datasets/labels_TEMPLATE.csv كهيكل. Expected Valid يُكتب 1 أو 0. لا تكتب أخطاء بالأمتار دون قياسات حقيقية وGround Mapping صالح. Pixel Error مرجعه منتصف الصورة عند صف قياس معلن؛ لا يساوي تلقائيًا محور العربية.

```bash
python3 workbench.py evaluate --config ros2_ws/src/amr_vision/config/bench.json --labels datasets/my_labels.csv --out results/my_evaluation
```

النتيجة تتضمن True/False Valid، Missing Valid، وRMSE/MAE لكل نوع قياس متوفر. راجع عدد العينات لكل مقياس؛ عدم توفر قياس ليس خطأ صفرًا. أعد التقييم على صور لم تستخدمها لضبط الإعدادات. لا تستنتج تعميم الأداء من النجاح الاصطناعي.

## ROS 2 Jazzy

بعد توفر الاعتماديات، يوجد فحص يجمع الاختبارات والديمو وBuild واختبار نقل رسائل ROS باستخدام صور اصطناعية، من غير فتح الكاميرا:

```bash
cd ~/Downloads/AMR_Vision_Workbench
bash tools/check_on_pi.sh --ros-build
```

الفحص يستخدم Topics منفصلة تحت /amr_vision_smoke. نجاحه على الـPi يؤكد الاختبار المحدد فقط، ويظل اختبار USB Camera الحقيقي مطلوبًا. `bash tools/check_on_pi.sh` من غير الخيار يعمل فحوص Python فقط. سكربت ROS مرفق للتشغيل على جهازك ولم يتم تشغيله هنا.

الكود مكتوب لـJazzy، لكن لم يمكن Build أو تشغيل Middleware داخل بيئة المراجعة على Windows؛ محاولة الوصول لـWSL كانت مرفوضة. فحوص Parsing/schema ليست بديلًا عن تجربة ROS على الـPi.

حزم ROS هي amr_vision_msgs وamr_vision. إذا كانت الاعتماديات ناقصة، ثبّتها على Ubuntu فقط:

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-opencv python3-numpy ros-jazzy-cv-bridge ros-jazzy-usb-cam ros-jazzy-rosidl-default-generators
```

Build داخل مساحة العمل الجديدة؛ لا تنسخها فوق dev_ws القديم:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/Downloads/AMR_Vision_Workbench/ros2_ws
colcon build --symlink-install --packages-select amr_vision_msgs amr_vision
source install/setup.bash
ros2 interface show amr_vision_msgs/msg/LaneEstimate
```

لو عندكم Camera Driver ينشر Image بالفعل:

```bash
ros2 launch amr_vision vision.launch.py image_topic:=/camera/image_raw
```

لو عايز الحزمة تشغّل usb_cam أيضًا:

```bash
ros2 launch amr_vision vision.launch.py with_camera:=true
```

تأكد من `v4l2-ctl -d /dev/video0 --list-formats-ext`. قيمة pixel_format الافتراضية mjpeg2rgb مقترحة، وقد تحتاج تغييرًا حسب كاميرتك؛ مثلًا `pixel_format:=yuyv` إذا كان هذا Format مدعومًا. لا نضمن Camera Driver Format لم نختبره على جهازك. إغلاق Cheese والـCamera Node القديم لازم قبل تشغيل Driver جديد.

من Terminal آخر، بعد Source لـJazzy وinstall/setup.bash:

```bash
ros2 topic echo /vision/lane
ros2 topic hz /vision/lane
```

جرّب فصل مصدر الصور للتحقق من image_timeout؛ لا تفترض Timeout شغّالًا قبل هذه التجربة. افحص أيضًا Replay لصور بطابع زمني قديم، وإشارات الإزاحة، وCPU/المعدل على الـPi. Raw inputs لا تكون ROS Image إلا بوجود Driver.

لاختيار Lane عندما توجد ثلاثة حدود واضحة:

```bash
ros2 topic pub --once /vision/target_lane std_msgs/msg/String "{data: right}"
ros2 topic pub --once /vision/target_lane std_msgs/msg/String "{data: left}"
```

single تعني أن الصورة تحتوي Lane واحدة بحدين. left/right تختاران الزوج الأيسر/الأيمن من ثلاثة حدود مرتبة في الصورة. لو لم تظهر الحدود الثلاثة المطلوبة، الخرج target_lane_not_observable. هذا ليس Planner ولا تعقبًا كاملًا لتبديل Lane مع حجب العلامات؛ Makarios يملك الـFSM/Trajectory، والـVision يبلّغ حدود الرؤية والغموض.

لـGazebo، استخدم صورة المحاكي مع Camera Frame/Calibration خاصين بالمحاكاة و`use_sim_time:=true`. لا تستخدم Homography الحامل الحقيقي لصورة Gazebo. أثناء توقف الصور، الـWatchdog يستخدم زمن الجهاز؛ قد يعلن Timeout أثناء Pause للمحاكاة، ويجب أخذه في الاعتبار في الاختبار.

## ما سيبقى بعد جاهزية العربية والبيئة

راجع FINAL_INTEGRATION_AR.md: قياس التثبيت النهائي وإعادة Ground Mapping والتحقق من Camera-to-Base، تحديث Camera Model الفعلي إذا تغير، اختبار أثر الاهتزاز والإضاءة والسرعة والـLane Change، وتكامل الكنترول وتنفيذ المسار الكامل. نجاح الكروكي لا يثبت سلامة حركة العربية. لا تحتاجون انتظار الأجزاء الأخرى لكتابة واختبار الأدوات وواجهة البيانات الآن.
