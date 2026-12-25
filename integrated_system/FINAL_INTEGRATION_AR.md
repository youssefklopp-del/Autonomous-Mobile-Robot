> Baseline Workbench reference. For the integrated version, use `INTEGRATION_AND_DELIVERY_GUIDE_EN.md`, `docs/ROS_INTERFACE_INTEGRATED.md` and `validation/VALIDATION_REPORT.md`.

# ما يبقى بعد تجهيز بقية العربية

| الجزء | ننجزه الآن | ما يحتاج العربية/المسار النهائي |
|---|---|---|
| Acquisition | التسجيل، الملفات، Resolution، اختبارات Pi 4 | تحمل الباور والـUSB مع تشغيل الموتورات، وتأثير الاهتزاز |
| Segmentation | Dataset كروكي، Mask/ROI، تطوير الخوارزمية واختبارات الفشل | إضاءة وأرضية وشريط البيئة النهائية وسرعات التشغيل |
| Intrinsics | كتابة الأدوات وجمع الصور بنفس الكاميرا عند توفر Pattern | إعادة التحقق إذا تغيرت الكاميرا/Focus/Mode؛ ليس كل نقل يتطلب K جديدة |
| Ground Mapping | الأدوات وقياسات Bench Frame والاختبارات | Homography وإحداثيات Base Frame بعد قياس التثبيت النهائي |
| Extrinsics/TF | الاتفاق على الأسماء والاتجاهات وتجهيز ملف المواصفات | القياس الفعلي للارتفاع والميل وCamera-to-Base Transform |
| ROS | الكود والعقود وBuild وتجربة Topics على الـPi الآن | تكامل Gazebo/الروبوت وباقي Nodes والتحكم |
| Robustness | ضوء/ظل/لمعان/حجب/قطع شريط/غموض على الكروكي | اختبارات أثناء الحركة وعبور الفاصل وSwept Footprint مع التخطيط |
| Performance | Loop FPS/Processing timings/CPU على Pi 4 | اختبار المعالج النهائي وبقية الأحمال والـLatency أثناء التشغيل |
| التسليم | كود، Configs، Dataset labels، Tests، توثيق ونتائج فعلية | نتائج Task 1 وTask 2 الكاملة، الفيديو والـRun metrics |

## قبل تسليم الواجهة إلى الكنترول

راجعوا مع Makarios: Frame ووحدة كل خطأ، إشارات اليمين/اليسار، Lookahead واحدة، توقيت الصور وTimeout، target_lane وتفسير حالات الرؤية الجزئية، وسياسة الكنترول عند Invalid. لا يكتفي المستقبل بوجود Topic؛ يجب أن يفهم معاني الحقول.

## خطوات النقل بعد تثبيت الكاميرا

1. سجّل إصدار الكاميرا والـResolution/Focus/Zoom والارتفاع والميل والـCamera-to-Base Transform المقاس.
2. أنشئ Mount ID وConfig جديدين بدل الكتابة فوق إعداد الكروكي.
3. راجع Intrinsics compatibility، ثم ابنِ Ground Mapping بالنسبة لمرجع العربية المتفق عليه.
4. تحقق من إزاحات وزوايا معلومة ومن Lookahead وعرض Lane الفعليين.
5. اختبر انتقال الرؤية بين حدود المسارين بالتعاون مع Planner؛ اختفاء الحدود لا يُحل بتفعيل valid بالقوة.
6. اختبر الطوابع الزمنية وTimeout وفصل الكاميرا، ثم التكامل أثناء الحركة تحت إشراف الفريق.
7. نفّذ المسار الكامل وسجّل Tracking Error وContacts وCompletion Time والتكرارات المطلوبة.

الـROI والتحويل الحاليان مؤقتان. تحسن النتيجة على صورة ثابتة دليل على صلاحية هذا الضبط لتلك الصورة، وليس إثباتًا لتعميمه.
