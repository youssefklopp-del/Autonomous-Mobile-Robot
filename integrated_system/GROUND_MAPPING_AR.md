# استخدام الأمتار على التجربة الكروكي

## ما الذي يُقاس؟

استخدم سطحًا مستويًا مثبتًا لا يتحرك، والكاميرا على حامل ثابت أثناء مجموعة القياسات. اختَر أصلًا واضحًا للأرض في الكروكي: X للأمام على امتداد المسار وY لليسار. قِس الإحداثيات بالأمتار بالنسبة لهذا الأصل. هذا الأصل Bench Reference، ولا يصبح base_link لمجرد تسميته كذلك.

1. علّم أربعة مواضع أو أكثر موزعة حول المنطقة التي ستقيس بداخلها، لا على خط مستقيم واحد. استخدام زوايا مستطيل مقاس مناسب، مع قياس أبعاده الفعلية، بداية عملية.
2. علّم نقطتين مستقلتين على الأقل داخل المنطقة لقياس الخطأ؛ لا تستخدمهما في حل التحويل نفسه.
3. التقط صورة واضحة بنفس Resolution/Focus/Zoom وإعدادات الكاميرا المستخدمة أثناء التشغيل.
4. افتح أداة pick، واضغط أولًا أربع نقاط الحل ثم نقاط التحقق. Left Click يضيف، Right Click يحذف الأخيرة، وQ ينهي الاختيار. اكتب إحداثيات X Y المقاسة لكل نقطة في الـTerminal. لو عندك أكثر من أربع نقاط حل، عدّل JSON يدويًا مع إبقاء مجموعتي الحل والتحقق منفصلتين.
5. شغّل ground لبناء Homography والتحقق من نقاط الاختبار. الحد الافتراضي 0.015 m اختيار هندسي مؤقت، وليس شرطًا من المادة. اختَر حدًا مناسبًا لهامش خطأ نظامكم بعد القياس؛ لا ترفعه فقط لتمرير نتيجة سيئة.
6. جرّب نقاطًا وصورًا مستقلة إضافية، ثم إزاحات وميلًا معلومين بالنسبة لمرجع الكروكي.

## مثال الأوامر

```bash
python3 workbench.py pick --image runs/capture/SESSION/images/frame_000001.png --out calibration/bench_points.json
python3 workbench.py ground --points calibration/bench_points.json --out calibration/bench_ground.json
```

الأسماء SESSION/frame هنا أمثلة؛ استخدم الصورة الفعلية من التسجيل. البنية النموذجية في ros2_ws/src/amr_vision/config/ground_points_TEMPLATE.json تحتوي null لمنع استخدامها مباشرة.

أداة pick لا تقيس العالم بنفسها. هي تسجل ضغطاتك وقيم المسطرة التي تدخلها. بدون قياس الأرض، يكون لديك Pixel Coordinates فقط. يُرفض الملف إذا كانت نقاط التحقق مكررة من نقاط الحل، أو Geometry منحلة، أو أخطاء الاختبار أعلى من الحد.

## Raw أم Undistorted؟

بعد حساب Intrinsics ومراجعتها، جهّز صورة مصححة بنفس K ومن غير Crop:

```bash
python3 workbench.py undistort --image PATH_TO_RAW_IMAGE.png --intrinsics calibration/camera.json --out calibration/ground_undistorted.png
```

الأمر يكتب بجوار الصورة ملف JSON فيه intrinsics_id. اختار النقاط من الصورة المصححة، واستخدم نفس المعرّف:

```bash
python3 workbench.py pick --image calibration/ground_undistorted.png --pixel-space undistorted --intrinsics-id ACTUAL_ID_FROM_JSON --out calibration/bench_points.json
```

استبدل ACTUAL_ID_FROM_JSON بالقيمة الفعلية. شغّل ground بعد ذلك، واضبط intrinsics_file وground_file معًا في إعداد التشغيل. صور samples التي تنتهي بـraw هي قبل تصحيح العدسة، بينما Overlay/Mask بعد التصحيح عند تفعيل Intrinsics.

- لو نقاطك من صورة خام: pixel_space=raw، واترك intrinsics_file فارغًا في إعداد تشغيل القياس. قياسات الكروكي في هذه الحالة Approximate Planar Mapping، وقد تتأثر بتشوه العدسة، حتى لو تحقق عدد قليل من النقاط.
- لو عندك Intrinsic Calibration مُراجعة، استخدم نقاط صورة مصححة بنفس K والـDistortion والـResolution. اكتب pixel_space=undistorted وintrinsics_id مطابقًا لـcalibration_id في ملف الكاميرا، ثم فعّل intrinsics_file في إعداد التشغيل.
- لا تطبق Raw Homography على صورة صححتها فيما بعد؛ الحزمة ترفض اختلاف Pixel Space/Calibration ID.
- دقة اختبار نقاط قليلة داخل منطقة صغيرة لا تثبت دقة كامل المشهد. الأداة تمنع قياس الحدود خارج Convex Hull للنقاط المقاسة، وتمنع Lookahead خارج الجزء المرصود.

## الإزاحة والـHeading

تُحوَّل نقاط الحدين إلى أرض الكروكي، وتُلاءم Y(X). نحسب الحدين عند X واحدة تساوي lookahead_m، ثم المتوسط. e_y موجب عندما يكون مركز المسار إلى يسار مرجع الأصل. e_psi موجب عندما يتجه مركز المسار لليسار مع زيادة X. عرض Lane المحسوب يجب أن يتفق مع lane_width_m ضمن width_tolerance_m. لا نفترض Pixels-per-meter ثابتًا في الصورة المنظورية.

اختر Lookahead داخل الجزء المرصود فعلًا؛ قيمة 0.4 m الافتراضية اختيار مبدئي، وقد لا تناسب الحامل الحالي. الرجوع إلى lookahead_not_observed يعني تعديل موضع الرؤية أو اختيار قياس موثّق داخل المجال، وليس إخفاء التحذير.

تغيير الكاميرا أو وضع التصوير أو الحامل أو ميله يستلزم مراجعة التحويل. غيّر mount_id عندما تغير التثبيت، وأعد قياس النقاط؛ اختلاف ID يمنع استخدام تحويل قديم بالخطأ. الحزمة لا تستطيع اكتشاف حركة الكاميرا ميكانيكيًا وحدها.

## عند العربية النهائية

يجب أن تكون إحداثيات الأرض بالنسبة لمرجع العربية المتفق عليه، وأن يُقاس Camera-to-Base Transform وتتراجع العلامات والإشارات مع الكنترول. أبقِ scope=bench وcontrol_ready=false الآن. Flags mount_verified/on_robot_validated إقرارات تحقق بشرية وليست اختبارًا آليًا أو شهادة. لا تغيّرها لمجرد أن الكود أعطى Valid.
