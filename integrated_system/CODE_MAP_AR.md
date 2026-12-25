# خريطة الكود — AMR_Integrated_System

**دي نسخة من الكود اللي على الـ Pi** يوم 24/12/2026، بعد تشغيلات الـ 0.9 اللي نجحت. الأرقام اللي بعد `:` هي **رقم السطر** في الملف.

**ماتنزّلش في النسخة دي:**
- تسجيلات التشغيلات (`runs/`).
- ملفات الـ build (`build/`، `install/`، `log/`).
- النسخ الاحتياطية (`*.before_*`).
- الصور (`*.jpg`)، والـ firmware القديم (`*.bin`).

## 1) الفولدرات

| الفولدر | فيه إيه |
|---|---|
| `ros2_ws/src/amr_system/amr_system/` | **الـ ROS nodes بتاعة العربية:** الكنترول، والدرايفر، والـ odometry، والكاميرا |
| `ros2_ws/src/amr_vision/amr_vision/` | **الـ lane detection:** الصورة ← الحارة بالمتر |
| `ros2_ws/src/amr_robot_msgs`، `amr_vision_msgs` | تعريف الرسايل (`RobotState`، `LaneEstimate`) |
| `ros2_ws/src/amr_system/launch/system.launch.py` | بيشغّل الـ 4 nodes مع بعض |
| `integration/` | **الإعدادات:** `system.hardware.task1/2.json` و`vision.hardware.task1/2.json` |
| `integration/calibration/ground.json` | **الـ homography:** تحويل البيكسل لمتر على الأرض |
| `integration/final_cal/` | **كل إعدادات السرعة المحفوظة:** `v045`، `v068`، `v090_ok`، `v090_fast` |
| `tests/` | التستات الـ 26 |
| `esp32/amr_esp_driver.ino` | **كود الـ ESP32** |

## 2) أهم الأكواد

### أ) الـ Lane detection: `ros2_ws/src/amr_vision/amr_vision/core.py`

| الكود | السطر | بيعمل إيه |
|---|---|---|
| `segment()` | [core.py:90](ros2_ws/src/amr_vision/amr_vision/core.py:90) | بيقص الـ ROI من الصورة ويطلّع الشريط الغامق |
| فلتر **blackhat** | [core.py:98](ros2_ws/src/amr_vision/amr_vision/core.py:98) | `MORPH_BLACKHAT`: بيطلّع الحاجات الرفيعة الغامقة بس، زي الشريط، وبيتجاهل انعكاسات البلاط |
| تنضيف الـ mask | [core.py:107](ros2_ws/src/amr_vision/amr_vision/core.py:107) | `CLOSE` بيقفل الفراغات الصغيرة في الشريط، و`OPEN` بيشيل النقط الصغيرة |
| `robust_fit()` | [core.py:75](ros2_ws/src/amr_vision/amr_vision/core.py:75) | بيرسم خط على نقط كل شريط، وبيرفض النقط الشاذة |
| `pick_pair()` | [core.py:178](ros2_ws/src/amr_vision/amr_vision/core.py:178) | **بيختار الخطين:** الاتنين اللي بينهم 40 سم وأقرب لمكان الحارة المتوقع (hint) |
| `single_tape()` | [core.py:199](ros2_ws/src/amr_vision/amr_vision/core.py:199) | **لو خط واحد بس ظاهر:** نص الحارة = الخط ± 20 سم |
| `process()` | [core.py:226](ros2_ws/src/amr_vision/amr_vision/core.py:226) | **الـ pipeline كله:** الصورة ← segment ← اختيار الحارة ← الإزاحة والزاوية بالمتر |
| الـ tracked mode | [core.py:247](ros2_ws/src/amr_vision/amr_vision/core.py:247) | بيستخدم الـ hint اللي الكنترول بتبعته |

### ب) تحويل البيكسل لمتر: `ros2_ws/src/amr_vision/amr_vision/geometry.py`

| الكود | السطر | بيعمل إيه |
|---|---|---|
| `build_mapping()` | [geometry.py:41](ros2_ws/src/amr_vision/amr_vision/geometry.py:41) | بيحسب الـ **homography** من نقط في الصورة ونقط على الأرض، وبيقيس الخطأ |
| `GroundMapping.measure()` | [geometry.py:106](ros2_ws/src/amr_vision/amr_vision/geometry.py:106) | بيحوّل الخطين لمتر: إزاحة العربية عن نص الحارة، والزاوية، وعرض الحارة |
| `inside()` | [geometry.py:37](ros2_ws/src/amr_vision/amr_vision/geometry.py:37) | بيرفض أي نقطة برة المنطقة المعايرة على الأرض |

### ج) الكنترول: `ros2_ws/src/amr_system/amr_system/control.py`

**أهم ملف.** فيه الـ state machine وكل الحلول اللي عملناها، وكل حل عليه comment باسمه.

| الكود | السطر | بيعمل إيه |
|---|---|---|
| `class Config` | [control.py:20](ros2_ws/src/amr_system/amr_system/control.py:20) | كل الإعدادات (السرعة، اللفة، العوايق...) والقيم الافتراضية |
| `ignore_obstacles` | [control.py:74](ros2_ws/src/amr_system/amr_system/control.py:74) | Task 1 بيتجاهل الألتراسونيك |
| `steer_priority` | [control.py:76](ros2_ws/src/amr_system/amr_system/control.py:76) | **أولوية للتوجيه:** اللي خلّى 0.9 تمشي من غير ما تميل |
| `brake_first` | [control.py:79](ros2_ws/src/amr_system/amr_system/control.py:79) | **فرمل قبل اللفة** |
| `validate()` | [control.py:90](ros2_ws/src/amr_system/amr_system/control.py:90) | بيرفض الإعدادات الغلط قبل ما العربية تتحرك |
| `travel` + `obs_p` | [control.py:270](ros2_ws/src/amr_system/amr_system/control.py:270) | بيحسب **مكان العائق على الأرض** = المسافة اللي مشيتها + قراية الألتراسونيك |
| `obstacle_confirmed()` | [control.py:288](ros2_ws/src/amr_system/amr_system/control.py:288) | **بيرفض القرايات الوهمية:** العائق لازم يفضل في نفس المكان ±15 سم وهي ماشية 8 سم |
| `lane_ok()` | [control.py:299](ros2_ws/src/amr_system/amr_system/control.py:299) | بيتأكد إن الحارة اللي جاية من الكاميرا سليمة: عرضها، وعمرها، والـ confidence |
| `camera_anchor()` | [control.py:338](ros2_ws/src/amr_system/amr_system/control.py:338) | بيصحح خط الطريق في الـ odometry بالكاميرا شوية بشوية |
| `predicted_center()` | [control.py:351](ros2_ws/src/amr_system/amr_system/control.py:351) | الـ **hint**: مكان الحارة المتوقع، وده اللي بيتبعت للـ vision |
| `tick()` | [control.py:380](ros2_ws/src/amr_system/amr_system/control.py:380) | **قلب الكنترول:** بيشتغل كل 50 ms ويقرر v و w |
| وقفة الطوارئ | [control.py:406](ros2_ws/src/amr_system/amr_system/control.py:406) | لو حاجة بقت أقرب من 18 سم |
| `lane_end` (النهاية) | [control.py:442](ros2_ws/src/amr_system/amr_system/control.py:442) | الشريط خلص في الكاميرا، فالعربية تكمّل 0.81 م وتقف |
| الـ footprint check | [control.py:455](ros2_ws/src/amr_system/amr_system/control.py:455) | بيوقف العربية لو جسمها قرّب يعدّي الشريط الخارجي |
| `never_stop` | [control.py:485](ros2_ws/src/amr_system/amr_system/control.py:485) | لو الكاميرا فقدت الحارة، العربية بتكمّل على الـ odometry، من غير حد للمسافة |
| `beyond_finish` | [control.py:498](ros2_ws/src/amr_system/amr_system/control.py:498) | بيتجاهل أي حاجة بعد آخر التراك |
| **قرار اللفة** | [control.py:499](ros2_ws/src/amr_system/amr_system/control.py:499) | لو العائق اتأكد، تبدأ CHANGE |
| **CHANGE** | [control.py:517](ros2_ws/src/amr_system/amr_system/control.py:517) | اللفة نفسها: مسار **quintic** (منحنى أملس من الدرجة الخامسة) على 1.1 م |
| معادلة المسار | [control.py:526](ros2_ws/src/amr_system/amr_system/control.py:526) | `q = 10u³ − 15u⁴ + 6u⁵`: بيبدأ وبيخلص من غير زاوية، فمافيش تغيير مفاجئ في التوجيه |
| **FOLLOW** | [control.py:559](ros2_ws/src/amr_system/amr_system/control.py:559) | التوجيه في المستقيم: `w = ky·الإزاحة + kh·الزاوية − kr·الجايرو` |
| `steer_priority` (التنفيذ) | [control.py:574](ros2_ws/src/amr_system/amr_system/control.py:574) | بيقلل السرعة لقدام بالقدر اللي التصحيح محتاجه |
| التبطيء قبل النهاية | [control.py:577](ros2_ws/src/amr_system/amr_system/control.py:577) | `v = √(2·a·المسافة الباقية)` |
| الفرملة والتسارع | [control.py:578](ros2_ws/src/amr_system/amr_system/control.py:578) | العربية بتسرّع بـ `accel` وبتفرمل بـ `brake` |

### د) الـ Odometry: `ros2_ws/src/amr_system/amr_system/odometry.py`

| الكود | السطر | بيعمل إيه |
|---|---|---|
| `Geometry` | [odometry.py:8](ros2_ws/src/amr_system/amr_system/odometry.py:8) | قطر العجل، والمسافة بين العجلتين، والتيكات في اللفة |
| `Estimator.update()` | [odometry.py:35](ros2_ws/src/amr_system/amr_system/odometry.py:35) | **مكان العربية:** المسافة من الإنكودر، والاتجاه من الجايرو |
| **gyro spike rejection** | [odometry.py:57](ros2_ws/src/amr_system/amr_system/odometry.py:57) | لو الجايرو والإنكودر مختلفين أكتر من 1.5 rad/s، ياخد قراية الإنكودر |

### هـ) الـ ROS nodes: `ros2_ws/src/amr_system/amr_system/nodes.py`

| الكود | السطر | بيعمل إيه |
|---|---|---|
| `DriverNode` | [nodes.py:54](ros2_ws/src/amr_system/amr_system/nodes.py:54) | بيكلّم الـ ESP، وبينشر `/robot/state` و`/odom` و`/imu/data_raw` و`/sensors/front_range` |
| `ControlNode` | [nodes.py:217](ros2_ws/src/amr_system/amr_system/nodes.py:217) | بياخد `/vision/lane` و`/robot/state`، وبينشر `/control/cmd_vel` والـ hint |
| `on_state()` | [nodes.py:237](ros2_ws/src/amr_system/amr_system/nodes.py:237) | بيرفض أي قراية قديمة (أكبر من 0.25 ث) |

### و) الدرايفر: `ros2_ws/src/amr_system/amr_system/driver.py` و`protocol.py`

| الكود | السطر | بيعمل إيه |
|---|---|---|
| `Driver.ready()` | [driver.py:34](ros2_ws/src/amr_system/amr_system/driver.py:34) | **الموتورات مش بتشتغل غير لو:** الـ ESP بيرد، والـ IMU شغال، والألتراسونيك شغال، ومافيش fault |
| `Driver.tick()` | [driver.py:55](ros2_ws/src/amr_system/amr_system/driver.py:55) | بيبعت الأوامر للـ ESP ويقرا الرد |
| `protocol.py` | [protocol.py](ros2_ws/src/amr_system/amr_system/protocol.py) | شكل الرسايل بين الـ Pi والـ ESP، وعليها CRC32 |

### ز) الـ Vision node: `ros2_ws/src/amr_vision/amr_vision/ros_node.py`

| الكود | السطر | بيعمل إيه |
|---|---|---|
| الـ publishers | [ros_node.py:30](ros2_ws/src/amr_vision/amr_vision/ros_node.py:30) | بتنشر `/vision/lane`، و`/vision/overlay` (الصورة عليها الخطوط)، و`/vision/mask` |
| `on_hint()` | [ros_node.py:49](ros2_ws/src/amr_vision/amr_vision/ros_node.py:49) | بتاخد الـ hint من الكنترول، وبترفضه لو عمره أكبر من 0.6 ث |

### ح) الـ ESP32: `esp32/amr_esp_driver.ino`

| الكود | السطر | بيعمل إيه |
|---|---|---|
| الحدود | [amr_esp_driver.ino:39](esp32/amr_esp_driver.ino:39) | `MAX_V 1.0`، `MAX_W 2.0`، `MAX_WHEEL_CPS 3000` |
| الإنكودر | [amr_esp_driver.ino:78](esp32/amr_esp_driver.ino:78) | interrupts بتعدّ التيكات |
| الألتراسونيك | [amr_esp_driver.ino:359](esp32/amr_esp_driver.ino:359) | `usTick()`: ping كل 60 ms، وبياخد الوسيط (median) لآخر 3 قرايات |
| `setBody()` | [amr_esp_driver.ino:248](esp32/amr_esp_driver.ino:248) | بيحوّل v و w لسرعة كل عجلة |
| `tick()` (الـ PID) | [amr_esp_driver.ino:397](esp32/amr_esp_driver.ino:397) | PID لكل عجلة كل 20 ms |
| `crc32()` | [amr_esp_driver.ino:116](esp32/amr_esp_driver.ino:116) | بيتأكد إن الرسالة ماتلخبطتش في السكة |
| **WATCHDOG** | [amr_esp_driver.ino:465](esp32/amr_esp_driver.ino:465) | لو مافيش أمر من الـ Pi خلال 200 ms، الموتورات تقف |
| `setup()` | [amr_esp_driver.ino:433](esp32/amr_esp_driver.ino:433) | تشغيل الـ IMU ومعايرة الجايرو أول ثانيتين |

### ط) السكربتات

| الملف | بيعمل إيه |
|---|---|
| [run1.sh](run1.sh) / [run2.sh](run2.sh) | **تشغيل Task 1 / Task 2:** restart، ويسجّل، ويشغّل العربية |
| [restart_amr.sh](restart_amr.sh) | بيقفل الـ nodes ويشغّلهم من جديد |
| [start_cal2.py](start_cal2.py) | **الكاليبريشن:** زاوية الكاميرا، والـ ground، والـ ROI، والـ scale، والـ offsets، ومسافة النهاية |
| [go2.sh](go2.sh) | كاليبريشن + Task 2 |
| [set_speed.sh](set_speed.sh) | تغيير السرعة: `045` / `068` / `090_ok` / `090_fast` |
| [live_view.py](live_view.py) | الفيديو في المتصفح |
| [demo.sh](demo.sh) | عرض القرايات للمعيد. **ماتجربش لسه على الـ Pi** |
| [t1_record.py](t1_record.py) | بيعمل enable للعربية، وبيطبع الـ states وهي ماشية |
| [rec_frames.py](rec_frames.py) | بيسجّل الصور والقرايات في `runs/` |

## 3) لو المعيد قال "ورّيني الكود اللي بيعمل..."

| السؤال | افتح |
|---|---|
| بتلاقي الحارة إزاي؟ | [core.py:90](ros2_ws/src/amr_vision/amr_vision/core.py:90) + [core.py:178](ros2_ws/src/amr_vision/amr_vision/core.py:178) |
| بتحوّل الصورة لمتر إزاي؟ | [geometry.py:106](ros2_ws/src/amr_vision/amr_vision/geometry.py:106) |
| بتمشي في النص إزاي؟ | [control.py:559](ros2_ws/src/amr_system/amr_system/control.py:559) |
| بتغيّر الحارة إزاي؟ | [control.py:517](ros2_ws/src/amr_system/amr_system/control.py:517) |
| بتعرف العائق إزاي؟ | [control.py:288](ros2_ws/src/amr_system/amr_system/control.py:288) + [control.py:499](ros2_ws/src/amr_system/amr_system/control.py:499) |
| بتعرف النهاية إزاي؟ | [control.py:442](ros2_ws/src/amr_system/amr_system/control.py:442) |
| الـ IMU والإنكودر؟ | [odometry.py:35](ros2_ws/src/amr_system/amr_system/odometry.py:35) |
| الـ PID؟ | [amr_esp_driver.ino:397](esp32/amr_esp_driver.ino:397) |
| الأمان؟ | WATCHDOG [amr_esp_driver.ino:465](esp32/amr_esp_driver.ino:465) + [driver.py:34](ros2_ws/src/amr_system/amr_system/driver.py:34) + [control.py:455](ros2_ws/src/amr_system/amr_system/control.py:455) |
