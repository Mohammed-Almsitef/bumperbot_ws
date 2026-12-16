# bumperbot_ws

<div dir="rtl">

مساحة العمل التي نبنيها في دورة الروبوتات المتنقلة المستقلة باستخدام ROS 2. فيها كل كود الوحدات 0.3 و 1.1 و 1.2: عقد النشر والاشتراك والمعاملات بلغتي Python و C++، ونموذج روبوت الدورة bumperbot، ونموذجه الكامل بطبقاته الثلاث ومستشعراته في Gazebo، والتحكم في عجلاته بمكتبة ros2_control.

تريد الكود كما كان في نهاية وحدة معيّنة؟ كل وحدة لها وسم (tag)، مثلاً `git checkout unit-1.1`.

## المتطلبات

- Ubuntu 24.04 و ROS 2 Jazzy و Gazebo Harmonic (الإصدار الذي تستعمله الدورة)
- الحزم الإضافية:

</div>

```bash
sudo apt install ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-ros-gz \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control
```

<div dir="rtl">

جُرّب الكود أيضاً على ROS 2 Lyrical مع Gazebo Jetty.

## التنزيل والبناء

</div>

```bash
git clone https://github.com/Mohammed-Almsitef/bumperbot_ws.git ~/bumperbot_ws
cd ~/bumperbot_ws
colcon build
source install/setup.bash
```

<div dir="rtl">

إن كانت طرفيتك zsh فاستعمل `source install/setup.zsh`.

## الحزم

| الحزمة | المحتوى |
|---|---|
| `bumperbot_py_examples` | `simple_publisher` و `simple_subscriber` و `simple_parameter` بلغة Python، وملف الإطلاق `talker.launch.py` |
| `bumperbot_cpp_examples` | العقد الثلاث نفسها بلغة C++ |
| `bumperbot_description` | نموذجا الروبوت، وملفا الإطلاق، وغرفة الاختبار، وإعدادات RViz، وأدوات فحص النموذج |
| `bumperbot_controller` | ملف إعداد ros2_control `bumperbot_controllers.yaml`، وملف الإطلاق `controller.launch.py` الذي يشغّل المتحكّمين |

## التشغيل

عرض نموذج الدورة في RViz:

</div>

```bash
ros2 launch bumperbot_description display.launch.py
```

<div dir="rtl">

النموذج الكامل في غرفة الاختبار، مع الليدار و IMU والكاميرا و RViz:

</div>

```bash
ros2 launch bumperbot_description gazebo.launch.py \
  model:=$PWD/install/bumperbot_description/share/bumperbot_description/urdf/bumperbot_full.urdf.xacro \
  world:=$PWD/install/bumperbot_description/share/bumperbot_description/worlds/test_room.sdf \
  rviz:=true
```

<div dir="rtl">

| الخيار | القيمة الافتراضية | معناه |
|---|---|---|
| `model:=` | `bumperbot.urdf.xacro` | ملف النموذج |
| `world:=` | `empty.sdf` | العالم الذي يفتحه Gazebo |
| `rviz:=` | `false` | القيمة `true` تفتح RViz بالمسح وصورة الكاميرا |
| `gui:=` | `true` | القيمة `false` تشغّل خادم المحاكاة وحده دون نافذة Gazebo |

المواضيع التي ينقلها الجسر إلى ROS 2 مع النموذج الكامل: `/scan` و `/imu` و `/camera/image_raw` و `/camera/camera_info` و `/clock`.

## تحريك العجلات بـ ros2_control

بعد تشغيل Gazebo بأيّ من الأمرين السابقين، شغّل المتحكّمين في طرفية ثانية. هما اللذان ينشران `/joint_states`، فلن تظهر العجلات في RViz قبل تشغيلهما:

</div>

```bash
ros2 launch bumperbot_controller controller.launch.py
```

```bash
ros2 control list_controllers
```

<div dir="rtl">

ثم أرسل سرعة كل عجلة بالراديان في الثانية، اليسرى أولاً ثم اليمنى:

</div>

```bash
ros2 topic pub --once /simple_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0, 1.0]}"
```

<div dir="rtl">

## أدوات النموذج

في المجلد `src/bumperbot_description/tools`:

</div>

```bash
# check the model: valid inertias, overlapping parts, what touches the floor
xacro src/bumperbot_description/urdf/bumperbot_full.urdf.xacro > /tmp/robot.urdf
python3 src/bumperbot_description/tools/check_model.py /tmp/robot.urdf

# rebuild the notched bottom plate after changing its sizes, and print its mass and inertia
python3 src/bumperbot_description/tools/make_bottom_plate.py

# draw the model to an image
python3 src/bumperbot_description/tools/render_model.py /tmp/robot.urdf robot.png
```

<div dir="rtl">

## مشكلات شائعة

| ما تراه | الحل |
|---|---|
| تحذيرات `TF_OLD_DATA` أو روبوت آخر في RViz | `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` |
| يتوقف Gazebo داخل Docker برسالة `Failed to create dummy render window` | لا تستعمل `--headless-rendering`. شغّل بنافذة عادية أو بالخيار `gui:=false` |
| نسخت الحزمة باسم آخر فاختفى جسم الروبوت | غيّر الاسم في كل `package://` وكل `$(find ...)` |
| المتحكّم لا يتحرك و `spawner` ينتظر `/controller_manager` | تأكد أن Gazebo يعمل وأن الحزمة `ros-jazzy-gz-ros2-control` مثبّتة |

## الترخيص

Apache 2.0، كما في ملف LICENSE داخل كل حزمة. ملفات المجسّمات في `meshes` مأخوذة من مستودع الدورة الأصلي وبالترخيص نفسه.

</div>
