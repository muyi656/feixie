# feixiechada
南京理工大学无人飞行器协会2026年备赛的程序
采用了ros1的框架，如果要使用一下程序，记得在ros1中自定义消息
# CUADC 三套程序交接说明

图像靶标、红色数字和蓝色数字程序的入口与维护关系

归档日期：2026-12-21（Asia/Shanghai）

## 目录

- [交接范围与当前进度](#1-交接范围与当前进度)
- [三套程序速览](#2-三套程序速览)
- [程序入口与依赖](#3-程序入口与依赖)
- [共用文件与运行依赖](#4-共用文件与运行依赖)
- [数据流与接口](#5-数据流与接口)
- [配置快照与资产](#6-配置快照与资产)
- [已知差异与部署参考](#7-已知差异与部署参考)
- [新聊天如何快速接续](#8-新聊天如何快速接续)

## 仓库目录

```text
.
├── README.md                       # 本说明，放置于仓库根目录
├── README_FIRST.md                 # 交接包的快速入口
├── NEW_CHAT_PROMPT.txt             # 新聊天接续提示
├── source_snapshot/
│   ├── launch/                     # 三套 ROS 启动文件
│   ├── scripts/                    # 视觉、控制器和公共模块
│   │   ├── digit_templates/        # 数字模板
│   │   └── task1_v4m_best.rknn      # PH 推理模型
│   └── deployment_reference/       # 原始部署参考
├── docs/                           # Word、Markdown 与文件索引
├── audit/                          # 参数快照、依赖映射和校验清单
└── historical/                     # 原始旧说明
```

本文的文件链接对应上述交接包目录。使用时将本文件与 `source_snapshot` 放在同一级目录。

## 1 交接范围与当前进度

本包归档于 2026-12-21（Asia/Shanghai），依据当前 Windows 工作区中的源码整理。三套程序分别面向图像靶标、红色数字靶标和蓝色数字靶标，采用不同的视觉入口，并复用相机、ROS 通信及部分飞控控制代码。原始运行文件、模型和模板按字节原样复制。

当前已确认的项目进度为固定航线飞行。当前源码仍包含目标定位、生成投放航线与载荷控制，且三份 launch 的 `attack_enabled` 与 `payload_bridge_enabled` 默认均为 true。源码中存在相关功能，不等于已完成实机验证，也不等于当前桌面配置已切换成固定航线专用模式。

原始目录为 CUADC_handoff_20261005/CUADC_handoff_20261005。本次没有连接香橙派或飞控，因此归档反映当前桌面文件，不代表香橙派已经部署的文件、ROS 在线参数或实际启用的 systemd 服务。竞赛载荷为 300 mL 水瓶。

## 2 三套程序速览

| 方案 | 启动文件 | 识别方法 | 控制器 |
| --- | --- | --- | --- |
| 图像 PH | [vision_ph.launch](source_snapshot/launch/vision_ph.launch) | 全图 RKNN 模型，12 类图像靶标 | PH 专用控制器 |
| 红色数字 | [vision.launch](source_snapshot/launch/vision.launch) | 红底白板，00–99 数字模板匹配 | 数字版控制器 |
| 蓝色数字 | [vision_blue.launch](source_snapshot/launch/vision_blue.launch) | 浅蓝底白板，00–99 数字模板匹配 | 与红色共用控制器 |

这三套 launch 是同一硬件上的替代入口，均使用 `vision_node` 与 `control_node_offboard` 节点名，并访问同一相机和飞控链路。核对程序时先选定一套入口，再沿该入口追踪实际依赖。

以下 launch 均位于 source_snapshot/launch，Python 文件位于 source_snapshot/scripts。启动示例面向已有 ROS 工作空间，包含当前 launch 的完整节点与参数；扩展模块默认值见第 6 部分。

## 3 程序入口与依赖

### 3.1 图像靶标识别（PH）

全图 YOLOv8 / RKNN 推理，输出 12 类图像靶标的类别 ID 和像素偏差。

- **启动文件**：[vision_ph.launch](source_snapshot/launch/vision_ph.launch)
- **视觉入口**：[vision_node_fullframe_yolov8_time_synced.py](source_snapshot/scripts/vision_node_fullframe_yolov8_time_synced.py)

**识别依赖**

- [vision_detector_fullframe_yolov8_multi.py](source_snapshot/scripts/vision_detector_fullframe_yolov8_multi.py)
- [yolov8_rknn_detector.py](source_snapshot/scripts/yolov8_rknn_detector.py)

**主控制器**

- [control_node_offboard_direct_mavlink_ph.py](source_snapshot/scripts/control_node_offboard_direct_mavlink_ph.py)

模型为 [task1_v4m_best.rknn](source_snapshot/scripts/task1_v4m_best.rknn)，运行时需要与 Orange Pi 5 / RK3588 环境匹配的 RKNNLite 与 NPU 驱动。此入口直接对全图推理，不先按红、蓝底板裁剪后再匹配数字。

类别 ID 依次为 0–11，对应：machine_gunner、rocketeer、multirotor、fixed_wing、truck、air_defense、tank、helicopter、fighter、transport、recon、bomber。它们是模型类别名，不是数字 00–99。

PH 控制器当前从经过筛选的有效类别中选择类别 ID 最大的目标；其规则与数字版不同，后续维护时需要单独核对。

```bash
roslaunch vision_uav vision_ph.launch
```

### 3.2 红色数字识别

提取红色底板与白色数字板，进行方向校正和数字模板匹配，输出两位数字 00–99。

- **启动文件**：[vision.launch](source_snapshot/launch/vision.launch)
- **视觉入口**：[vision_node_template_digits_square_triangle_time_synced.py](source_snapshot/scripts/vision_node_template_digits_square_triangle_time_synced.py)

**识别依赖**

- [vision_detector_template_digits_square_triangle.py](source_snapshot/scripts/vision_detector_template_digits_square_triangle.py)
- [vision_detector_template_digits.py](source_snapshot/scripts/vision_detector_template_digits.py)
- [template_digit_recognizer_square_triangle.py](source_snapshot/scripts/template_digit_recognizer_square_triangle.py)
- [template_digit_recognizer.py](source_snapshot/scripts/template_digit_recognizer.py)

**主控制器**

- [control_node_offboard_direct_mavlink.py](source_snapshot/scripts/control_node_offboard_direct_mavlink.py)

处理链为红色区域提取、白色数字板提取、正方形加三角形几何方向校正、数字分割及模板匹配。使用 digit_templates 中的基础模板和现场字体补充模板。

[vision.launch](source_snapshot/launch/vision.launch) 这个通用文件名在当前快照中实际启动红色数字入口。旧说明中把它作为浅蓝入口的叙述已经不适用于本次文件。

```bash
roslaunch vision_uav vision.launch
```

### 3.3 蓝色数字识别

使用蓝色 HSV 掩膜提取底板，继承数字板提取、方向校正和模板识别，输出两位数字 00–99。当前入口为浅蓝配置。

- **启动文件**：[vision_blue.launch](source_snapshot/launch/vision_blue.launch)
- **视觉入口**：[vision_node_template_digits_cyan_time_synced.py](source_snapshot/scripts/vision_node_template_digits_cyan_time_synced.py)

**识别依赖**

- [vision_node_template_digits_blue_common.py](source_snapshot/scripts/vision_node_template_digits_blue_common.py)
- [vision_detector_template_digits_blue.py](source_snapshot/scripts/vision_detector_template_digits_blue.py)
- [vision_detector_template_digits.py](source_snapshot/scripts/vision_detector_template_digits.py)
- [template_digit_recognizer_blue_square_triangle.py](source_snapshot/scripts/template_digit_recognizer_blue_square_triangle.py)
- [template_digit_recognizer_square_triangle.py](source_snapshot/scripts/template_digit_recognizer_square_triangle.py)
- [template_digit_recognizer.py](source_snapshot/scripts/template_digit_recognizer.py)

**主控制器**

- [control_node_offboard_direct_mavlink.py](source_snapshot/scripts/control_node_offboard_direct_mavlink.py)

[vision_blue.launch](source_snapshot/launch/vision_blue.launch) 当前启动 cyan 浅蓝入口。另保留 [vision_node_template_digits_deepblue_time_synced.py](source_snapshot/scripts/vision_node_template_digits_deepblue_time_synced.py) 深蓝入口，其自身默认 H=100–125、S≥55、V≥40，但没有独立的深蓝 launch。

蓝色识别器继承红色版本的数字板、方向校正及模板识别逻辑，并替换底板颜色掩膜。继承方法仍保留 `_red_mask` 名称，这个名字不代表蓝色入口实际在提取红色。

```bash
roslaunch vision_uav vision_blue.launch
```

## 4 共用文件与运行依赖

| 文件或目录 | 作用 |
| --- | --- |
| [vision_node_time_synced.py](source_snapshot/scripts/vision_node_time_synced.py) | 三套视觉入口共用的相机采集、帧时间、ROS 发布、录像和相机健康逻辑。 |
| [pid.py](source_snapshot/scripts/pid.py) | 控制器与可选载荷节点使用的 PID 工具。 |
| [payload_drop_node_ros1.py](source_snapshot/scripts/payload_drop_node_ros1.py) | 保留的独立载荷决策节点，当前三个 launch 均通过 `drop_decision_enabled`=false 将其关闭。 |
| [digit_templates/](source_snapshot/scripts/digit_templates/) | 红蓝数字共用模板，含 [0.png](source_snapshot/scripts/digit_templates/0.png)–[9.png](source_snapshot/scripts/digit_templates/9.png) 及 [5_field_20261016.png](source_snapshot/scripts/digit_templates/5_field_20261016.png)。 |

公共环境为 Python 3、ROS1、OpenCV、NumPy 与 pymavlink。OV13855 需要系统已有的 Rockchip 相机驱动，以及启用 GStreamer 的 OpenCV。PH 方案额外需要 `rknnlite.api` 和 RKNN 模型；红蓝模板链本身不依赖该模型推理。包中没有锁定这些依赖的安装版本。

[payload_drop_node_ros1.py](source_snapshot/scripts/payload_drop_node_ros1.py) 还包含 `geometry_msgs`、`mavros_msgs`、`std_srvs` 等导入。这属于保留的可选节点依赖；当前主飞控链路由控制节点直接使用 pymavlink，不应因此把现行主架构解释成 MAVROS。

三套视觉封装都会在进程内注册名为 vision_detector 的兼容模块，然后导入 [vision_node_time_synced.py](source_snapshot/scripts/vision_node_time_synced.py)。源码中没有独立 vision_detector.py 是这一注入机制的结果，不能仅凭文件缺失判定该依赖丢失。

原目录未找到 package.xml、CMakeLists.txt 和 msg/VisionError.msg。视觉节点依赖 `vision_uav.msg.VisionError`，需沿用香橙派现有 vision_uav 工程和已生成消息。不能把本包描述为在空白环境中可直接 catkin_make 的完整项目。

## 5 数据流与接口

OV13855 将图像送入相应视觉入口。视觉节点输出数字或类别、像素偏差和置信度，并发布图像帧时间与帧号。控制器通过 USB/MAVLink 接收飞控航点、位置、姿态、高度及速度，维护时间对应关系，再按任务状态处理观测与导航。

| ROS 话题 | 消息类型 | 作用 |
| --- | --- | --- |
| `/vision/start` | `std_msgs/Bool` | 控制节点发给视觉节点，控制识别与录像窗口。 |
| `/vision/camera_ready` | `std_msgs/Bool` | 视觉节点发布相机可用状态。 |
| `/vision/error` | `vision_uav/VisionError` | 兼容输出 `detected`、`dx`、`dy`、`number`、`confidence`、`move`。 |
| `/vision/observation_sync` | `std_msgs/Float64MultiArray` | 同步观测协议，含帧时间、帧号、发布时间、目标数与目标条目。 |

同步消息前五项为协议版本、采集时间、帧号、发布时间与目标数量，后面每个目标有 `dx`、`dy`、`number`、`confidence`、`move` 五项。帧时间以单调时钟为基础，通过 MAVLink TIMESYNC 与飞控数据历史匹配，不能直接当作 Unix 时间解释。

VisionError 的字段使用方式已从源码确认，但消息字段的实际 ROS 数据类型仍应以现有工程中的 .msg 为准，本包没有根据赋值语句臆造消息定义。

兼容的主要 ROS 节点名为 /`vision_node` 和 /`control_node_offboard`。控制器是当前 launch 中直接持有飞控 MAVLink 连接的节点，三个视觉入口都复用同一套帧时间与录像基础逻辑。

## 6 配置快照与资产

下表是本次归档 launch 的默认参数。启动命令中的覆盖值、参数服务器、机载服务和驱动仍可能改变实际运行行为，完整解析快照见 [audit/launch_defaults.json](audit/launch_defaults.json)。

| 配置项 | 当前默认值 | 说明 |
| --- | --- | --- |
| 默认视觉窗口 | `[[2,3],[8,9]]` | 三个 launch 相同，来源是当前文件，不是旧 README。 |
| 飞控物理连接 | USB 串口，921600 | 设备路径见设备段，主控制器直接使用 pymavlink。 |
| 相机输入 | /dev/video11 | GStreamer，NV12，1920×1080，30 FPS。 |
| 红蓝输出置信度 | 0.48 | 来自 launch 的 `multi_target_min_confidence`。 |
| 红蓝模板分差 | 0.012 | 来自 launch 的 `template_min_match_margin`。 |
| PH 推理及输出阈值 | 0.40 / 0.50 | `yolo_conf` 为 0.40，输出门限为 0.50，NMS 为 0.45。 |
| 连续类别确认 | 1 帧 | `target_class_confirm_frames=1`，当前未要求连续两帧。 |
| 目标坐标最少样本 | 1 个 | `target_min_samples=1`。 |
| 类别输出上限 | 3 类 | `target_max_output_classes=3`。 |
| 浅蓝 HSV | H=80–120 | S≥45，V≥35；白板饱和度上限为 65，小目标为 80。 |
| 红色白板饱和度上限 | 80 / 100 | 分别为普通白板和小目标白板的 launch 值。 |
| 独立载荷决策节点 | 关闭 | `drop_decision_enabled`=false。 |
| 主控制器扩展模块 | 默认开启 | `attack_enabled`=true，`payload_bridge_enabled`=true；详见进度边界。 |

飞控默认设备路径：

```text
/dev/serial/by-id/usb-CUAV_PX4_CUAV_7_Nano_0-if00
```

相机内参 fx、fy 当前均为 1144.1，安装下视角为 90°；这些来自现有配置的临时针孔参数，不能据此宣称已完成实测相机标定。

红蓝数字共用控制器先按坐标样本聚类筛选类别，超过三类时保留综合置信度较高的三类，再在数字类别中选中位数；最终两类选接近 50 的，一类选自身，零类采用视觉窗口四个唯一端点确定的区域中心。这里只用于解释版本差异，不代表上述扩展任务已经完成飞行验证。

录像由 [vision_node_time_synced.py](source_snapshot/scripts/vision_node_time_synced.py) 管理，默认目录 /home/orangepi/video，`record_video=true`。默认先尝试 mp4v，不能打开时再尝试 MJPG/AVI；运行中应以 Vision recording started 日志中的路径与编码为准。视觉关闭时执行停止录像逻辑，文件释放不等于已经获得断电持久性保证。

数字模板共 11 张：[0.png](source_snapshot/scripts/digit_templates/0.png)–[9.png](source_snapshot/scripts/digit_templates/9.png)，以及 [5_field_20261016.png](source_snapshot/scripts/digit_templates/5_field_20261016.png)。神经网络资产仅包含 [task1_v4m_best.rknn](source_snapshot/scripts/task1_v4m_best.rknn)，其 SHA-256 写入文件清单；未归档训练数据、ONNX 或 PyTorch 权重。

## 7 已知差异与部署参考

自启动参考指向不存在的入口。[deployment_reference/mission.service](source_snapshot/deployment_reference/mission.service) 和 [start_uav_ov13855.sh](source_snapshot/deployment_reference/start_uav_ov13855.sh) 默认使用 vision_fullframe_rknn.launch，而当前归档只有 [vision_ph.launch](source_snapshot/launch/vision_ph.launch)、[vision.launch](source_snapshot/launch/vision.launch)、[vision_blue.launch](source_snapshot/launch/vision_blue.launch)。参考文件保留原样，不能据此声称其可直接启动这三套现行入口。

自启动脚本固定携带模型参数。参考脚本总是检查 `RKNN_MODEL_PATH` 并传入 `model_path`:=...。该参数只在 [vision_ph.launch](source_snapshot/launch/vision_ph.launch) 中声明，红、蓝 launch 未声明，因此仅修改 `ROS_LAUNCH_FILE` 可能仍因未使用参数而启动失败。`PX4_DEVICE` 在脚本中用于等待设备，未作为 `mavlink_device` 参数传入 roslaunch。

控制节点退出与服务重启不是同一件事。三份 launch 的主控制节点均为 `respawn=false`，未设置 `required=true`。参考 service 为 `Restart=always`、`RestartSec=10`，但只有 roslaunch/主服务进程结束才会触发该重启策略；控制节点单独退出时不能保证整项任务自动重启。

旧说明与现有文件有差异。[historical/README_FIRST_original.md](historical/README_FIRST_original.md) 仅保留历史背景。它对视觉窗口、入口颜色及部分投放参数的叙述与本次 launch 内容不完全一致，应以本包 README、配置快照和源码为准。alternate_versions 中的旧替代版本未作为现行版本打包。

PH 与数字版本的航向参数不同。红色和蓝色 launch 显式传入 `attack_heading_tolerance_deg=180.0`。PH launch 没有声明或传入这一项，PH 控制器的代码默认值为 20.0。不能把红、蓝版本的修改自动视为已经同步至 PH。

模型与模板资产的边界。已包括一个 54,797,046 字节的 [task1_v4m_best.rknn](source_snapshot/scripts/task1_v4m_best.rknn) 和 11 张数字模板。没有找到模型训练数据、训练工程、ONNX 或 PyTorch 权重。红、蓝方案使用模板匹配，调整模板与重新训练神经网络是不同工作。

实际部署前需要核对现有 ROS 包、消息定义、服务文件、启动参数以及相机驱动状态。本次只读取与归档源码，没有在 Windows 上启动 ROS 节点、访问相机、初始化 RKNN 推理或连接飞控。

## 8 新聊天如何快速接续

新聊天先上传整个 ZIP，读取根目录 [README_FIRST.md](README_FIRST.md) 和 [NEW_CHAT_PROMPT.txt](NEW_CHAT_PROMPT.txt)，再读取对应 launch、视觉入口及其依赖，最后检查主控制器。需要精确默认值时读取 [audit/launch_defaults.json](audit/launch_defaults.json)，需要确认文件一致性时读取 [audit/file_manifest.json](audit/file_manifest.json)。

维护红色或蓝色时注意共享底层文件的影响范围；维护 PH 时核对独立控制器与模型类别。讨论当前完成进度时保留“固定航线飞行”的用户确认，不把源代码的功能范围直接写成已验证成果。

包内文件索引见 [docs/FILE_INDEX.md](docs/FILE_INDEX.md)。historical 仅保留旧 README；未把旧替代版本、缓存、调试截图、识别视频和中期报告等无关文件混入现行源码。

校验方式：解压后在包根目录使用 Python 3 执行 `python audit/verify_bundle.py`。该脚本只检查文件大小与 SHA-256，不导入任何飞控或相机程序。

### 9.1 修改方式与生效时间

顶层 `<arg name="..." default="..." />` 是启动参数，可以修改文件中的 `default`，也可以在启动时使用 `参数名:=值` 覆盖。节点内部的 `<param>` 是传给该节点的 ROS 私有参数：修改时要放在对应 `<node>` 内；参数名相同而节点不同，作用也可能不同。`vision_windows` 等列表通过 `<rosparam>` 传入。

当前入口的相机、识别器和主要控制参数通常在节点初始化时读取。修改文件后应重新启动对应 launch；仅执行 `rosparam set` 不能保证已运行的程序重新读取。`rosparam get` 用于查看参数服务器值，不代表源码中的所有默认值都会在参数服务器出现。

例如，模板分差是视觉节点内的参数，所在位置应为：

```xml
<node pkg="vision_uav"
      type="vision_node_template_digits_square_triangle_time_synced.py"
      name="vision_node">
  <!-- 其他已有参数保留在此节点中。 -->
  <param name="template_min_match_margin" value="0.012" />
</node>
```

以上片段仅用于说明位置，不是替换整个现有节点的完整配置。私有参数路径为 `/vision_node/参数名`、`/control_node_offboard/参数名`、`/payload_drop/参数名`。

### 9.2 启动、飞控连接与固定航线参数（顶层 arg）

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `start_vision` | `True` | 是否由本 launch 启动视觉节点。已有其他服务占用相机时，需要核对是否重复启动。 |
| `mavlink_device` | `/dev/serial/by-id/usb-CUAV_PX4_CUAV_7_Nano_0-if00` | 主控制器连接 PX4 的设备路径；应与机载电脑实际枚举的 USB 设备一致。 |
| `mavlink_baud` | `921600` | MAVLink 串口波特率，单位 bit/s；当前配置为 USB 串口。 |
| `takeoff_wp_seq` | `0` | 起飞任务项的 PX4 mission seq 编号，不是界面显示序号的假定偏移。 |
| `vision_windows` | `[[2,3],[8,9]]` | 视觉航段的起止 seq 列表；同时用于派生重复巡查和零目标时的区域端点。 |
| `navigation_line_tracking_enabled` | `true` | 是否按前一航点至当前航点构成的航线跟踪；false 时采用直接追踪当前航点的路径。 |
| `navigation_line_lookahead` | `40.0` | 航线跟踪的标称前视距离，单位 m；代码限制最小为 10 m。 |
| `navigation_line_max_intercept_angle_deg` | `30.0` | 航线截获角限制，单位 °；代码将输入限制在 5°–60°。 |
| `navigation_line_min_length` | `10.0` | 启用直线跟踪所需的最短航段，单位 m；短于该值时退回直接追踪航点。 |
| `navigation_line_pass_cross_track` | `15.0` | 越过航点终止平面时允许的横向偏差，单位 m；高度条件仍需满足，实际门限不小于代码中的到点半径。 |

### 9.3 扩展任务与载荷入口（顶层 arg）

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `attack_enabled` | `true` | 是否启用主控制器的巡查目标选择与生成任务航线流程。存在该开关不代表相应流程已完成实机验证。 |
| `payload_bridge_enabled` | `true` | 传入主控制器的 `payload_release_enabled`，控制其载荷执行器桥接功能。 |
| `attack_require_payload_ready` | `true` | 进入扩展任务前是否要求主控制器确认载荷接口就绪。 |
| `drop_decision_enabled` | `false` | 是否启动独立 `payload_drop` 节点，并传入该节点的 `enabled`。当前三套入口均为 false。 |
| `drop_backend` | `ros_request` | 仅选择独立 `payload_drop` 节点的 `backend`，可选 `ros_request`、`mavros`、`dry_run`；不控制主控制器自己的执行器桥接。 |
| `attack_entry_distance` | `60.0` | 生成任务航线时的标称入口距离，单位 m；代码还会结合其他几何条件决定最终入口。 |
| `attack_heading_tolerance_deg` | 红/蓝：`180.0` | 入口航向检查的角度容差。仅红、蓝 launch 声明并传入；PH 未声明此 arg，使用控制器代码默认 20°。 |
| `attack_start_after_wp_seq` | `10` | 允许从既定任务转入扩展任务的航点 seq 条件，必须与上传任务及视觉航段相匹配。 |
| `attack_max_passes` | `2` | 生成任务航线的最多通过次数，包含第一次；不是视觉巡查轮数。 |
| `ballistic_release_lead` | `1.5` | 主控制器释放判定中使用的距离补偿量，单位 m。 |
| `first_pass_max_cross_track` | `10.0` | 传入 `ballistic_max_cross_track`，作为第一次通过时的横向偏差门限，单位 m。 |
| `first_pass_max_impact_error` | `6.0` | 传入 `ballistic_first_pass_max_impact_error`，作为第一次通过时的预测位置误差门限，单位 m。 |
| `retry_pass_max_cross_track` | `100.0` | 传入 `ballistic_retry_max_cross_track`，作为后续通过时的横向偏差门限，单位 m。 |
| `payload_actuator_index` | `1` | 主控制器的通用执行器索引，也传给独立节点的 `actuator_index`；索引 1 不等同于物理 AUX1。 |
| `payload_safe_value` | `-1.0` | 主控制器执行器关闭/安全状态的归一化指令值。 |
| `payload_release_value` | `1.0` | 主控制器执行器释放状态的归一化指令值，也传给独立节点的 `release_value`。 |

`drop_backend=dry_run` 只影响默认关闭的独立节点，不能据此判断主控制器不会驱动执行器。三份 launch 当前的 `attack_enabled` 和 `payload_bridge_enabled` 均为 true；本次只增加文档，没有把程序切换为固定航线专用配置。

### 9.4 相机采集与状态检查（vision_node 内的 param）

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `camera_id` | `/dev/video11` | 相机设备路径。当前 CAM2 的系统节点为 `/dev/video11`，不是 OpenCV 数字索引 2。 |
| `camera_backend` | `gstreamer` | 采集后端，可选 `gstreamer` 或 `v4l2`。 |
| `camera_width` | `1920` | 请求的采集宽度，单位 px；实际输出仍取决于驱动支持。 |
| `camera_height` | `1080` | 请求的采集高度，单位 px。 |
| `camera_fps` | `30.0` | 请求的相机采集帧率，单位 FPS；不等于实际识别帧率或录像文件写入帧率。 |
| `camera_fourcc` | `NV12` | 输入像素格式。当前 GStreamer 管线使用 NV12；与录像编码 `record_codec` 是不同设置。 |
| `camera_buffer_size` | `1` | V4L2 后端请求的缓冲区大小；当前 GStreamer 管线另行固定 `appsink max-buffers=1`。 |
| `camera_failure_threshold` | `3` | 连续读帧失败达到该次数后释放并重开相机；单次读取失败时已会标记相机未就绪。 |
| `camera_reconnect_delay` | `1.0` | 相机重连间隔，单位 s。 |
| `camera_stale_timeout` | `1.0` | 最新帧允许的最大年龄，单位 s；过期帧不再作为可用新图像。 |
| `camera_capture_latency_sec` | `0.0` | 实测相机/驱动交付延迟补偿，单位 s；用于修正帧时间，不控制曝光时间。 |
| `show_image` | `false` | 是否显示本地图像窗口；依赖可用的图形显示环境。 |

### 9.5 红蓝数字识别与置信度门限

**控制侧门限（顶层 arg）**

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `min_confidence` | 红/蓝：`0.48`；PH：`0.50` | 传入主控制器的 `vision_min_confidence`，并传给独立节点的 `min_confidence`。红蓝视觉输出阈值和 `target_geo_min_confidence` 在文件内另行设置，不随该 arg 自动联动。 |

**视觉输出与白板提取（vision_node 内的 param）**

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `multi_target_min_confidence` | 红/蓝：`0.48`；PH：`0.50` | 视觉同步消息的输出置信度门限；红蓝为直接 param，PH 由 `output_confidence` 传入。 |
| `template_min_match_margin` | 红/蓝：`0.012` | 数字模板最佳候选与次佳候选的最小分差。只适用于红蓝模板入口；不是最终输出置信度。 |
| `template_white_saturation_max` | 红：`80`；蓝：`65` | 普通白色数字板的 HSV 饱和度上限；S 范围为 0–255。 |
| `template_small_white_saturation_max` | 红：`100`；蓝：`80` | 小目标分支中白板的 HSV 饱和度上限。 |
| `template_white_adaptive_value_ratio` | 红/蓝：`0.55` | 根据局部亮度确定白板亮度门限时使用的比例。蓝色入口会读取；当前红色入口没有读取并转交该参数，见下方说明。 |
| `template_white_adaptive_value_floor` | 红/蓝：`35` | 上述自适应白板亮度门限的下限，V 范围为 0–255；当前红色入口同样没有读取并转交。 |

**颜色区域提取（vision_node 内的 param）**

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `template_red_saturation_min` | 红：`55` | 红色底板提取的最低 HSV 饱和度；只在当前红色 launch 中显式设置。 |
| `template_red_value_min` | 红：`50` | 红色底板提取的最低 HSV 亮度。 |
| `template_target_hue_min` | 蓝：`80` | 蓝色底板的 HSV 色相下限；OpenCV H 范围为 0–179。 |
| `template_target_hue_max` | 蓝：`120` | 蓝色底板的 HSV 色相上限。 |
| `template_target_saturation_min` | 蓝：`45` | 蓝色底板的最低 HSV 饱和度。 |
| `template_target_value_min` | 蓝：`35` | 蓝色底板的最低 HSV 亮度。 |

红色入口 `vision_node_template_digits_square_triangle_time_synced.py` 当前未把 `template_white_adaptive_value_ratio` 和 `template_white_adaptive_value_floor` 从 ROS 参数转交给识别器，因此单改红色 launch 中这两项不能保证识别器行为改变。其实际沿用底层默认 0.55、35，恰好与现有 launch 值相同。蓝色入口有完整读取和转交。这一差异仅记录在文档中，源码未修改。

### 9.6 PH 模型识别参数

**顶层 arg，仅 PH**

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `model_path` | PH：`/home/orangepi/yolo_ws/src/vision_uav/scripts/task1_v4m_best.rknn` | RKNN 推理模型绝对路径；只在 PH launch 中声明。 |
| `yolo_conf` | PH：`0.40` | 模型候选检测的置信度阈值。 |
| `output_confidence` | PH：`0.50` | 传入视觉节点的 `multi_target_min_confidence`，控制检测结果进入同步输出的门限。 |

**vision_node 内的 param，仅 PH**

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `yolo_nms` | PH：`0.45` | 模型结果非极大值抑制的 IoU 阈值。 |
| `yolo_input_size` | PH：`640` | 模型预处理输入边长，单位 px；必须与导出的 RKNN 模型输入规格一致。 |
| `yolo_preprocess_mode` | PH：`stretch` | 输入缩放方式；当前为 `stretch`，须与模型训练/导出流程匹配。 |
| `class_names` | 12 类名称及顺序，见第 3.1 节 | 类别 ID 到名称的映射顺序；更改名称不会让模型自动学会新类别。 |
| `target_lock_distance_px` | PH：`250.0` | 关联当前主要检测目标时使用的像素距离门限；不等于新目标输出必须等待的帧数。 |
| `target_lock_lost_frames` | PH：`5` | 主要目标短暂丢失时保留关联的帧数；不是连续识别确认参数。 |

PH 的 `yolo_conf`、`output_confidence`、`min_confidence` 和主控制器的 `target_geo_min_confidence` 处于不同处理阶段。改变其中一个，不会自动改写其余门限。

### 9.7 巡查、类别确认与相机几何（control_node_offboard 内的 param）

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `survey_retry_enabled` | `true` | 是否允许重复完整视觉巡查；实际重复逻辑还受 `attack_enabled` 条件约束。 |
| `survey_max_cycles` | `2` | 完整视觉巡查的最多轮数，包含第一轮。当前代码在允许重复时按配置执行轮次，不是仅在类别不足时才重复。 |
| `survey_fallback_reference_number` | 红/蓝：`50` | 仅红蓝数字版显式设置：最终只有两个有效数字类别时，用于比较数字接近程度的参考值。PH 不按此规则选择。 |
| `qgc_target_summary_interval` | `3.0` | 向 QGroundControl 重发有效类别汇总的间隔，单位 s。 |
| `qgc_statustext_enabled` | `true` | 是否向 QGroundControl 发送主控制器状态文本。 |
| `camera_image_width` | `1920` | 几何计算使用的图像宽度，单位 px；应与视觉实际处理画面一致。 |
| `camera_image_height` | `1080` | 几何计算使用的图像高度，单位 px。 |
| `camera_horizontal_fov_deg` | `80.0` | 水平视场角，单位 °；只在未显式提供 `camera_fx` 时用于推算其默认值。 |
| `camera_vertical_fov_deg` | `50.5` | 垂直视场角，单位 °；只在未显式提供 `camera_fy` 时用于推算其默认值。 |
| `camera_fx` | `1144.1` | 水平像素焦距。当前为临时针孔参数，应以实测标定结果为准。 |
| `camera_fy` | `1144.1` | 垂直像素焦距。当前三份 launch 均显式提供焦距，因此单改 FOV 不会自动更新焦距。 |
| `camera_mount_down_deg` | `90.0` | 相机光轴相对机体的下视安装角，单位 °；当前按垂直下视设置。 |
| `target_ground_relative_alt` | `0.0` | 目标地面相对 PX4 Home 的高度，单位 m；0 表示假定场地与 Home 等高。 |
| `target_geo_min_confidence` | 红/蓝：`0.48`；PH：`0.50` | 目标观测进入坐标样本处理的最低置信度；与视觉输出门限分别配置。 |
| `target_class_confirm_frames` | `1` | 类别进入采样前需要的连续确认次数；当前为 1，不要求连续两帧。 |
| `target_min_samples` | `1` | 形成有效目标坐标所需的最少有效样本数。 |
| `target_sample_interval` | `0.05` | 同一类别两次坐标采样之间的最短时间，单位 s。 |
| `target_cluster_radius` | `8.0` | 坐标样本聚类的距离门限，单位 m。 |
| `attack_required_classes` | `3` | 巡查目标类别数量的判定门限；类别 ID 的选择规则仍由对应控制器实现。 |
| `target_max_output_classes` | `3` | 最多保留/输出的有效类别数；超过时按坐标聚类后置信度排序筛选。 |
| `attack_relative_altitude` | `15.0` | 生成任务航线使用的相对 Home 高度，单位 m；不能直接等同于任意地形上的离地高度。 |
| `attack_exit_distance` | `20.0` | 生成任务航线的出口距离配置，单位 m。 |

### 9.8 主控制器载荷与状态门限（control_node_offboard 内的 param）

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `payload_accept_external_requests` | `false` | 主控制器是否接收外部节点的释放请求。当前为 false，因此启用独立节点不代表它的请求会被接受。 |
| `ballistic_drop_enabled` | `true` | 主控制器内部释放判定流程的开关。 |
| `ballistic_gravity` | `9.80665` | 内部运动模型使用的重力加速度，单位 m/s²。 |
| `ballistic_release_delay` | `0.0` | 内部运动模型使用的执行延迟，单位 s。 |
| `ballistic_distance_scale` | `1.0` | 内部运动模型距离项的比例系数。 |
| `ballistic_min_height` | `3.0` | 内部释放判定所需的最小有效高度，单位 m。 |
| `ballistic_min_groundspeed` | `3.0` | 内部释放判定所需的最小地速，单位 m/s。 |
| `ballistic_entry_margin` | `15.0` | 生成任务入口几何时使用的附加距离配置，单位 m。 |
| `ballistic_design_groundspeed` | `15.0` | 生成任务几何时使用的设计地速配置，单位 m/s。 |
| `payload_release_hold_duration` | `2.0` | 执行器命令获接受后保持释放状态指令的时长，单位 s；不是识别稳定计数。 |
| `payload_release_repeat_interval` | `0.2` | 保持阶段重发释放状态指令的间隔，单位 s。 |
| `payload_require_vision_enabled` | `true` | 主控制器发出载荷命令前是否要求视觉处于启用状态。 |
| `payload_allowed_states` | `[ATTACK_RUN]` | 允许载荷命令的主控制器状态列表，通过 `<rosparam>` 设置。 |
| `payload_allowed_modes` | `[OFFBOARD]` | 允许载荷命令的飞控模式列表，通过 `<rosparam>` 设置。 |
| `payload_request_timeout` | `0.75` | 外部请求被视为有效的最大时间，单位 s；当前外部请求入口默认关闭。 |
| `payload_command_timeout` | `1.0` | 等待飞控命令确认的超时，单位 s。 |
| `payload_command_retries` | `3` | 飞控命令确认流程的重试配置。 |
| `simulation_force_disarm` | `false` | 仿真专用强制锁定路径的开关；当前为 false，源码注明实机不启用。 |

### 9.9 独立 payload_drop 节点参数（当前默认关闭）

以下参数属于独立节点，只有 `drop_decision_enabled=true` 时该节点才会启动。它们不替代主控制器内部的状态检查或释放判定。

**独立节点专用的顶层 arg**

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `required_number` | `-1` | 独立节点接受的指定类别；负数表示不按固定编号限制。不会改写主控制器的最终类别选择规则。 |
| `dx_setpoint_px` | `0.0` | 独立节点图像横向误差的参考值，单位 px。 |
| `release_dy_px` | `0.0` | 独立节点图像纵向误差的参考值，单位 px。 |
| `approach_direction` | `0` | 独立节点的纵向误差过零方向检查：0 不限定，1 检查负到非负，-1 检查正到非正。 |

**payload_drop 内的 param**

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `require_attack_authorization` | `true` | 独立节点是否要求主控制器的任务授权。 |
| `release_result_timeout` | `2.0` | 等待主控制器结果反馈的超时，单位 s。 |
| `require_vehicle_state` | `false` | 独立节点是否自行要求飞控状态；当前 ros_request 模式把权威检查交给主控制器。 |
| `message_timeout` | `0.50` | 独立节点接受视觉消息的最大年龄，单位 s。 |
| `required_stable_frames` | `2` | 独立节点判断稳定所需的连续消息次数；与主控制器的 `target_class_confirm_frames` 无关。 |
| `dx_outer_px` | `40.0` | 独立节点横向图像误差窗口，单位 px。 |
| `dy_outer_px` | `50.0` | 独立节点纵向图像误差窗口，单位 px。 |
| `readiness_threshold` | `0.70` | 独立节点稳定程度评分的门限。 |
| `pid_x_kp` | `1.0` | 独立节点横向稳定程度计算的比例系数，不直接控制飞机舵面。 |
| `pid_x_ki` | `0.0` | 独立节点横向稳定程度计算的积分系数。 |
| `pid_x_kd` | `0.02` | 独立节点横向稳定程度计算的微分系数。 |
| `pid_y_kp` | `1.0` | 独立节点纵向稳定程度计算的比例系数。 |
| `pid_y_ki` | `0.0` | 独立节点纵向稳定程度计算的积分系数。 |
| `pid_y_kd` | `0.02` | 独立节点纵向稳定程度计算的微分系数。 |
| `pid_x_outer` | `100.0` | 独立节点横向 PID 输出参与稳定程度评分时使用的窗口。 |
| `pid_y_outer` | `120.0` | 独立节点纵向 PID 输出参与稳定程度评分时使用的窗口。 |
| `return_to_safe` | `false` | 独立节点在非 ros_request 后端完成动作后是否返回安全值；不控制主控制器的保持阶段。 |

### 9.10 ROS 话题名（改名时需同步通信双方）

**control_node_offboard 内的 param**

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `attack_drop_enable_topic` | `/attack/drop_enable` | 主控制器发布任务授权的话题。 |
| `attack_selected_class_topic` | `/attack/selected_class` | 主控制器发布选定类别的话题。 |
| `payload_request_topic` | `/payload/drop_request` | 主控制器接收外部请求的话题。 |
| `payload_result_topic` | `/payload/drop_result` | 主控制器发布载荷命令结果的话题。 |
| `payload_status_topic` | `/payload/drop_status` | 主控制器发布载荷接口状态的话题。 |

**payload_drop 内的 param**

| 参数 | launch 默认值 | 作用及生效范围 |
| --- | --- | --- |
| `vision_topic` | `/vision/error` | 独立节点订阅的视觉误差消息话题。 |
| `attack_enable_topic` | `/attack/drop_enable` | 独立节点订阅的主控制器授权话题。 |
| `selected_class_topic` | `/attack/selected_class` | 独立节点订阅的选定类别话题。 |
| `release_request_topic` | `/payload/drop_request` | 独立节点发布的请求话题。 |
| `release_result_topic` | `/payload/drop_result` | 独立节点订阅的命令结果话题。 |

### 9.11 可补入 launch 的录像参数与当前未暴露的相机控制

三份 launch 当前没有显式配置下列参数，但共用视觉节点源码已经读取它们。需要固定配置时，可在对应 `vision_node` 内补充 `<param>`；下表是源码默认值，不是 launch 中现有的参数值。

| 参数 | 源码默认值 | 作用 |
| --- | --- | --- |
| `loop_rate` | `15.0` | 主视觉处理循环的频率目标，单位 Hz；实际处理速度受推理耗时限制。 |
| `record_video` | `true` | 是否启用视觉录像功能；实际开始/停止仍受视觉启用状态和节点录像逻辑控制。 |
| `record_directory` | `/home/orangepi/video` | 录像文件保存目录。 |
| `record_codec` | `mp4v` | 首选录像编码；打开失败时源码会尝试 MJPG。 |
| `record_fps` | 跟随 `loop_rate`，默认 `15.0` | 录像文件写入帧率；不会把相机或识别速度强制变成该帧率。 |
| `record_prefix` | `vision` | 录像文件名前缀。 |
| `camera_pipeline` | 空字符串 | 自定义 GStreamer 采集管线；提供非空管线时，应自行保证其设备、格式和尺寸与后续处理一致。 |

例如，在已有 `vision_node` 节点内固定录像目录和编码：

```xml
<param name="record_video" value="true" />
<param name="record_directory" type="str" value="/home/orangepi/video" />
<param name="record_codec" type="str" value="MJPG" />
```

目前三份 launch 和共用视觉节点没有设置传感器曝光、模拟增益或白平衡的专用控制项。不能通过新增一个未被源码读取的 `exposure`、`analogue_gain` 或白平衡参数来假定其生效。相机采集 FPS、识别循环频率、录像文件 FPS 是三个不同设置。

### 9.12 查看配置与常见生效差异

启动对应节点后，可在香橙派上查看节点私有参数：

```bash
rosparam get /vision_node/camera_fps
rosparam get /vision_node/multi_target_min_confidence
rosparam get /control_node_offboard/vision_windows
rosparam get /control_node_offboard/vision_min_confidence
```

上述命令要求 ROS master 可连接。只由源码提供、未显式写入 launch 或参数服务器的默认值，可能无法通过 `rosparam get` 查询到；以源码读取点和启动日志进一步核对。

- 修改顶层 `min_confidence` 不会自动同步红蓝视觉输出门限或坐标处理门限。
- 主控制器 `target_class_confirm_frames=1` 与独立节点 `required_stable_frames=2` 是两套不同计数；独立节点当前未启动。
- 视觉巡查轮数看 `survey_max_cycles`，生成任务航线通过次数看 `attack_max_passes`。
- `attack_heading_tolerance_deg` 当前仅红、蓝 launch 提供；不能向未声明该 arg 的 PH launch 直接传同名启动参数。
- 节点的 `respawn="false"` 是 launch 节点属性；服务的 `RestartSec` 是 systemd 设置，两者不是 ROS 私有参数。
- 本节描述的是桌面归档版本；实际机载服务启动哪个文件、覆盖了什么参数，仍以香橙派上的运行配置为准。

