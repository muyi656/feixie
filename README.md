# feixiechada
飞协2026年备赛的程序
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
