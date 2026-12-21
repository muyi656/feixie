# 三套程序交接 从这里开始

归档日期：2026-12-21（Asia/Shanghai）

本包保存当前 Windows 工作区中的图像靶标、红色数字、蓝色数字三套程序及其共享依赖、模型、模板和说明。它是源码交接快照，不是香橙派在线部署状态导出。

## 当前进度要先说明

用户最近明确要求按“只能进行固定航线飞行”的进度描述项目。当前源码还含有定位、生成投放航线和载荷控制，三个 launch 的 attack_enabled 与 payload_bridge_enabled 默认均为 true。应分别描述“用户确认进度”“源码具有的功能”“实际启动参数”，不能据源码存在功能就写成已经完成实机验证。

## 三套入口

| 方案 | 启动文件 | 视觉入口 | 控制器 |
| --- | --- | --- | --- |
| 图像靶标识别（PH） | [launch/vision_ph.launch](source_snapshot/launch/vision_ph.launch) | vision_node_fullframe_yolov8_time_synced.py | control_node_offboard_direct_mavlink_ph.py |
| 红色数字识别 | [launch/vision.launch](source_snapshot/launch/vision.launch) | vision_node_template_digits_square_triangle_time_synced.py | control_node_offboard_direct_mavlink.py |
| 蓝色数字识别 | [launch/vision_blue.launch](source_snapshot/launch/vision_blue.launch) | vision_node_template_digits_cyan_time_synced.py | control_node_offboard_direct_mavlink.py |

所有 Python 文件都在 source_snapshot/scripts。三套 launch 是替代入口，不是三个同时访问同一相机和飞控的服务。

## 最短阅读顺序

1. 阅读本文件和 [新聊天提示](NEW_CHAT_PROMPT.txt)。
2. 阅读 [三套程序交接说明](docs/三套程序交接说明.md)，也可打开同目录 Word 版本。
3. 读取所选 launch 中实际的 node type，再读取视觉封装、检测器与识别器。
4. 读取共用 vision_node_time_synced.py 和对应主控制器。
5. 对照 [完整默认参数](audit/launch_defaults.json)、[依赖映射](audit/dependency_map.json) 和 [文件索引](docs/FILE_INDEX.md)。

## 最容易混淆的地方

- “图像方案”是 PH 的全图 RKNN 12 类目标推理；红蓝方案识别 00–99 两位数字，使用模板而非训练权重。
- 当前 vision.launch 是红色数字，vision_blue.launch 是浅蓝数字。深蓝入口脚本被保留，但没有专用 launch。
- 红蓝共用数字控制器和模板基础代码；PH 使用独立控制器，目标类别选择规则不同。
- 红蓝 launch 显式将航向容差设为 180°；PH launch 未传此参数，PH 控制器代码默认 20°。
- 包内模型为 task1_v4m_best.rknn；数字模板为 0.png–9.png 和 5_field_20261016.png。
- 未找到 package.xml、CMakeLists.txt、msg/VisionError.msg，需要沿用现有 vision_uav ROS 工程与已生成消息。
- deployment_reference 原样保留，其默认 vision_fullframe_rknn.launch 在本包中不存在，且脚本固定传 model_path。它不是已经修复的三方案通用启动器。
- 所有控制节点 respawn=false 且未设置 required=true；不能只凭 service 的 Restart=always 推断控制器退出后会重启。
- historical/README_FIRST_original.md 是旧说明，其中入口颜色、窗口等部分内容过时，不能代替实际 launch。

## 文件边界和检查

运行源码、模型与模板均从原目录按字节复制。没有更改源码、启动默认值、模型或模板，也未启动任何实机控制程序。已做 Python AST 语法解析、launch XML 解析、节点入口存在性检查和原文件 SHA-256 比对。Windows 静态检查不能替代 ROS / RKNN / 摄像头 / 飞控实机验证。

解压后可在包根目录运行 `python audit/verify_bundle.py` 检查包内清单。完整来源路径、大小和校验值见 audit/file_manifest.json。
