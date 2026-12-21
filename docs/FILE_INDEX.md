# 包内源码索引

现行程序均在 source_snapshot 下，文件保持原样。

## 图像靶标识别（PH）

全图 YOLOv8 / RKNN 推理，输出 12 类图像靶标的类别 ID 和像素偏差。

- 启动：launch/vision_ph.launch
- 视觉入口：scripts/vision_node_fullframe_yolov8_time_synced.py
- 主控制器：scripts/control_node_offboard_direct_mavlink_ph.py
- 识别依赖：scripts/vision_detector_fullframe_yolov8_multi.py
- 识别依赖：scripts/yolov8_rknn_detector.py
- 资产：scripts/task1_v4m_best.rknn

## 红色数字识别

提取红色底板与白色数字板，进行方向校正和数字模板匹配，输出两位数字 00–99。

- 启动：launch/vision.launch
- 视觉入口：scripts/vision_node_template_digits_square_triangle_time_synced.py
- 主控制器：scripts/control_node_offboard_direct_mavlink.py
- 识别依赖：scripts/vision_detector_template_digits_square_triangle.py
- 识别依赖：scripts/vision_detector_template_digits.py
- 识别依赖：scripts/template_digit_recognizer_square_triangle.py
- 识别依赖：scripts/template_digit_recognizer.py
- 资产：scripts/digit_templates/

## 蓝色数字识别

使用蓝色 HSV 掩膜提取底板，继承数字板提取、方向校正和模板识别，输出两位数字 00–99。当前入口为浅蓝配置。

- 启动：launch/vision_blue.launch
- 视觉入口：scripts/vision_node_template_digits_cyan_time_synced.py
- 主控制器：scripts/control_node_offboard_direct_mavlink.py
- 识别依赖：scripts/vision_node_template_digits_blue_common.py
- 识别依赖：scripts/vision_detector_template_digits_blue.py
- 识别依赖：scripts/vision_detector_template_digits.py
- 识别依赖：scripts/template_digit_recognizer_blue_square_triangle.py
- 识别依赖：scripts/template_digit_recognizer_square_triangle.py
- 识别依赖：scripts/template_digit_recognizer.py
- 资产：scripts/digit_templates/

## 共享及参考

- scripts/vision_node_time_synced.py：三套视觉入口共用的相机采集、帧时间、ROS 发布、录像和相机健康逻辑。
- scripts/pid.py：控制器与可选载荷节点使用的 PID 工具。
- scripts/payload_drop_node_ros1.py：保留的独立载荷决策节点，当前三个 launch 均通过 drop_decision_enabled=false 将其关闭。
- scripts/digit_templates/：红蓝数字共用模板，含 0.png–9.png 及 5_field_20261016.png。
- scripts/vision_node_template_digits_deepblue_time_synced.py：深蓝配置入口，仅作保留方案。
- deployment_reference/：原始启动脚本及服务参考，有已知入口与参数差异。
- historical/README_FIRST_original.md：原目录说明，作为历史背景保留。
