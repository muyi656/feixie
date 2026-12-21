# CUADC 固定翼无人机侦察与打击项目交接说明

更新时间：2026-10-10（Asia/Shanghai）

## 1. 新对话从这里开始

本目录是当前可继续开发的代码快照。新对话中请先上传整个压缩包，并告诉助手：

> 请先完整阅读 `README_FIRST.md`，再检查 `scripts` 与 `launch` 中的当前代码。它们是现行版本。后续修改必须以这些文件为基础，不要重新使用早期输出目录中的旧控制程序。

当前桌面版本已经合并了新的“两轮攻击”逻辑，但侦察流程已按最后要求回退为旧方案。不要把这两类修改混淆。

包内另外保留了用户指定的 `alternate_versions/single_pass_two_attack_passes_20261004`。它是“四个视觉窗口、只侦察一圈”的替代版本，不是当前桌面现行基线。只有明确决定恢复该任务流程时才使用它。

## 2. 项目背景

项目用于 CUADC 固定翼无人机侦察与打击比赛。主要任务是：

1. 固定翼按照 QGC/PX4 航点起飞和巡航。
2. 在指定航段开启下视视觉识别。
3. 识别数字靶标或任务目标，结合图像目标位置与同一时刻的飞控姿态/GPS进行地理坐标解算。
4. 侦察结束后选择目标，生成攻击进入点、目标点和退出点。
5. 攻击阶段视觉只负责横向对准；投弹由实时高度、地速和目标航线方向上的剩余距离决定。
6. 投弹后恢复原任务，并将降落交还 PX4 原任务流程。

数字靶标为两位数 `00–99`，数字区域约 `60 cm × 30 cm`。曾使用红色或蓝色的五边形/“正方形加等腰直角三角形”底板。为适应后一种外形，纯算法方向校正使用正方形与三角形的几何关系，而不再依赖“最小内角方向”。

## 3. 当前硬件与软件环境

- 机载计算机：Orange Pi 5，16 GB。
- 飞控：CUAV PX4 CUAV 7 Nano，通过串口和直接 MAVLink 通信。
- 中间件：ROS1。
- 摄像头：OV13855，接 Orange Pi CAM2。
- 当前视频设备：`/dev/video11`。
- 采集后端：GStreamer，`NV12`，`1920×1080 @ 30 FPS`。
- 摄像头安装方向：垂直向下，`camera_mount_down_deg=90.0`。
- 标称水平视场角：80°。
- 当前临时内参：`fx=1144.1`、`fy=1144.1`。这只是按 80°视场角推算的针孔参数，不是正式标定结果。
- 纯算法运行依赖：Python 3、ROS1、OpenCV、NumPy。
- RKNN 方案还依赖 RKNNLite 环境和包内的 `task1_v4m_best.rknn`。

## 4. 两套现行入口

### 4.1 纯算法数字识别

- 启动文件：`launch/vision.launch`
- 控制程序：`scripts/control_node_offboard_direct_mavlink.py`
- 视觉入口：`scripts/vision_node_template_digits_cyan_time_synced.py`
- 识别器：`template_digit_recognizer*.py`、`vision_detector_template_digits*.py`
- 模板：`scripts/digit_templates/0.png` 至 `9.png`

此方案不依赖训练模型，通过颜色区域、靶板几何、透视校正、二值化和数字模板匹配识别 `00–99`。

当前入口按浅蓝色五边形配置：HSV 为 `H=80..120、S>=45、V>=35`，
白色数字板使用较严格的饱和度上限并根据靶板局部亮度自适应调整亮度门限，
用于兼容强光下变白的浅蓝布以及阴影/阴天下较暗的数字板。

### 4.2 全图 RKNN 检测

- 启动文件：`launch/vision_ph.launch`
- 控制程序：`scripts/control_node_offboard_direct_mavlink_ph.py`
- 视觉入口：`scripts/vision_node_fullframe_yolov8_time_synced.py`
- 推理封装：`vision_detector_fullframe_yolov8_multi.py`、`yolov8_rknn_detector.py`
- 模型：`scripts/task1_v4m_best.rknn`

当前 PH 模型是 12 类任务目标模型，类别为：`machine_gunner`、`rocketeer`、`multirotor`、`fixed_wing`、`truck`、`air_defense`、`tank`、`helicopter`、`fighter`、`transport`、`recon`、`bomber`。

## 5. 当前侦察流程（2026-10-05 最终状态）

这部分已经从“四段单圈侦察”回退到桌面文件原来的流程：

- 默认视觉窗口：`[[4,5],[10,11]]`。
- 第一圈有效目标不足 `attack_required_classes=3` 时，回到第一段视觉窗口之前的导航航点，再侦察一圈。
- 最大侦察圈数：2。
- 两圈的有效样本会累计。
- 视觉窗口是 launch 参数，可在启动时覆盖，不写死在 Python 中。
- 零目标兜底中心点由视觉窗口的四个唯一端点自动得到。按默认窗口即航点 `4、5、10、11` 的多边形中心，不再固定使用 `8、9、12、13`。

标准数字版本的目标选择规则：

- 有效类别不少于 3 个：按类别数字排序后选择中位数。
- 最终只有 2 个：选择最接近 50 的数字。
- 最终只有 1 个：选择该目标。
- 最终为 0 个：使用视觉窗口四个端点的中心。

PH 版本的目标选择规则：

- 有有效类别时选择类别 ID 最大的目标。
- 最终为 0 个时使用视觉窗口四个端点的中心。

注意：当前控制程序的零目标兜底实现要求视觉窗口恰好形成四个唯一端点。若改变 `vision_windows`，必须保持这一条件或同时调整代码。

## 6. 图像与飞控数据时间同步

当前系统不是用“收到识别消息时的最新 GPS”直接解算，而是按图像帧时间匹配飞控数据：

- 视觉节点给每帧分配时间戳和帧号。
- 控制节点保存 PX4 的位置、相对高度、AMSL 高度、航向/姿态等历史数据。
- 通过双向 MAVLink `TIMESYNC` 建立 Orange Pi 与 PX4 时钟对应关系。
- 默认要求最近窗口中至少 5 个有效双向 `TIMESYNC` 样本。
- 图像时刻与匹配姿态的最大允许间隔默认为 `0.20 s`。
- 数字类别、置信度、`dx/dy`、目标框尺寸都来自同一张图像；GPS 解算使用与该图像时间匹配的飞控姿态和位置。

启动日志中应看到类似：

```text
MAVLink TIMESYNC ready: samples=5 ...
SURVEY SYNC class=... gps=(...) frame=... pose_gap=... sample=...
```

## 7. 当前识别与坐标样本参数

两个 launch 当前主要参数为：

- 红色模板匹配分差：`template_min_match_margin=0.012`。
- 视觉输出置信度：`0.48`。
- `target_class_confirm_frames=1`，单帧识别结果即可进入目标记录。
- `target_min_samples=1`，当前一个有效 GPS 样本即可形成候选目标。
- 同一类别样本聚类半径：`8 m`。
- 攻击相对高度：`15 m`。

数字模板目录支持保留原始 `N.png` 的同时加载 `N_*.png` 现场字体补充模板。当前新增的 `5_field_20261016.png` 来自 2026-10-16 红色 `50` 靶标实拍视频，用于增强 `5/8` 区分。

这些是当前文件的真实值。此前讨论过“两帧”或“两个 GPS 样本”等配置，但没有保留在本次最终桌面 launch 中。以后若调整，应同时检查两个 launch 文件，避免 launch 覆盖 Python 默认值。

## 8. 高度坐标处理

QGC 中的任务航点仍可使用相对 Home 高度。控制程序会：

1. 同时读取 `GLOBAL_POSITION_INT.alt`（AMSL）和 `relative_alt`。
2. 在起飞后锁定用于 OFFBOARD 的 Home AMSL 基准。
3. 将所有相对高度任务点先换算成 AMSL。
4. 统一用 `MAV_FRAME_GLOBAL_INT` 向 PX4发送绝对 AMSL 目标。
5. 在进入 OFFBOARD 前检查所有航点高度是否能安全换算。

这样做是为了避免 PX4 全局 OFFBOARD 相对高度和本地 EKF 原点/Home 基准不一致时出现整体高度偏差。日志中应检查 `Altitude datum ... resolved_relative ... resolved_amsl ...` 和 `TAKEOFF-to-OFFBOARD altitude check ...`。

## 9. 当前攻击与投弹逻辑

2026-10-04 新增的攻击逻辑仍保留：

- 攻击进入点到目标的距离：`60 m`。
- 最多攻击两轮：`attack_max_passes=2`。
- 第一轮允许的最大横向偏差：`7 m`。
- 第一轮飞过目标后 `20 m` 仍没有形成投弹请求，则返回同一进入点进行第二轮。
- 第二轮最大横向偏差放宽到 `15 m`。
- 第二轮仍未投弹则退出攻击流程，不进行第三轮。
- 如果第一轮已经发出投弹请求，即使执行器确认尚未返回，也不会自动再投一次，以避免重复释放。

投弹距离按实时弹道计算：

```text
下落时间 = sqrt(2 × 相对高度 / 9.80665)
基础提前距离 = 地速 × 下落时间 × ballistic_distance_scale
最终提前距离 = 基础提前距离 + ballistic_release_lead
```

当前 `ballistic_release_lead=3.0 m`，正值表示再提前 3 米释放。

关键修正：投弹门限使用“沿攻击航线到目标的剩余距离”，不再使用飞机到目标的径向直线距离。旧的径向判断在横向偏差较大时会导致明显晚投。

攻击阶段视觉只负责横向修正。投弹触发依赖：

- 飞机仍在目标前方；
- 航线方向上的剩余距离小于等于弹道提前距离；
- 当前横向偏差不超过本轮限制；
- 投弹授权、飞控状态、载荷状态和遥测均有效。

日志应出现：

```text
ATTACK PASS 1/2
BALLISTIC pass=1/2 ... along_remaining=... cross=.../7.0m
NO DROP - RETRY PASS 2/2
BALLISTIC pass=2/2 ... cross=.../15.0m
BALLISTIC RELEASE TRIGGERED ...
```

## 10. QGC 输出

周期性“全部目标汇总”已经简化为只显示识别到的数字/类别列表，例如 `35,86,90`，不再使用旧的 `VALID 3 MEDIAN 86: ...` 格式。

但其他状态消息仍保留说明文字：一个目标刚通过 GPS 样本筛选时仍会发送 `TARGET 35 VALID 纬度 经度`，侦察重试、TIMESYNC、目标选择、攻击轮次、投弹触发和退出原因也会发送各自的状态文字。若以后要求 QGC 上所有识别消息都只保留数字，还需要继续修改这些一次性状态消息。

## 11. 文件目录与作用

```text
CUADC_handoff_20261005/
├─ README_FIRST.md
├─ scripts/
│  ├─ control_node_offboard_direct_mavlink.py
│  ├─ control_node_offboard_direct_mavlink_ph.py
│  ├─ vision_node_time_synced.py
│  ├─ vision_node_template_digits_square_triangle_time_synced.py
│  ├─ vision_node_fullframe_yolov8_time_synced.py
│  ├─ template_digit_recognizer*.py
│  ├─ vision_detector_template_digits*.py
│  ├─ vision_detector_fullframe_yolov8_multi.py
│  ├─ yolov8_rknn_detector.py
│  ├─ payload_drop_node_ros1.py
│  ├─ pid.py
│  ├─ task1_v4m_best.rknn
│  └─ digit_templates/0.png ... 9.png
├─ launch/
│  ├─ vision.launch
│  └─ vision_ph.launch
├─ alternate_versions/
│  └─ single_pass_two_attack_passes_20261004/
│     ├─ control_node_offboard_direct_mavlink_single_pass_two_attack.py
│     ├─ control_node_offboard_direct_mavlink_ph_single_pass_two_attack.py
│     ├─ vision_single_pass_two_attack.launch
│     └─ vision_ph_single_pass_two_attack.launch
└─ deployment_reference/
   ├─ mission.service
   └─ start_uav_ov13855.sh
```

`deployment_reference` 中的文件只是已知可用结构的参考。复制到新 Orange Pi 前，必须检查其中的用户名、工作空间路径、ROS 环境路径、launch 文件名和串口/摄像头设备路径。

## 12. 部署到 Orange Pi 5

建议目录：

```text
/home/orangepi/yolo_ws/src/vision_uav/scripts/
/home/orangepi/yolo_ws/src/vision_uav/launch/
```

将 `scripts` 下的文件复制到脚本目录，将两个 launch 复制到 launch 目录。若使用自启动服务，再将 `deployment_reference/start_uav_ov13855.sh` 复制到 service 的 `ExecStart` 所指向的位置。然后执行：

```bash
chmod +x /home/orangepi/yolo_ws/src/vision_uav/scripts/*.py
chmod +x /home/orangepi/yolo_ws/src/vision_uav/scripts/start_uav_ov13855.sh
```

纯算法版本：

```bash
roslaunch vision_uav vision.launch
```

RKNN 版本：

```bash
roslaunch vision_uav vision_ph.launch
```

如果 systemd 已经启动视觉节点，不要再启动第二个会打开同一摄像头的视觉节点。可使用：

```bash
roslaunch vision_uav vision.launch start_vision:=false
```

查看摄像头是否就绪：

```bash
rostopic echo -n 1 /vision/camera_ready
```

期望输出：

```text
data: True
```

## 13. 自启动服务参考

安装前先核对 `deployment_reference/mission.service` 的 `ExecStart`，以及 `start_uav_ov13855.sh` 是否确实位于对应路径并具有执行权限。常用操作：

```bash
sudo install -m 0644 mission.service /etc/systemd/system/mission.service
sudo systemctl daemon-reload
sudo systemctl enable mission.service
sudo systemctl restart mission.service
sudo journalctl -u mission.service -f
```

若出现 `status=203/EXEC`：

- `No such file or directory` 表示 `ExecStart` 路径错误、脚本换行格式错误或解释器不存在。
- `Permission denied` 表示脚本没有执行权限，可执行 `chmod +x`。

## 14. 已知风险与下一步验证

1. 必须先进行无弹/假负载地面测试和 SITL/HITL，再进行实弹飞行。
2. OV13855 的 `fx/fy=1144.1` 是按标称 80°计算值，应使用棋盘格正式标定，并同步更新两个 launch。
3. 当前 `target_class_confirm_frames=1`、`target_min_samples=1` 均允许单帧结果进入目标候选；比赛前应继续按实拍视频评估漏检率和误识别率。
4. 第一轮横向限制 7 米可能使投弹取消率上升，应确认 60 米进入段是否足以收敛。
5. 必须确认载荷执行器映射、保险值和释放值，防止重复或误释放。
6. 启动时确认只有一个进程占用摄像头。历史上 `/dev/video0` USB 相机出现过供电/线缆导致的 `error -71`；当前 OV13855 CSI 方案使用 `/dev/video11`，问题性质不同。
7. 飞行前检查日志中 Home AMSL 已锁定、所有航点 AMSL 换算正常、TIMESYNC 已就绪。
8. 更换任务航点时，先确认视觉窗口四个端点存在于 PX4 任务中，并满足当前零目标兜底代码的四端点要求。

## 15. 本次交接包相对旧版本的关键变更

- 保留图像—飞控时间同步、历史姿态匹配和 GPS 解算。
- 保留 OV13855 CAM2、GStreamer `/dev/video11`、垂直下视和 80°标称视场角配置。
- 保留 Home 相对任务高度转 AMSL 后统一发送的高度修正。
- 保留 3 米额外投弹提前量。
- 攻击进入距离改为 60 米。
- 新增最多两轮攻击：第一轮 7 米横偏限制，第二轮 15 米。
- 投弹门限由径向距离改为航线方向剩余距离。
- 侦察流程最终回退为视觉窗口 `4–5、10–11`，最多两圈，零目标取四个视觉端点中心。

本目录中的两个控制程序来自 2026-10-05 桌面最终文件；两个 launch 也来自同一桌面快照。它们应作为下一次对话和下一轮修改的唯一基线。

## 16. 附带的单圈四窗口替代版本

按用户要求，原目录 `single_pass_two_attack_passes_20261004` 也已完整保存到：

```text
alternate_versions/single_pass_two_attack_passes_20261004/
```

该版本包含两套控制程序和两个配套 launch，不包含无用的 `__pycache__`。它与当前根目录基线的主要区别是：

- 视觉窗口：`[[4,5],[8,9],[12,13],[16,17]]`。
- `survey_retry_enabled=false`，只侦察一圈。
- `survey_max_cycles=1`。
- 零目标时使用航点 `8、9、12、13` 的中心。
- 保留 60 米攻击进入距离。
- 保留最多两轮攻击：第一轮横向限制 7 米，第二轮 15 米。
- 保留沿攻击航线剩余距离投弹判断。

该替代版本的控制程序要求 launch 同时提供 `vision_windows` 和 `survey_fallback_center_seqs`。使用时必须成套使用同目录下的控制程序与 launch，不要把替代控制程序与根目录的现行 launch 混用，否则侦察窗口、重试行为或零目标兜底参数可能不一致。
