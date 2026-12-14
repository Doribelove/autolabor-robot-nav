# Autolabor 一体化 Qt 操作台

ROS Noetic、Qt5 Widgets 与 `librviz` 构成的真车操作界面。界面本身不发布
`/cmd_vel`，底盘控制仍经过现有 GPS/FOD 安全仲裁链。

## 已集成功能

- 综合页同时显示内嵌 RViz、YOLO11 标注画面、GPS、双天线航向、局部坐标、
  导航状态和 GPS/视觉控制模式。
- 内嵌 RViz 工具栏包含 `2D Nav Goal`，固定发布到
  `/move_base_simple/goal`；Fixed Frame 为 `camera_init`。
- 可直接输入 WGS84 纬度、经度并发布到 `/gps/goal_fix`，也可填入当前位置或
  发送车头正前方 8 m 测试目标。
- 双天线 `/gps/heading` 在顶栏、综合页和 GPS 页实时显示；数值约定为
  `0°=北、90°=东`，从正北顺时针增加。
- 订阅 `/fod_camera/image_raw`、`/fod/debug/image` 和 `/fod/detections`，
  显示标注画面、类别、置信度、检测框、模型、推理耗时与消息频率。
- 调用海康相机运行时服务读取/设置连续自动或手工曝光、增益；可启停路面 ROI
  图像质量控制器。
- “启动相机控制回收”调用 `/fod_navigation_mode/set_fod_enabled`。GPS 模式下先
  进入等待，显示最终目标距离、清扫请求和有效 FOD 状态。距最终目标小于 10 米
  即升出液压杆 3 秒、放下机构，无需检测或相机在线；电机由用户用设备按键保持开启。没有有效 FOD 时按 GPS 回收，有有效 FOD
  才暂停保留的 GPS 路线、确认停车、切入标称 0.6 m/s 视觉回收。
  视觉完成后停车，等待手动恢复 GPS；`ABORT`/故障时保持停车。
- RabbitMQ 缓存目标确认/清空、取消导航、GPS 静态误差重置及 mode1 录包。
- ROS master 或任一可选模块缺失时，窗口仍可打开并显示离线状态。
- “清扫”页通过异步进程调用 `scripts/sweep_test.py --json`，支持设备地址、端口、
  启动、停止、状态查询和通信日志。顶栏显示清扫状态；进入页面每 5 秒查询，
  请求不并发，忙碌时的停止请求排队执行，与相机自动回收共用设备操作锁。
  2026-10-17 恢复自动回收联动：目标小于 10 米时升杆 3 秒并启动清扫，GPS 到达、视觉完成或退出时停止清扫并收杆 3 秒。
  自动回收接管已开启的电机时不会重复切换，周期结束仍负责关闭；上述 Qt 启停按钮仍是独立手动操作。
- “清扫 → 液压杆升降”提供“液压杆升出”“液压杆回收”，默认单次 2 秒，
  可选设备支持的 3 秒。结果单独显示，不覆盖清扫电机状态。控制器仅应答接收，
  不回传杆位置；界面不声称到位。每次操作只发一次指令，通信失败不自动重发。
  升降期间继续保持界面响应，停止清扫请求沿用原队列。手动清扫启停保持独立；
  相机自动回收固定升出/回收各 3 秒，不使用此处手动时长选择。命令及协议说明见
  [清扫快速验证](../../SweepDeviceControl/QUICK_TEST.md)。
- AGX 的 `fast_lio_indoor` 模式也提供视觉回收待命，无需 GNSS。退出/完成后返回
  导航待命，局部目标需重发；GNSS 模式保留原路线恢复。界面将内部 `GPS_ACTIVE`
  显示为“路径导航”，状态 topic 契约不变。
- ZED 已适配实际图像尺寸及光学坐标系，推理和回收共同使用
  `config/fod_zed_ground_roi.yaml` 的中间地面区域。海康曝光/增益控件仍仅供海康使用。

## 日志页的 FOD-102 完整录包

1. 在「日志」页点「开始完整录包」。顶栏和日志页显示「录制中」后再开始实验。
   切换到其他页面不会中断录制。日志页显示时长、大小和可复制的文件路径。
2. 点「停止完整录包」，等「保存中」变成「已保存」后再关机或拷贝文件。
   正常关闭 Qt 窗口也会先请求停止录制并等写入进程退出。录制异常时请保留目录和
   `recorder.log`，检查是否有未完成的 `.bag.active`。

默认保存到工作区的 `log/field_captures/YYYYMMDD_HHMMSS/bags/YYYYMMDD_HHMMSS.bag`。
文件名使用点击开始时的本机时间。同秒目录已存在时加上毫秒，旧文件保留。
每次单独建目录，保留本次的 `topics.txt` 和 `recorder.log`。设置 `BAG_DIR` 可指定录制根目录。

录制使用 [102 现场回收清单](config/fod102_recovery_topics.txt)，共 66 个订阅，
包含 ZED 压缩视频、YOLO、相机控制与回收复查、GPS、导航、底盘、平台消息、
RTK 质量、人员检测和综合页扇形标记。实际写入的话题取决于录制期间各节点发布的数据。
Qt 每次启动默认不录制，完整录包和测试页的 mode1 录包互斥。

## 102 转向自检

完整导航的 Qt 顶栏常驻显示前轮转角和自检状态。悬停或看「日志」页可查看
转角、速度指令、左右轮速和偏差。日志在提示变化以及连续 1 秒恢复正常读数时记录一次。
自检只读，不发送控制命令，不会暂停、取消或恢复任务。

| 顶栏提示 | 判断依据 |
| --- | --- |
| 反馈居中 / 反馈未回正 | 停车且无转向指令时，反馈偏离中位达到 3° 并持续同侧 2 秒，显示黄色。停车居中仅说明反馈角度小。 |
| 转向跟随 / 转向偏差大 | 行驶时，反馈与指令估算的转角相差至少 10° 且偏差方向连续 1.5 秒不变，显示红色，同时列出两个角度。 |
| 等待起步 / 静止转角不符 | 有行驶或预转指令，轮速很低时允许前轮先打方向，偏差达到 10° 并持续 2.5 秒提示核对。 |
| 核对遥控 / 行驶方向相反 | 自动速度为零但轮子持续转动 2.5 秒，或实际行驶方向和指令相反持续 1 秒。两种情况若前轮同侧偏转达到 15°，按持续 4 秒的「持续偏转」提示处理。 |
| 等待数据 / 数据异常 | 缺少新鲜有效数据时暂不判定。任一路超过 0.6 秒未更新会提示异常，恢复后重新计时。 |

输入为最终 `/cmd_vel` 及 `/m2_driver/` 下的 `wheel_angle`、`left_wheel_vel`、
`right_wheel_vel`。GUI 按 102 的 0.65 米轴距、28° 转角上限和 M2 驱动公式估算指令角，
前轮反馈弧度换算成角度，正值代表左偏。左右任一轮速绝对值达到 0.05 m/s 视为车轮在动。
这些阈值用于现场提示，无法单凭反馈区分遥控输入、传感器异常和转向机构故障。
核对转向时还需考虑遥控是否接管及车轮实际位置。

## 顶栏 GNSS 与 RabbitMQ

- GNSS 卡片的第一行状态来自接收机 GGA 位置解。绿色“RTK 固定解”对应 4，
  黄色“RTK 浮点解”对应 5，橙色“单点定位”和“差分定位”分别对应 1 和 2。
  质量码 0 显示红色“无定位”，即使上一条有效坐标仍在缓存中也会更新。
  航向卡显示双天线航向，两者独立。
- 下方显示参与解算的卫星数和差分龄期。GPS 页会列出 GGA 质量码和各项数值。
  差分龄期取接收机报文中的秒数，缺少数值显示 `--`。GPS 页的“消息年龄”单独表示
  最近一次收到定位消息距今的时间。
- 原定位节点从同一个串口读取 GNGGA / GPGGA，用 `std_msgs/String` 发布
  `/gps/gga_quality`。JSON 包含 `stamp`（ROS 秒）、`fix_quality`、`satellites` 和
  `differential_age_s`。未提供的值为 null。旧节点仅发布坐标时显示“RTK 未知”。
  报文校验失败、GGA 或坐标超过 2 秒未更新时会取消绿色固定解显示。
  这些提示不改变定位滤波、航向校验、导航或车辆控制。
- RabbitMQ 卡片优先使用 `/fod_platform/status`。102 连接成功后，根据 GPS 可用性、
  上报状态和最近 3 秒内的消息代理确认，分别显示“等定位”“待上报”或“上报中”。
  代理确认只代表消息已交给 RabbitMQ。连接中断和状态超过 5 秒未更新会单独显示。
  只有本次尚未收到平台状态时才显示旧版目标桥接的连接信息，并标明“旧桥接”。

## 综合页的相机视野与 FOD 点

- 青色扇形跟随车体，虚线表示左镜头朝向。按 `/fod_camera/camera_info` 的投影矩阵 P、
  图像尺寸和光学坐标系到 `base_link` 的 TF，把视野投影到平地并截取镜头周围 5 m。
  车体原点离地高度按当前安装取 0.25 m。当前左镜头在车体原点前方 0.96 m，
  离地约 0.32 m，水平视角约 101.4°，镜头正前方约 0.47 m 内的地面落在画面下缘之外。
- 金色圆环标出当前回收点，紫色数字为待收顺序，蓝色 P 表示预览。
  勾选“点库”可用小灰点显示已保存的坐标。相邻文字过近时会省略部分标签。
  下方从当前点、队首、预览点依次选取一处，显示相对镜头的平面距离和方位。
- GPS 点按导航的原点和航向偏移投影到 `camera_init`。缺少原点时不画 GPS 点，
  缺少镜头 TF 或有效内参时不画扇形。图像超过 1.5 s 未更新或尺寸不符时，扇形变灰。
- 内嵌 RViz 默认显示 `/fod_overview/markers`，原 GPS 点标记层默认关闭。
  这个图层只作观察。扇区内的地面可能被遮挡，目标的实际位置也可能偏离 GPS 坐标。
  识别结果请看相机画面。5 m 显示半径不改变减速、视觉接管或回收条件。

## 编译

```bash
cd /home/robot/robot_ws
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_WHITELIST_PACKAGES=''
source devel/setup.bash
```

显式清空 `CATKIN_WHITELIST_PACKAGES` 可避免 CMake 缓存停留在一次包级构建。

## 推荐：一条命令启动整套系统

```bash
cd /home/robot/robot_ws
./scripts/operator_all_in_one.sh 0.3 cruise
```

脚本先创建或复用 ROS master，再后台启动 GPS 导航，并立即启动相机与
YOLO11、102 平台通信和 Qt，导航初始化与界面启动并行。它强制
`NAV_START_RVIZ=false`，因此不会再出现独立 RViz 窗口。后台等待
`Robot bringup is running in gps mode.`；Qt 窗口打开不等于导航已经就绪。
如果 CAN、GNSS 或其他导航节点在此之前失败，Qt 以“降级操作台”方式继续
运行；离线项显示故障，导航与视觉行驶按钮保持原有就绪控制。
YOLO Python 环境缺失时也只跳过视觉侧，不阻止 Qt。关闭 Qt 或在启动终端按
`Ctrl+C` 会安全停止这条命令启动的整套进程；日志保存在
`log/operator_all_in_one_时间/`。

可选开关：

```bash
# 关闭可选的旧版目标桥接（默认关闭），保留 102 平台通信
OPERATOR_START_RABBITMQ=false ./scripts/operator_all_in_one.sh 0.3 cruise

# 不自动启动相机/YOLO（视觉页仍可连接外部已启动节点）
OPERATOR_START_VISION=false ./scripts/operator_all_in_one.sh 0.3 cruise

# 相机已由别处启动，只启动 YOLO 与图像质量侧
OPERATOR_START_CAMERA=false ./scripts/operator_all_in_one.sh 0.3 cruise
```

默认启用图像质量控制，实车当前入口使用曝光上限 `12000 μs`。可覆盖：

```bash
OPERATOR_IMAGE_QUALITY_CONTROL=false \
./scripts/operator_all_in_one.sh 0.3 cruise
```

## 保留的分终端启动方式

```bash
# 终端 1
NAV_START_RVIZ=false ./scripts/bringup.sh gps 0.3 cruise

# 终端 2
./scripts/operator_gui.sh

# 可选终端 3
source /opt/ros/noetic/setup.bash
source devel/setup.bash
./scripts/rabbitmq_gps_goal_bridge.py
```

相机和 YOLO 也可继续独立启动：

```bash
roslaunch autolabor_fod_vision hikrobot_fod_detection.launch \
  start_camera:=true \
  enable_image_quality_controller:=true \
  image_quality_exposure_max_us:=12000
```

无 OpenGL 的 CI/远程环境可禁用 RViz：

```bash
./scripts/operator_gui.sh enable_rviz:=false
```

若静态误差监视节点已由别处启动：

```bash
./scripts/operator_gui.sh start_gps_error_monitor:=false
```

## ZED 2 原生相机设置

2026-09-29 增加“视觉 → ZED 原生参数”页签，直接使用
`/zed2/zed_node/parameter_updates` 与 `/zed2/zed_node/set_parameters`。
完整入口按 `OPERATOR_CAMERA_DRIVER` 自动选中相应页签。独立 Qt 可传入
`camera_driver:=zed` 或 `camera_driver:=hikrobot`。

先“读取 ZED 参数”，再调整自动曝光/增益、手动档位、白平衡、亮度、对比度、
饱和度、锐度、伽马及深度过滤参数，最后点击“应用 ZED 参数”。ZED 2 曝光和
增益的手动值均为 0～100；色温 28～65 对应 2800～6500 K。自动模式下所显示的
手动档位不是相机实时自动曝光读数。“恢复自动曝光与白平衡”只设置自动开关。
操作在后台执行；参数服务不可用时显示原因，不影响导航入口。

更完整的成像、GPU 与 TensorRT 配置见工作区 [ZED_PERFORMANCE.md](../../../ZED_PERFORMANCE.md)。

## 操作约束

- GPS 目标按钮要求 ROS、GPS 原点、2 秒内的 `/gps/odom` 与
  `/move_base/status`、`/gps/goal_fix` 订阅者均就绪；视觉模式中 GPS 处于
  休眠，界面会禁用这些入口。
- `2D Nav Goal` 属于局部地图人工目标，不是 WGS84 目标；GPS 经纬度必须使用
  综合页输入框。视觉模式期间出现的 move_base 目标会由安全仲裁器取消。
- GPS 模式可在远处或暂无检测时提前点击“启动相机控制回收”。进入等待后，
  “取消相机回收 / 恢复导航”取消本次请求；已启动机构则停止清扫并回收液压杆 3 秒，不打断
  GPS 导航。每次开启只执行一次回收；无 FOD 时按 GPS 到达完成回收。
  原六类中置信度至少 0.30 的新鲜检测才算有效目标，低分预览框不会触发。
  室内模式仍要求相机/检测就绪且至少有一个目标，然后直接切换，不使用 10 米条件。
- 不要从 Qt 外直接调用 `/fod_visual_servo/set_enabled`；联动运行只使用
  `/fod_navigation_mode/set_fod_enabled`。
- 图像质量控制器运行时会持续调整曝光/增益，可能覆盖手工相机参数。需要固定
  手工值时，先点击“停用并恢复相机自动”，再应用曝光/增益。

RabbitMQ 按钮调用：

- `/rabbitmq_bridge/publish_latest`（`std_srvs/Trigger`）
- `/rabbitmq_bridge/clear_latest`（`std_srvs/Trigger`）


2026-11-03：独立相机回收与下半画面识别
Qt 综合页和视觉页新增“独立相机回收”模块，点击“一键启动相机直接回收”。
不需要 GPS 目标，也不等待距 GPS 点 10 米；暂停既有路线、确认停车后，
升杆 3 秒并启动清扫，按现有稳定帧/深度规则锁定最近一个有效地面 FOD。
只识别下半画面，上半 50% 不送入 YOLO；超过 10 米深度的目标及车体自身排除规则保留。
视觉速度 0.6 m/s；目标进入回收区并消失后用现有里程计执行一次 0.8 米穿越。
随后停清扫、收杆 3 秒，默认倒退 1.5 米并停车复查 1 秒（2026-11-04 更新）；
同一 FOD 连续至少 5 个不同帧且持续至少 0.3 秒才计残留，1～4 帧闪检不判失败。
若还有其他稳定 FOD 在复查区，会如实显示存在残留，不会因只回收一个就宣称全部清空。
此模式不记录/下发 FOD GPS 替代终点，不使用旧目标的 0.3 米匹配圈。
原 GPS 配合回收按钮、10 米启动范围及其目标匹配/丢失续接流程保持原义。

停止：点击“停止回收并保持停车”，停视觉、停清扫并收杆，GPS 旧路线保持暂停。
完成或停止后可直接再次点击直接回收；明确点击原“恢复导航”才恢复旧路线。
不新增速度发布者，仍走原控制仲裁；现有急停、里程计、雷达、地图禁区检查均保留。
无需 GPS 目标不等于绕过已启用地图的定位/禁区限制。

单独打开相机操作窗口（完整导航和相机已运行时）：
cd /home/slam/robot_ws_agx
./scripts/camera_direct_recovery.sh
只打开窗口不会使能运动。关闭该独立窗口不会停止导航或正在执行的回收；停止请用停止按钮。
服务：/fod_navigation_mode/set_direct_fod_enabled，std_srvs/SetBool；true 开始，false 停止并保持停车。
状态：/fod_navigation_mode/status 的 direct_recovery / direct_recovery_supported。
软件验证与实车回收分开记录；本次开发不触发实验录包。
