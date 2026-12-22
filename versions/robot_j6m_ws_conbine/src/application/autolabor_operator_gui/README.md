# Autolabor 室内 FAST-LIO Qt 操作台

ROS Noetic、Qt5 Widgets 与 `librviz` 构成的双机真车操作界面。当前版本采用
FAST-LIO 增量定位或固定三维地图定位，不接入 GNSS、WGS84 目标或
RabbitMQ。界面本身从不发布 `/cmd_vel`。

2026-09-07 闪退修复：业务订阅使用独立 ROS 回调队列，后台线程不再消费 RViz 的
GUI 更新队列。一个进程只创建一次原生 RViz 渲染窗口；ROS master 恢复时重新注册
现有 topic 并恢复输入连接，不删除重建 Ogre 上下文。地图自动重订阅和实际尺寸
READY 判定保留。Qt 事件同步写入 `gui.log`，优化构建保留调试符号。
详见工作区根目录 `QT_CRASH_FIX_20260907.md`。

## 已集成功能

- 顶栏显示 ROS、CAN、FAST-LIO、注册点云、IMU、避障雷达、move_base、控制模式、
  ZED、可切换视觉模型和录包状态。
- “AI语音控制”页提供本次运行独立的语音输入、云端语义解析和 AI 控制三道确认授权。
  NVIDIA 本机使用 Whisper `large-v3`，既保留“开始录音/停止并识别”的手动模式，也提供
  需单独确认的智能连续监听、自动断句模式；原始音频不上传云端。解析授权开启时，智能
  语音会把每句识别文字依次发给云端；只有控制授权同时开启时才允许执行 MCP 工具。页面
  显示监听状态、识别/待处理句数、云端往返延迟、完整分解表、逐步执行状态和最终结果。
  Qt 心跳丢失会自动撤销授权、停止监听并取消 AI 剩余步骤。
- FAST-LIO 页给出 0–100 健康分、明确的异常依据以及以下原始指标：
  - `/Odometry` 数据年龄和频率；
  - `/cloud_registered_body` 数据年龄、频率和点数；
  - `/livox/imu` 数据年龄、频率和数值合法性；
  - `camera_init -> base_link` TF 连通性；
  - 位姿四元数、内部位置/yaw 协方差、近 2 秒单帧位姿跳变；
  - 车辆静止至少 5 秒后的窗口最大漂移。
- 综合页输入 `Δ前向 / Δ左向 / ΔYaw`。点击发送后，以当前车体姿态换算成里程计
  固定坐标系下的 `geometry_msgs/PoseStamped`，发布到 `/move_base_simple/goal`。
- 地图模式下 RViz 的 Fixed Frame 为 `map`；`2D Pose Estimate` 为 FAST-LIO
  固定地图匹配提供近似初值，`2D Nav Goal` 发布 `/move_base_simple/goal`。综合页在
  `/map` 到达后自动显示整张地图，并提供中文“显示整张地图/设置初始位姿”入口；
  初始位姿前视角不跟随尚未接入 `map` 的 `base_link`。若窗口初始化时漏接锁存地图，
  GUI 会自动重订阅，并在 MapDisplay 的宽、高和分辨率真实匹配后通过锁存话题
  `/autolabor_operator_gui/map_display_status` 报告 `READY`。
- 初始位姿工具退出并且 ICP 达到 `LOCALIZED` 后，综合页自动进入“③ 跟随车辆”视角；
  Fixed Frame 仍为 `map`，TopDownOrtho 的 Target Frame 改为 `base_link`，方便持续观察
  20 m × 20 m 局部代价地图和实时点云。“① 显示整张地图”可随时返回全图。
- 综合页“④ 显示静态三维先验”按需订阅
  `/fast_lio_localization/prior_map` 并切换为可旋转的 Orbit 视角；再次点击恢复二维全图。
  该显示默认关闭，因此无图模式和现有二维导航基线不变，也不会默认跨机拉取先验 PCD。
- `/fast_lio_localization/aligned_scan` 作为动态匹配点云显示；静态先验 PCD 与动态点云在
  名称上明确区分，避免把锁存先验误判成“局部点云停止更新”。
- 无图建图模式下，综合页提供默认关闭的“显示历史点云图”。开启后 RViz 按需订阅
  `/static_mapping/history_cloud`：建图节点最多 `1 Hz` 发布当前完整的持久体素快照，内容与
  最终 `map.pcd` 共用观测门槛和体素均值；关闭后节点不再生成预览快照。它不会改变原有
  “录入静态地图/结束静态地图录入”脚本、二维融合或保存逻辑。
- 综合页和清扫页都以亮绿色二维矩形显示
  `/move_base/local_costmap/footprint`。该轮廓直接来自 move_base 当前 costmap：
  含前部清扫装置的实际车体为 `1.74 × 0.70 m`，叠加 `0.10 m` footprint padding 后，实际显示并参与
  避障的安全外框约为 `1.94 × 0.90 m`；它随 `base_link` 位姿持续移动，不依赖 URDF。
  静态地图模式要在人工初始位姿以及新鲜里程计/TF 共同建立 `map -> base_link` 后才显示
  车框；无数据流启动时暂不显示属于正常状态。
- 综合页和清扫页默认显示透明度 `0.55` 的
  `/move_base/global_costmap/costmap`，其上再以 `0.90` 高对比前景层显示车辆周围
  `20 m × 20 m` 的 `/move_base/local_costmap/costmap`。综合页“⑤ 显示/隐藏全局代价图”
  可直接切换全局层，侧栏同步显示 topic 尺寸、分辨率和消息年龄。
- 带地图启动时，综合页侧栏在全局定位状态新鲜且 `map -> base_link` 可用后显示车辆的
  map 系 `X/Y/Yaw`；定位未完成、状态过期或 TF 断开时显示等待原因，不以局部里程计值
  冒充全局坐标。
- 清扫页默认使用 `1.00 m` 有效宽度和 `15%` 重叠（车道中心距 `0.85 m`），显示
  覆盖导航状态、路线约束、VCU/TEB 运动学核对、完整障碍感知状态及去重后的覆盖面积
  估算；“底盘执行门”会显示 VCU 急停或 TCU/左右 ECU 故障并禁用启动/恢复。地图保留
  最近 `120` 个 `/Odometry` 位姿，白色侧栏同时显示当前全局/里程计
  位姿和最近 `10 s` 的样本数、累计距离与数据年龄。`SWEEPING`
  只显示为“覆盖路线执行中”；V1 未接入主刷、边刷、风机或喷淋状态，界面不会据此
  推断实体清扫机构已经工作。
- 清扫页“规划参数”的全部 11 项值每次修改都立即写入当前用户的 `QSettings`，并在
  400 ms 防抖后通过 `/coverage/set_planning_defaults` 事务性更新 J6M TEB、覆盖管理器和
  当前 release 的 `coverage.yaml`。J6M 未确认前禁止确认区域或启动清扫；重连后 Qt 会把
  QSettings 再次下发。默认线加速度为 `1.00 m/s²`、重规划间隔为 `1.0 s`。速度、倒车
  许可、角速度和加速度供普通点到点、首线/跨区入场和覆盖任务共用。
  “恢复默认参数”从 J6M 的只读 `coverage_factory_defaults.yaml` 恢复整组出厂值，只有服务
  成功后才更新 Qt 控件和 QSettings。
  界面会用新鲜的 NVIDIA 看门狗状态核对实时线速度与角速度硬上限，超限时
  禁止确认区域、单区启动和队列启动，并显示明确原因。
- 执行架构显式区分：普通导航、每个区域首条清扫线和跨区域后的新首线使用一个 Navfn +
  TEB action；只有同一区域线间转场从实时位姿直接 Hybrid A* 到下一入口，并按 cusp 拆为
  固定档位 action 后交给 TEB 闭环跟踪；清扫直线使用强制路径 + TEB。安全 mux 不计算
  跟踪速度，只有在许可、指令新鲜度、档位与曲率均有效时才转发 TEB 输出。管理器只有在
  M2 `/odom` 确认零速后才提交下一档位。若路径失效，
  后端精确取消当前 generation 并从实时位姿重算。扫掠直线仍禁止倒车。
- 两个地图页都显示路线图例：青色覆盖条带、橙色完整 Hybrid A* 转场、蓝色当前全局
  参考路线、红色当前 TEB 局部轨迹、绿色覆盖执行记录。Hybrid 阶段蓝/红线只作诊断，
  橙线来自锁存的
  `/coverage/hybrid_transition_path`，可直接检查倒车段、换档点及最终清扫线入口；临时路线
  只在活动目标期间启用，任务结束后清空缓存，不显示可能穿过障碍物的直线连接预览。
- 清扫页在轨迹生成、已就绪、启动准备和活动执行阶段均提供对应的取消入口。取消或任一
  任务终态会清除区域、计划/实走轨迹和本地计划 ID，随后可直接再次框定；规划请求使用
  UI 代际号，迟到的异步结果不会把已取消的草稿或计划重新写回界面。框定过程中切换页签
  再返回时会恢复 `PublishPoint` 工具。
- 覆盖轨迹生成成功后可将多边形“保存为已知清扫区”；名称支持中文和英文。同一张实际
  `/map` 的记录保存到对应
  `global_maps/map_sets/<map-set>/coverage_regions/<source_mode>/regions.json`。map-set 实际
  目录负责严格隔离，后端完整 SHA-256 和来源模式负责内容复核；不同 map-set 即使摘要
  相同也不共用记录。文件不保存轨迹、速度、plan ID 或自动运动状态。
- “选择已保存区域 / 管理队列”支持载入草稿、排队、调整顺序、移除和删除。队列一次
  下发 J6M 后冻结；完成或部分完成自动继续，失败停止，并分别提供“跳过当前区域”和
  “取消全部队列清扫”。Qt 在发送前生成 `coverage-batch-<32hex>`；响应丢失或迟到时按
  此 ID 调用 `/coverage/cancel_batch` 建立 tombstone/精确取消，不会用“当前批次”猜测。
  所有会改变区域库、队列或运动状态的入口都会再次确认。
- “开始录包”只记录相关话题；“录入静态地图/结束静态地图录入”仅用 MID360
  生成三维图、360° 二维占据图和高度切片图，保存在 `global_maps/map_sets/`。
- ZED/视觉模型画面、检测结果、曝光/增益和图像质量控制完整保留。“视觉”页只将
  白色/浅色侧栏分组的标题和指标改为深色字；深色检测画面、彩色按钮和棕色
  安全警告保持原有前景色。
- “视觉”页右侧可选择 LocateAnything-3B（单类 `trash`）、YOLO11-GAM
  （固定权重 `best6.pt`）或 `detect and classify`（单类 trash 检测后五材质分类）。
  主画面始终来自实时 `/fod_camera/image_raw`。YOLO11-GAM 和
  `detect_and_classify` 只叠加当前 `backend_id` 且源时间戳不超过 500 ms 的
  `/fod/vision/results`；LocateAnything 是高延迟、仅识别显示后端，其结果不设新鲜度
  限制，但界面会显示真实源帧年龄并标注“异步结果（仅显示）”，不得用于运动控制。
  下方逐目标显示 object/track ID、D/C、同步深度、状态与源帧年龄。旧垃圾地图标注和“待清扫垃圾”页面已删除。
  环视 BEV 的检测、相对位置和任务操作统一放在“BEV 视野清扫”页；独立“BPU 预览”页面已删除，综合页入口和预览也复用BEV。
  按实际数据展示三/四路来源，后视加入后显示前/左/右/后四路环视；开始后按可达路径逐点清扫，每次完成后重新观察规划。
  安装外参在 `autolabor_fod_control/config/bev_cleaning.yaml` 预留，未填时显示相对位置及待配置状态。
  清扫机构尚未接入自动控制，轨迹经过目标与实际拾取分开展示。应用按钮仅在视觉控制器停车、覆盖任务和 move_base 目标
  均为空、相关状态新鲜且里程计零速时启用；独立后台脚本会复核同一安全条件，原子更新
  NVIDIA/J6M 模型契约并完整冷重启。地图模式会保留，一次性的视觉运动授权不会继承。
- 视觉行驶只调用 `/fod_navigation_mode/set_fod_enabled`；局部路线暂停、停车确认
  和恢复都由安全仲裁器完成。右侧检测置信度通过统一的
  `/fod_detector/set_detection_confidence` 服务直接修改当前检测模型的真实 `conf`，
  范围为 `0.05–0.95`；后端必须回读相同值才显示成功。该值同时写入
  `/fod/vision/detector_confidence`，同一 ROS master 内切换 YOLO11-GAM 与
  `detect_and_classify` 时继承。LocateAnything 没有可校准的逐框分数，界面明确显示
  `N/A` 并禁止伪造生效。视觉行驶活动期间不允许修改。
- ROS master 或任一可选模块缺失时，窗口仍可打开并显示具体离线原因。

## 健康度口径

本车实测基线为：里程计约 10 Hz、注册点云约 10 Hz、IMU 约 200 Hz。界面按以下
等级显示：

- `健康`：总分至少 85，三路关键数据新鲜、TF 连通且没有硬故障；
- `注意`：总分 65–84，常见原因是频率、协方差、连续性或静止漂移开始变差；
- `异常`：总分低于 65，或任一关键数据中断、IMU 出现非法数、位姿非法。

内部协方差表示估计器自己的不确定度，并不是外部真值误差。要验证绝对精度，仍需
已知测量点、闭环复位误差或全站仪等外部基准。

## 编译

```bash
cd /home/slam/robot_j6m_ws_navigation_20260907
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_WHITELIST_PACKAGES=autolabor_operator_gui -j2
source devel/setup.bash
```

## 启动

完整双机项目推荐只使用工作区一键入口：

```bash
cd /home/slam/robot_j6m_ws_navigation_20260907
./scripts/start_dual_host.sh
# 或加载地图集：
./scripts/start_dual_host.sh --start --map-set global_maps/map_sets/latest
```

仅调试 Qt：

```bash
source /opt/ros/noetic/setup.bash
source /home/slam/robot_j6m_ws_navigation_20260907/devel/setup.bash
roslaunch autolabor_operator_gui operator_gui.launch
```

无 OpenGL 的 CI/远程环境可以附加 `enable_rviz:=false`。

## 相对目标安全门

“发送相对目标”和测试页“正前方 2 m”按钮只有同时满足以下条件才启用：

1. ROS 接口在线；
2. FAST-LIO 显示 `健康`；
3. `/Odometry` 不超过 0.5 秒；
4. `/move_base/status` 新鲜；
5. `/move_base_simple/goal` 有订阅者；
6. 模式仲裁器允许局部目标。

这只是软件入口门控。实际运动还受双机配置中的 `MOTION_ENABLED`、授权标记、
NVIDIA 看门狗、CAN/M2 和实体急停约束。

## 静态地图定位坐标系

静态导航使用以下唯一 TF 所有权关系：

```text
map --multiscale ICP--> camera_init --FAST-LIO--> body --static--> base_link
```

全局和局部 costmap 都使用 `map`。map_server 只加载二维静态图，不参与定位；
FAST-LIO 保持原始高频里程计，独立定位器加载 `map_3d/map.pcd`，等待
`2D Pose Estimate` 后以低频多尺度 ICP 校正 `map -> camera_init`。状态未达到
`LOCALIZED` 时速度门控持续输出零速度。

二维占据图的观测严格来自 `/mid360/scan`，FAST-LIO `/Odometry` 负责放置扫描；
MID360 水平切片在停止建图后加入最终融合图，不再依赖前后雷达。
