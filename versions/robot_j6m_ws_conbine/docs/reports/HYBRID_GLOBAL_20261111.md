# J6 混合 A* 全局规划选项（2026-11-11）

原来的 Navfn 全局规划与 IGO/TEB 局部规划都在 J6 的 `move_base` 进程中执行。
此次新增 `global_planner: hybrid_astar`，继续使用 J6 CPU。默认完整导航配置已选择
混合 A*＋IGO；原有 Navfn 入口仍保留。实车、Qt、相机及录包保持关闭，下一次正常启动应用。

## 启动与选择

桌面“导航切换”新增：

- **5_混合A星全局_IGO有图**：原8月29日室内地图。
- **6_混合A星全局_IGO无图**：本次FAST-LIO坐标系与滚动地图。

原1～4入口继续使用Navfn全局。命令行可明确选择：

```bash
cd /home/slam/robot_j6m_ws_conbine
# 仅检查启动命令
bash scripts/navigation_mode.sh igo mapless --global-planner hybrid_astar --dry-run

# 下次需要启动时执行，有图可将 mapless 改为 mapped
bash scripts/navigation_mode.sh igo mapless --global-planner hybrid_astar

# 使用原Navfn全局
bash scripts/navigation_mode.sh igo mapless --global-planner navfn
```

这些正常启动入口会打开Qt、导航及后台视觉，不会自行发送目标或开始清扫。
`config/conbine_live.json`、`config/navigation_igo_hybrid.json` 中的 `planner_frequency` 当前为2.0。
TEB也保留对应配置和启动参数；本次行驶闭环验证使用IGO。

## 车体约束与路径交接

复用工程已有 `autolabor_coverage::HybridAStarPlanner`：连续位姿、72个航向格、5个转向采样，
运动原语0.30 m，结合障碍距离启发式和Reeds–Shepp解析连接。新选择用于普通目标和覆盖任务的
入口/跨区域导航，已有强制清扫线和专用转场接口保持各自语义。

车体外廓从实际全局代价地图读取。当前原车体加前置清扫装置，相对base_link前伸1.22 m、
后伸0.52 m、左右各0.40 m，即1.74×0.80 m；沿用每侧0.10 m余量后，检查外廓为1.94×1.00 m。
新增整块凸多边形与占据格相交检查，包含车体内部，避免只看边缘与中心漏掉刷子下方的障碍。
沿运动原语的检查步长按地图分辨率与最外端位移自适应细分，包含未知区域与地图边界。

读取当前局部规划参数：前进1.6 m/s、倒车0.8 m/s、角速度1.4 rad/s、请求转弯半径1.23 m。
IGO当前偏航响应假设为0.75，因此全局使用有效半径 **1.23/0.75＝1.64 m**，与局部预测一致。
该响应系数仍是已有模型假设。轴距0.65 m及实车约28°轮角限制保持，局部执行器响应与转角速率
约束继续由IGO处理。全局不是时间参数化的底盘控制器。

自动任务将倒车时间代价乘4，偏好车头朝向目标的路线，保留短倒车调姿；固定倒车任务按任务
指定档位规划。8 m固定倒车测试仍生成8 m倒车路径，后方4 m调头测试仅约1.64 m为倒车。

普通运动学路径使用Header.seq高位`01`传递车身朝向语义，位29传递原有yaw-free策略。
IGO按车身朝向辨别前进/倒车段，参考线在换向点截断，停稳后进入下一段；不将倒车段航向改成
前进切线。段末若自动任务已停稳但仍有位姿残差，保留IGO已有的双向调姿能力，直至换向或新路径。
原0.5 m/0.3 rad最终容差、固定档位任务、碰撞检查和现有控制链保持。

## 频率与板端性能

**当前设置：全局2 Hz，局部IGO20 Hz。** 全局每次调用复核已有路径的整车碰撞状态；新目标、
参数变化、路径被阻挡或车体偏离参考时重新搜索。复用路径保持相同几何和序号，使换向过程连续。
因此“全局检查频率”和“每次都重新搜索的频率”是两个不同指标。

J6纯规划基准共10种输入、每种5次，包含3组历史实车地图快照。8种可达输入全部成功；
刷子下方内部障碍和未知区域隔断两种不可达输入按预期拒绝。独立Python几何复核通过。

| 输入 | 中位耗时 ms | 最大耗时 ms |
|---|---:|---:|
| 历史停滞地图1 | 94.12 | 98.49 |
| 历史停滞地图2 | 94.85 | 94.99 |
| 历史90°地图 | 94.27 | 94.31 |
| 12 m直行 | 66.32 | 66.54 |
| 90°转向 | 71.25 | 71.44 |
| 后方4 m调头 | 159.33 | 159.65 |
| 固定倒车8 m | 68.16 | 68.27 |
| 墙体绕行 | 258.25 | 258.30 |

按这些用例的单次时间折算，新搜索计算能力约4～15次/秒；最慢用例的倒数约3.87 Hz。
这不是任意大地图的实时上限。单次搜索预算0.8 s，复杂搜索可能超过2 Hz对应的0.5 s周期。

J6隔离ROS联动使用独立延迟自行车模型，包含0.15 s通信延迟、转向/速度响应、模拟轮角反馈与
0.75偏航响应。模型不调用IGO内部积分函数。1 Hz联动结果：

| 目标 | 结果 | 耗时 s | 位置误差 m | 航向误差 rad |
|---|---|---:|---:|---:|
| 12 m前进 | SUCCEEDED | 13.45 | 0.348 | 0.00045 |
| 随后约8 m倒车 | SUCCEEDED | 13.55 | 0.361 | 0.0416 |
| 90°转向 | SUCCEEDED | 11.10 | 0.085 | 0.1762 |
| 大角度调头 | SUCCEEDED | 47.65 | 0.312 | 0.0583 |

88次全局调用中7次新搜索、81次复用。新搜索P95为164.95 ms，复用复核P95为9.23 ms。
IGO的1703次诊断耗时P95为17.79 ms、最大28.98 ms；各段输出平均19.78～19.94 Hz。
大角度调头仍需多次调整，47.65 s的结果不表示已解决所有效率问题。

随后将隔离环境的全局频率提高至 **3 Hz**，同样四个目标全部成功，实际全局调用频率
3.01～3.03 Hz，IGO输出19.78～19.93 Hz。216次全局调用中9次新搜索、207次复用；
新搜索P95为165.50 ms、复核P95为9.30 ms，IGO求解P95为18.02 ms、最大30.17 ms。
四段耗时分别13.45、13.55、11.30、33.10 s，最终位置误差0.352、0.349、0.057、0.232 m，
航向误差0.0024、0.0546、0.1929、0.2240 rad。两次调头耗时有差异，不由单次对照推断频率收益。
因此当前已验证3 Hz的路径复核/按需重规划联动；每周期强制重搜和实车全负载3 Hz尚未验证。
用户随后指定生产默认2 Hz，已同步完整导航、IGO/TEB混合A*配置及launch默认值，下次正常启动
生效；Navfn默认仍为1 Hz。上面的1 Hz、3 Hz均为原始实测结果，本次2 Hz改动仅检查配置传递。

## 验证边界与问题记录

已完成50次板端几何规划、8项原Hybrid核心回归、5组IGO回归、8种真实启动参数展开及J6联动。
本次没有连接传感器或底盘运动，板端测试使用独立网络/PID/挂载空间与最小虚拟设备。
现场负载、定位噪声、地面打滑以及模型参数偏差仍需下一次实车录包检验。

早期联动记录全部保留：周期性精确终点重算导致额外绕圈；强制固定全局段档位会卡住小幅朝向
残差；段末提前切换修正模式会干扰90°接近。最终分别通过有效路径复用、停稳后保留双向调姿、
修正状态持续到换向/新路径解决本组回归。早期理想车辆与延迟模型失败记录未被作为成功统计。

## 文件、观察话题与复现

- 全局算法与接入：`src/application/autolabor_coverage/src/{hybrid_a_star,coverage_global_planner}.cpp`，
  `include/autolabor_coverage/polygon_collision.h`，`config/ordinary_hybrid.yaml`。
- IGO路径交接：`src/navigation_arena/igo_local_planner/src/ros_planner.cpp`、`directed_reference.h`。
- 双机配置：`scripts/conbine_live_session.py`、`scripts/navigation_mode.sh`、两层J6导航launch。
- Qt/RViz新增紫色完整路线：`/move_base/CoverageGlobalPlanner/ordinary_plan`。
- 全局诊断：`/move_base/CoverageGlobalPlanner/ordinary_status`，含算法、耗时、频率、缓存、档位和半径。

```bash
# 独立构建，不启动真实导航
bash scripts/build_global_hybrid.sh
bash scripts/validate_igo.sh build

# J6隔离联动；不会访问底盘和传感器
python3 scripts/validate_igo_j6m.py \
  --output validation/hybrid_repeat/j6m_ros \
  --board-root /userdata/conbine_navigation \
  --controller-frequency 20 --planner-frequency 1 \
  --high-speed-long-route --global-planner hybrid_astar --response-plant
```

证据目录为 `validation/hybrid_global_20261111/`：`before/`为原源码快照，
`benchmark_summary.json`为板端10类基准，`independent_path_check.json`为独立几何复核，
`integration_summary.json`为最终1 Hz联动，`j6m_integration/`保留原始ROS状态与轨迹；
`integration_3hz_summary.json`与`j6m_3hz/`为3 Hz测试。复现3 Hz时将命令中的
`--planner-frequency 1`改为`--planner-frequency 3`。
原地图、原始录包、模型以及其他未提交修改均保留。
