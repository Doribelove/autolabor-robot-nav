# 巷道停滞与 Hybrid A* 路线反复切换：2026-11-12

本轮针对 `rosbags/混合A星_IGO无图导航_20261111_213252` 修改 IGO 与普通 Hybrid A* 导航。
代码、插件库和默认配置已经更新；生产导航、Qt、相机、底盘接口保持关闭，下次正常启动加载。
实车记录用于诊断，改后结果来自本机独立动态模型和 J6 隔离 ROS 插件测试，尚无新实车运动结果。

## 录包中发现的问题

原包实际跨度为 2026-11-11 21:32:57.930～21:38:59.369，361.439 秒，总目录 6,439,741,696 字节。
原数据及 `not_evaluated` 结果标记均保留。

- 第一目标在 21:33:01 下发，21:35:44 被新目标替换。21:33:30～21:35:40 的 `/cmd_vel` 中位数为
  −0.1287 m/s；90.75% 的轮式里程计速度落在 ±0.0124 m/s 内。导航请求经过原链路到达最终速度话题，
  低速指令持续存在，车却基本没有移动。
- 这次录包的 IGO 已经是 20 Hz、3 线程。6270 条规划诊断中，6263 次有效，求解耗时 P95 约 28.36 ms。
  该段长时间停滞的主要证据指向控制逻辑与低速响应，而非计算资源不足。
- 36 次同目标路线改变中，34 次旧路线在当时栅格上仍无碰撞，但旧缓存因跟踪偏差失效。
  旧逻辑还会跨前进/倒车段寻找最近点，交叉路线处可能匹配到另一朝向。
- 全局、局部软膨胀半径均为 1.2 m；另有每侧 0.1 m 的 footprint padding。
  1.2 m 是软障碍代价的作用范围，不能解释为车身外强制禁行 1.2 m。
- 整段隔离闭环进一步复现了短换向段问题：约 0.3 m 的倒车段可能完全落在原 0.5 m 最终目标容差内，
  局部规划直接进入下一段，实际所需倒车没有执行。

提取与诊断证据位于 `validation/navigation_corridor_20261112/replay/`、`cache_audit.json`、
`cache_replay_final.json`。冻结输入分析不等价于重新驾驶同一路线后的实际重规划次数。

## 修改后的行为

**低速调姿。** IGO 搜索中的非零期望驱动速度采用 0.22 m/s 下限，零速和停车仍可选。
这个处理发生在候选轨迹内部，随后继续执行原加速度、转向速率、通信延迟、执行器响应、整车扫掠及制动尾段检查。
发给底盘的速度仍可因起步、减速或换向经过低于 0.22 m/s 的值。物理预测的 `speed_deadband` 保持 0.12，
避免通过增大物理死区而把实际仍会发生的小速度位移忽略掉。0.22 是本轮采用的候选参数，仍需实车确认。

**换向点。** 最终导航目标继续使用 0.5 m / 0.3 rad；中途换向点单独采用最多 0.2 m / 0.15 rad。
换向点的位置容差还限制为本段长度的 25%，因此 0.3 m 短倒车段的位置容差为 0.075 m。
到达、停车判定和局部预测使用同一组换向容差，避免一处认定完成、另一处仍要求调整。
原换向前停稳逻辑保留。新几何路径会清除旧换向点的停车状态和优化初值，已发出的执行器请求历史保留。

**全局路线稳定性。** 沿当前前进/倒车阶段跟踪路径进度，结合位置与朝向选择最近点，只复核尚未走完的路线。
当前位置到参考线的连接以及后续整段路线仍做完整车廓扫掠检查。允许 0.6 m / 0.6 rad 的跟踪偏差，
可行路线优先复用；前方出现新障碍或偏差超限时重新搜索。真正生成新路线时更新序号，
使 IGO 能区分“同一路线重复发布”和“几何已经改变”。

**膨胀与地图刷新。** IGO 配置中全局、局部软膨胀半径改为 0.8 m，衰减系数均为 3。
原全局系数为 3，局部为 10；降低局部衰减系数可以在较小的作用范围内保留更明显的近障碍梯度。
物理外廓仍为前 1.22 m、后 0.52 m、左右各 0.40 m；加 padding 后仍检查 1.94 × 1.00 m 完整多边形。
点云高度、距离和自车过滤保持原值。

| 参数 | 原配置 | 本次配置 |
|---|---:|---:|
| Hybrid A* 调用频率 | 2 Hz | 2 Hz |
| IGO 控制频率 / CPU 线程 | 20 Hz / 3 | 20 Hz / 3 |
| 全局代价地图刷新 | 1 Hz | 5 Hz |
| 局部代价地图刷新 | 10 Hz | 20 Hz |
| 全局 / 局部软膨胀半径 | 1.2 / 1.2 m | 0.8 / 0.8 m |
| 前进 / 倒车速度上限 | 1.6 / 0.8 m/s | 1.6 / 0.8 m/s |
| 最终目标位置 / 朝向容差 | 0.5 m / 0.3 rad | 保持 |

地图刷新频率提高不会把约 10 Hz 的雷达变成 20 Hz 传感器。TEB 的局部配置保持原值；
Hybrid A* 的缓存修正也适用于显式选择 Hybrid A* 的入口。

## 验证结果

使用真实插件的 J6 测试运行在独立网络、PID 与挂载空间，只有模拟 `/map`、TF、里程计和轮角；不接入实车设备。
独立车辆模型包含 0.15 s 通信延迟、速度与转角响应、0.75 偏航增益。
巷道测试另加入 0.18 m/s 合成低速死区；该数值是测试假设，不是实车精确标定值。

| 验证 | 结果 |
|---|---|
| 原记录三个停滞状态，旧核心与合成低速死区 | 各 30 s 超时 |
| 同三状态，当前驱动候选及换向点容差 | 6.75 / 5.45 / 14.85 s 到达 |
| 直行 20 m、倒车 8 m、连续弯道、90°目标、后方目标，各两种车辆响应 | 10 / 10 通过 |
| J6 实际 Hybrid A* + IGO，录包障碍栅格与起点 | 36.851 s 到达；734 次局部规划全部有效 |
| 上述巷道的全局调用 | 74 次：2 次搜索、72 次复用；一次跟踪偏差触发重算 |
| 上述巷道 IGO 耗时 | P95 19.851 ms，最大 23.845 ms；实测约 20.03 Hz |
| 上述巷道全局耗时 | 两次搜索 129.939 / 42.380 ms，复核复用 P95 11.949 ms |
| J6 开阔场地连续四目标 | 4 / 4 到达：13.35 / 13.25 / 12.50 / 34.60 s |
| 四目标 IGO 耗时 | 1462 次调用，P95 18.422 ms，最大 31.851 ms |
| 36 次原同目标路径改变的冻结检查 | 35 次可保留原路，1 次仍需重算 |
| IGO CTest / 路线缓存回归 / 原 Hybrid 搜索回归 | 5 组 / 10 项 / 8 项通过 |
| 实际打包后的启动参数展开 | IGO/TEB × Navfn/Hybrid × 有图/无图共 8 组合通过 |

巷道轨迹另用独立 SAT 多边形检查器复核全局路线、实际模拟轨迹及停车后 2 秒，共 8469 个细分位姿，
未发现碰撞和速度/曲率越界；重放模拟指令与保存轨迹一致。停车后位置误差 0.4244 m、朝向误差 0.0282 rad。
三个最终换向状态另复核 1983 个细分位姿，停车后均仍在对应容差内。
十组通用动态测试也逐条复核了请求变化率、换向和停车尾段。

![录包栅格上的 J6 隔离闭环轨迹及速度](../../validation/navigation_corridor_20261112/corridor_final.png)

图中是静态冻结障碍上的闭环仿真。传感器随车更新、动态行人、地面变化和真实轮胎打滑尚需下一次实车录包确认。
调姿过程中仍存在速度调整，不能据此宣称实车抽动已经完全消除；大角度调头也仍需数十秒。

开发过程中的失败测试原样保留：单独把物理死区增至 0.20 的候选低估了部分实际位移，未采用；
只改驱动候选、尚未修正短换向段的版本在整段巷道中失败或超时，也未作为最终结果。
`j6_corridor/` 是初期测试 launch 参数未生效的结果，实际膨胀为 0.6，不能用于代表最终 0.8 配置。
最终巷道结果是 `j6_corridor_cusp/`，最终四目标结果是 `j6_integration_final/`。

## 文件与复现

核心修改：

- `src/navigation_arena/igo_local_planner/src/core.cpp`、`include/igo_local_planner/core.h`：期望驱动候选下限。
- 同包 `src/ros_planner.cpp`、`include/igo_local_planner/{ros_planner,directed_reference}.h`：换向容差和路径交接。
- 同包 `cfg/IGO.cfg`、`config/igo.yaml`：参数和 IGO 地图刷新、软膨胀配置。
- `src/application/autolabor_coverage/include/autolabor_coverage/ordinary_path_cache.h`：剩余路线缓存检查。
- 同包 `src/coverage_global_planner.cpp`、`include/autolabor_coverage/coverage_global_planner.h`、
  `config/ordinary_hybrid.yaml`：缓存接入、序号与诊断。
- `tools/igo_replay/audit_hybrid.py`：只读录包提取。
- `scripts/validate_igo_j6m.py`、IGO 的 `scripts/ros_simulation.py` 与 `test/simulation.launch`：隔离栅格场景验证。
- 新增/扩展的缓存和执行器回归在上述两个包的 `test/`，证据根目录为 `validation/navigation_corridor_20261112/`。

只读提取（不启动 ROS 节点）：

```bash
cd /home/slam/robot_j6m_ws_conbine
source /home/slam/robot_ws/.deps/setup.bash
python3 tools/igo_replay/audit_hybrid.py \
  rosbags/localization/20261111_213252 /tmp/igo_hybrid_bag_audit
```

构建与隔离 J6 巷道验证（不启动生产导航）：

```bash
bash scripts/build_global_hybrid.sh
bash scripts/validate_igo.sh build
python3 scripts/validate_igo_j6m.py \
  --output validation/navigation_corridor_repeat \
  --board-root /userdata/conbine_navigation \
  --controller-frequency 20 --planner-frequency 2 \
  --high-speed-long-route --global-planner hybrid_astar \
  --replay-fixture validation/navigation_corridor_20261112/corridor_fixture.json
```

已保存结果的独立复核：

```bash
python3 validation/navigation_corridor_20261112/verify_j6_corridor.py
```

生产库 SHA-256（与本轮 J6 最终测试副本一致）：

```text
libigo_local_planner.so
b81093535bc396fe1db383e3a369d32725514660f0aa48b7931fdcdc899d44bf
libcoverage_global_planner.so
8fa7d5d40d70c2e83234602a4ebc7db63635c98ecccd1c3eba67001cd3c1bfff
libcoverage_hybrid_astar.so
7b2ebb8606e3164a718469d4fd997538129d6f5e64b88d1a82027da6a341445a
```

正常启动入口保持 `bash scripts/conbine_live.sh start`，默认无图定位、Hybrid A* 2 Hz、IGO 20 Hz、Qt及后台视觉。
本轮没有执行该启动命令，没有实车运动、相机采集或新录制，也没有提交或推送远端。
