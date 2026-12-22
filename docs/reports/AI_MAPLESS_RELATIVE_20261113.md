# 无图语音相对导航修复（2026-11-13）

用户在手机上说“前进两米”，Qwen 已解析为 navigate_relative，但旧接口强制依赖静态地图 ICP。
当前会话使用 camera_init 无图定位，因此错误发生在目标发送之前。

## 修复

- ROSBackend 按 move_base/global_costmap/global_frame 选取导航坐标系，在无图模式使用新收到的
  /Odometry 对应时刻的 base_link TF 旋转车体相对位移。沿用原 0.8 秒里程计接收超时。
  不用本机墙钟直接判定另一端传感器时间戳是否新鲜。有图模式仍核对 ICP 和静态地图摘要。
- 无图普通导航不再等待没有运行的静态地图覆盖管理器。
- move_base_pause_bridge 与 CoverageGlobalPlanner 的无朝向目标接口接受当前导航坐标系；
  按实际运行的 IGO/TEB 查协议。IGO 声明已有的 yaw_free_goal_protocol=1。
  无朝向目标仍给全局规划器当前车头方向作为参考，IGO 到达时不强制终点朝向。
- 两端时钟相差约 1.6 秒；现有 NTP 经 Wi-Fi 转接时不能取得有效对时源。复用 sync_j6m_time.sh
  的 SSH 校时实现，新增 --host 参数供当前工程调用。完整导航在启动 ROS 前执行一次校时并保存
  clock_sync.log；失败只记日志，不增设导航门控。本次校时中点差 -5 ms、SSH往返11 ms。

## 验证

后端相对/地图/目标回执 53 项、目标桥 29 项、前方区域与顺序返回 8 项，共 90 项通过。
编译 global_hybrid_devel 与 igo_devel 插件成功，板端实际加载库 SHA 与本机构建文件一致。

隔离网络 ROS 使用真实 move_base、Hybrid A*、IGO、目标桥和 MCP 后端；没有 ICP 或覆盖状态发布者。
合成起点 (5,5)、朝向90度，“前进两米”得到 (5,7)，目标接受且发布无朝向策略路径；
随后注入终点位姿，得到同一 GoalID 的 succeeded。这是接口和状态链路验证，不是实车行驶或
车辆动力学验证。证据 isolated_chassis_heading/result.json。早期测试环境的包路径、节点命名、
初始TCP连接、局部规划命名空间等配置失败日志保留；临时使用零朝向参考产生绕行的试验没有采用。

现场只读取 TF、接口及任务状态，并将发送函数替换为内存记录，未发送实车目标。最终 live_ready.json
中实时 TF 的本机时间差约 0.161秒；手机解析/控制原授权已恢复、任务空闲、3.12覆盖节点IDLE。

## 运行状态与操作

当前会话 session-20261113_234104-2；Hybrid A* 4Hz、IGO 20Hz，无图定位 camera_init，正常底盘接口启用。
本轮重启已重置无图原点。Qt、四路相机、BEV和前视FCOS继续运行，未重发旧失败命令。
3.11包保留，两录制服务停止；本轮没有新开3.12包，也没有宣称3.12实车通过。

先由操作者重试“前进两米”。3.12可说：“清扫前方宽三米、长十米的区域，完成后返回本次起点。”
沿用 start_relative_coverage → return_to_coverage_start，覆盖完成后才返回；失败或取消不继续。
刷具仍由操作者手动开启。转场可能驶出矩形边界。

修改源码：ros_backend.py、move_base_pause_bridge.py、coverage_global_planner.cpp、ros_planner.cpp、
sync_j6m_time.sh、conbine_live_session.py，以及相关回归测试和 LOCAL_QWEN_NAVIGATION.md。
未修改规划速度、车体几何、碰撞检查和急停；未提交或推送。
