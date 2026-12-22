# 3.3、3.5、3.9独立环线任务接入记录

2026-11-14，Qt“测试”页新增三行独立预览、开始、停止按钮。
任务统一使用点击时的底盘中心地面投影为原点，X朝前、Y朝左，6×24米矩形、三个R2圆角。
当前运行入口是`scripts/selftest_experiment_node.py`，原`RectangleTrack`继续供3.1、3.12复用。
父类仅增加返回绘图marker列表，未改其运动方法。

## 实现行为

- 3.3沿参考环线导航一圈，复用已有二维地图和PCD保存进程。
- 3.5在P1(12,0)、P2(24,3)、P3(12,6)、P4(0,3)米停车。只有真实move_base成功回执后才进入测量等待；
  操作者点击继续后走下一段，P4后再点击返回起点。最后接近测点临时使用最多0.08米位置容差、AUTO方向和原航向容差。
  原速度不变，任务结束选择性恢复自身修改的参数，不覆盖操作者另行修改的值。
- 3.9沿Y=6直线参考进入实际S弯区，必须按顺序到入口(18,6)、出口(6,6)，再完成余下环线。
  通道内部直接给普通Hybrid规划器出口目标，不要求直线参考的末3米接近段无障碍，真实障碍仍由原全车廓碰撞检查处理。
  没有预设S曲线、内部弯中点、虚拟锥筒或生产硬通道。
- 停止或外部新目标结束当前任务；等待中取消能唤醒工作线程，退出只取消自身目标，不抢回新任务。
- 所有模式沿末段切线停车，不再额外恢复起步朝向。任务完成不自动判正式自测通过。

用户确认使用70厘米或更高的锥筒，当前高度过滤相对base_link为0.25～0.80米，折算离地约0.50～1.05米，未改参数。
入口出口只约束两点经过顺序，不能单独保证穿过任意实物S通道；实际两侧锥筒需形成连续边界，现场核对雷达观测和实走视频。

## 已执行的验证

使用真实Hybrid A* / IGO ROS插件、独立延迟自行车模型，全部测试在仅有loopback网卡的独立命名空间内。
没有连接实车、发送实车目标或速度。验证文件见`validation/selftest_modes_20261114/`。

| 项目 | 结果 |
|---|---|
| 任务状态机、重复继续、停止竞态、S参考被障碍阻断 | 10项通过 |
| 原RectangleTrack几何和任务编排回归 | 8项通过 |
| 新三模式纯几何与坐标变换 | 4项通过 |
| Qt真实界面＋隔离ROS模拟接口 | 8项通过，三行同屏 |
| 3.3整圈导航 | 54.02秒完成；地图生成进程在此测试中被替身代替 |
| 3.5四次停车＋四次人工继续 | 81.96秒，含每点2秒等待；等待期间无新目标、速度命令为0 |
| 3.5停稳后模型位置误差 | P1 35.8、P2 11.4、P3 19.7、P4 11.2毫米 |
| 3.9代表性锥筒绕障 | 62.20秒完成；入口出口顺序正确，6930细分车位无碰撞，最小含余量车廓间隙0.703米 |
| 停车等待时取消／外部目标 | 均退出，未再发送P2目标 |

上表位置误差是模拟车辆相对模拟真值的控制结果，不是实车定位精度。3.9只放置三个代表性障碍，轨迹绕其下方，
未验证现场完整S通道。正式3.5需要实尺，3.9需要真实锥筒、雷达和全程视频，3.3需要核对实际保存的地图。

![隔离插件实走轨迹](../../validation/selftest_modes_20261114/isolated_routes.png)

第一版S任务因旧3米直线接近净空条件误拒绝通道，失败证据保留；修复仅作用于`physical_s_transit`段。
首次precision测试进程中断、早期环境导入失败和旧预设S提案亦保留，没有替换成成功结果。

## 加载及文件

正常停止旧导航并重新默认启动，已加载到`session-20261114_194651-2`。
主服务PID838325、Qt839722、新任务839715。Qt磁盘文件与实际进程SHA-256一致：
`8352fc0fc6ac46c1c51a52040b0e305a2d5132e45e8239df07f9ae048b903c3c`。
原临时rectangle-refresh服务已随旧导航退出；新会话通过正式session入口管理节点。

实读仍为无图camera_init、Hybrid4Hz、IGO20Hz，速度1.6m/s前进、0.8m/s倒车，底盘链启用。
新九个Trigger接口已注册。只调用无运动的`preview_s_bend`核验四点、入口、出口文字，状态IDLE/active=false。
MID360按用户此前说明仍未接入，当前无scan/LIO/IMU，图上显示相对预览；未宣称行驶就绪。
采样速度命令为0，清扫装置空闲UNKNOWN，两录制服务inactive；没有助手实车任务或机构动作。
相机、BEV和前视BPU沿用原运行服务；未修改模型、地图或其他录包。

主要改动：`selftest_experiment_node.py`、`selftest_experiment_geometry.py`、`test_selftest_experiment_node.py`、
`conbine_live_session.py`、父类preview返回值，以及Qt `selftest_navigation_panel.cpp`、`main_window.cpp/h`、CMake。
操作说明见[三项环线操作](../SELFTEST_RECTANGLE_MODES.md)和[四点量取](../SELFTEST35_MEASUREMENT_POINTS.md)。
桌面`地平线挑战杯/自测3_3_3_5_3_9环线准备_20261114`含三张图、BOM/CRLF坐标CSV及说明TXT。

复现本次任务验证：

```bash
bash validation/selftest_modes_20261114/run_integration.sh mapping
bash validation/selftest_modes_20261114/run_integration.sh precision
bash validation/selftest_modes_20261114/run_integration.sh s_bend
bash validation/selftest_modes_20261114/run_integration.sh precision_cancel
bash validation/selftest_modes_20261114/run_integration.sh precision_external
python3 -B validation/selftest_navigation_ui_20261114/check_ui.py
```
