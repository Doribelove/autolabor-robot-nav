# 无图导航局部障碍消失：地图坐标系高度过滤修正

2026-11-11，混合A*＋IGO无图导航启动后，车辆所在位置的 `camera_init → base_link`
Z约为−1.83 m。MID360、FAST-LIO及 `/scan` 持续约10 Hz，但原无图代价地图的
`obstacles_layer/scan/min_obstacle_height=-1.0` 按地图坐标系高度过滤，删除了当前扫描。

这不是base_link实际离地高度变成−1.83 m。它是本次FAST-LIO坐标系里的位置，不能据此
区分实际地形高差与定位的竖直误差。已有base_link离地0.25 m、雷达离地0.90 m的配置未改。

## 证据

只读采样保存于 `validation/local_cloud_height_20261111/`：

- `height_samples.npz`：同一帧扫描及输入点云。
- `height_probe.json`：851个有限扫描点，经采集时刻TF变换后，Z为−2.106～−1.580 m；
  原区间[−1,3]保留0点，修正区间[−50,50]保留851点。这是同帧离线复算。
- `before/`、`after/`：重启前后扫描、TF及局部栅格。5 m内致命障碍格从0恢复为305；
  近处扫描与3×3邻域障碍格的近似关联从0/488恢复为512/512，未作为独立测量真值精度。
- `after_params.json`：J6实际新参数；`expanded/`：四种规划器组合×有/无图共8次launch展开检查。

[ROS ObservationBuffer源码](https://github.com/ros-planning/navigation/blob/noetic-devel/costmap_2d/src/observation_buffer.cpp)
在变换到地图坐标系后执行高度过滤；[ObstacleLayer源码](https://github.com/ros-planning/navigation/blob/noetic-devel/costmap_2d/plugins/obstacle_layer.cpp)
初始化时读取扫描源的高度上下限。只修改参数服务器不会重建这些缓冲区。

## 修正与生效

新增 `src/scripts/robot_bringup/config/planar_scan_costmap.yaml`，由
`src/scripts/robot_bringup/launch/navigation_j6m.launch` 在原配置后统一加载：

- 全局、局部扫描源接受地图Z区间[−50,50] m，障碍层上限同步50 m。
- 50 m采用现有ROS障碍层动态配置允许的上限；不是无限高度，也不是新增物理感知距离。
- 实际地面高度筛选仍在 `base_link` 下进行：Z=[0.25,0.80] m，即按已有安装高度折算
  离地约[0.50,1.05] m。低于该区间的物体依然不在这个避障切片中。
- 自车遮罩、扫描距离、障碍标记/清除、膨胀、车体外廓和规划速度保持。

发现漏障时原用户目标仍在输出速度，助手通过既有暂停接口暂停目标并确认指令/轮速归零。
用户明确选择立即重启后，正常启动 `session-20261111_212335-2`，无图坐标原点重置，
原目标未续跑。全局混合A*2 Hz、局部IGO20 Hz已实读确认，新的两级代价地图均有实时障碍。
重启本身也改变了原点，因此恢复后的栅格统计与同帧离线高度复算分别记录，不将两者混为同一实验。

Qt与导航保持运行，四路采集/BEV/前视BPU沿用原进程；未开启录包、未发送新目标。
重启后首次截图为黑屏；随后ScreenSaver实读false，新截图已显示Qt健康/导航空闲，部分区域
被终端覆盖。局部栅格恢复以ROS数据为依据，未将黑屏或被遮挡画面当成障碍显示验收。
