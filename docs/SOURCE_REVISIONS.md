# 机场验收版源码清单

主项目基线为 `airpot-main` 的 `ef863850b8176010b81bd8618d3ec3cb1c6bda65`。2026-12-21 的交付快照还包含 GNSS 串口自动重连、对应单元测试及操作说明。

## 依赖源码

以下 14 份源码按现场版本直接纳入项目，路径与原工作区一致。克隆后无需运行 `git submodule update`。原子模块配置保存在 [sources](sources/) 下，供溯源。各组件沿用原有许可证和版权声明。

| 路径 | 上游版本 |
|---|---|
| `src/localization_fastlio/FAST_LIO` | [`138ce0bbb5bd8eb332ccecf85b22e5664586dea8`](https://github.com/Doribelove/FAST_LIO/commit/138ce0bbb5bd8eb332ccecf85b22e5664586dea8) |
| `src/localization_fastlio/FAST_LIO/include/ikd-Tree` | [`e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4`](https://github.com/hku-mars/ikd-Tree/commit/e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4) |
| `src/navigation_arena/arena-rosnav-3D` | [`13c896cd33ac17624f6da08905772d96f0ba9cc5`](https://github.com/Doribelove/arena-rosnav-3D/commit/13c896cd33ac17624f6da08905772d96f0ba9cc5) |
| `src/navigation_arena/forks/arena-evaluation` | [`17c076ec9f4445cb07df4c9746e3f52f30c517dc`](https://github.com/ignc-research/arena-evaluation/commit/17c076ec9f4445cb07df4c9746e3f52f30c517dc) |
| `src/navigation_arena/forks/arena-tools` | [`664b950d88c91b34e3cdce62512c8864b574b9d4`](https://github.com/ignc-research/arena-tools/commit/664b950d88c91b34e3cdce62512c8864b574b9d4) |
| `src/navigation_arena/forks/gazebo_ros_2Dmap_plugin` | [`7daf3a5fe113d288aa7c0a9267ef229d837b6d73`](https://github.com/Doribelove/gazebo_ros_2Dmap_plugin/commit/7daf3a5fe113d288aa7c0a9267ef229d837b6d73) |
| `src/navigation_arena/forks/navigation/local_planner/mpc` | [`5b4e465fec718245484e8668e6dd45539ca37983`](https://github.com/rst-tu-dortmund/mpc_local_planner/commit/5b4e465fec718245484e8668e6dd45539ca37983) |
| `src/navigation_arena/forks/navigation/local_planner/teb` | [`4e1a1552aeb4156756ef4cecf479f1bbc437eaa2`](https://github.com/Doribelove/teb/commit/4e1a1552aeb4156756ef4cecf479f1bbc437eaa2) |
| `src/navigation_arena/forks/navigation/msgs/ford` | [`b01f3ff4a704d4630824a1cdff2ffaa236464be8`](https://bitbucket.org/acl-swarm/ford_msgs/commits/b01f3ff4a704d4630824a1cdff2ffaa236464be8) |
| `src/navigation_arena/forks/pedsim_ros` | [`c6c8d6fdb81d1334a3824301765e7f983f9a1545`](https://github.com/Doribelove/pedsim_ros/commit/c6c8d6fdb81d1334a3824301765e7f983f9a1545) |
| `src/navigation_arena/forks/robots` | [`6817b2e3a9c24bc2061c929122849edb9218c1b9`](https://github.com/Doribelove/3d_support_packages/commit/6817b2e3a9c24bc2061c929122849edb9218c1b9) |
| `src/navigation_arena/forks/stable-baselines3` | [`d47012ba8005177651f8597be14c5f1c34aeaa88`](https://github.com/ignc-research/stable-baselines3/commit/d47012ba8005177651f8597be14c5f1c34aeaa88) |
| `src/perception_livox/Livox-SDK2` | [`6a940156dd7151c3ab6a52442d86bc83613bd11b`](https://github.com/Livox-SDK/Livox-SDK2/commit/6a940156dd7151c3ab6a52442d86bc83613bd11b) |
| `src/perception_livox/livox_ros_driver2` | [`dda1c3e302b71eb336a48418129c7eedf16b9804`](https://github.com/Doribelove/livox_ros_driver2/commit/dda1c3e302b71eb336a48418129c7eedf16b9804) |

## 构建与恢复

- 已补齐 `livox_ros_driver2/package.xml`，其内容与同目录下的 `package_ROS1.xml` 完全一致。
- 保留 catkin 的两个顶层符号链接，目标为 `/opt/ros/noetic/share/catkin/cmake/toplevel.cmake`。
- 原始 FOD 权重为 `src/yolo/fod_yolo11n_img640_e300_orig/weights/best.pt`。SHA256 为 `7bf99d4c61343e8cdb37289f2eece6cf18342b508f9b7f80723592edce398500`。
- 本机凭据、实验录包、运行日志、构建目录、虚拟环境、TensorRT 引擎缓存和上游 SVN 工作副本元数据未纳入。保留项目已跟踪的参考地图和配置。
- ZED SDK、ROS 驱动环境和 Jetson 运行库需要在目标机安装。现场 ZED SDK 为 4.2.5，TensorRT 为 8.5.2.2。详见 [AGX 部署说明](../AGX_STARTUP.md) 和 [迁移指南](../AGX_MIGRATION_GUIDE.md)。
