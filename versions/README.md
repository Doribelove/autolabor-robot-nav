# AGX 与 J6M 双机项目备份

下表列出 2026 年 12 月 22 日在 AGX 上核对的两套双机工作区。每个 ZIP 只含对应版本。

| 版本 | 主要用途 | 本机分支及基线提交 | 下载 |
| --- | --- | --- | --- |
| [9 月稳定版](robot_j6m_ws_navigation_20260907/) | FAST-LIO、已知地图 ICP 定位、Hybrid A* 转场、TEB 和区域覆盖清扫 | `0914` · `5d1028efa93cf34d2179b03384085c87a456402a` | [下载 ZIP](https://github.com/Doribelove/autolabor-robot-nav/archive/refs/tags/v1.0.zip) |
| [11 月综合版](robot_j6m_ws_conbine/) | 单 MID360、四路环视与 BEV、J6M 前视六类 FCOS、IGO 规划、Qt 自测、语音与区域清扫 | `1027` · `b6c37394d61da3b8af2f0ebe213e2685c122cd9f` | [下载 ZIP](https://github.com/Doribelove/autolabor-robot-nav/archive/refs/tags/v2.0.zip) |

AGX 单机项目见 [v3.0 · 机场验收版](https://github.com/Doribelove/autolabor-robot-nav/releases/tag/v3.0)，可单独[下载 v3.0 ZIP](https://github.com/Doribelove/autolabor-robot-nav/archive/refs/tags/v3.0.zip)。

两个目录都包含基线提交之后的本地修改。9 月版保留 29 个已改文件、23 个新增文件及现场 Livox 的 ROS 1 包清单。11 月版保留 92 个已改文件和 146 个新增文件。目录名 `conbine` 沿用项目原拼写。不要把两份 `src` 合并编译，父目录的 `CATKIN_IGNORE` 用于防止根工程重复发现同名 ROS 包。

## 9 月稳定版

9 月 14 日的实车记录显示覆盖任务完成了 10 段，共用时 275.604 秒。该轮视觉处于禁用状态，测试范围为覆盖导航。快照中有 10 个关键文件与历史部署 `20260914_095005` 的校验记录一致。目录还收录了后续 BPU 适配资料，完整目录不等同于当日板端安装包。

- [架构说明](robot_j6m_ws_navigation_20260907/docs/ARCHITECTURE.md) · [现场记录](robot_j6m_ws_navigation_20260907/AGENTS.md) · [BPU 适配](robot_j6m_ws_navigation_20260907/distribution/j6m_bpu_navigation/README.md)
- [统一脚本](robot_j6m_ws_navigation_20260907/scripts/optimized.sh)检查工作区路径 `/home/slam/robot_j6m_ws_navigation_20260907`。

## 11 月综合版

[项目说明](robot_j6m_ws_conbine/README.md)记录了各阶段配置。前视 FCOS 快照包括 PyTorch 权重、ONNX、HBM 和 ARM 运行绑定。保存的地图和采集资产对应各自的快照日期。新设备仍需按[模型与运行说明](robot_j6m_ws_conbine/docs/BACKUP_20261109.md)核对相机环境、标定和板端版本。

- [综合版脚本](robot_j6m_ws_conbine/scripts/conbine_live.sh)检查工作区路径 `/home/slam/robot_j6m_ws_conbine`，还会引用 9 月版的编译环境和 J6M 已安装的导航程序。
- [迁移说明](robot_j6m_ws_conbine/docs/REPRODUCE_20261102.md)保留历史分支名。要获取本次快照，请使用下方命令。

## 下载与离线核对

阅读或使用单个版本时，点击表中的 ZIP 即可。需要同时获取两套工作区和逐文件校验清单时，在新的空目录里运行以下命令。检查不会启动车辆或连接 J6M。

```bash
git clone --depth 1 --single-branch --branch robot_j6m_ws https://github.com/Doribelove/autolabor-robot-nav.git dual-host-backup
cd dual-host-backup/versions
(
  cd robot_j6m_ws_navigation_20260907
  sha256sum --quiet -c ../checksums/robot_j6m_ws_navigation_20260907.sha256
  sha256sum --quiet -c ../checksums/J6M-20260914_095005.sha256
)
(
  cd robot_j6m_ws_conbine
  sha256sum --quiet -c ../checksums/robot_j6m_ws_conbine.sha256
  python3 -B tools/reproduction.py verify
)
```

清单覆盖两个目录中的全部普通文件。`src/CMakeLists.txt` 是指向 `/opt/ros/noetic/share/catkin/cmake/toplevel.cmake` 的符号链接。迁移时保留链接和执行权限，并在独立目录准备 ROS Noetic、驱动、板端 rootfs、模型运行库和本机配置。请先核对目标路径，避免覆盖正在使用的工作区。

保留仓库内已有的配置模板、模型和小型验证资料。未打包本机私有配置、账号密钥、运动授权、原始录包、整套运行目录、临时备份、构建输出或需单独安装的 SDK。版本记录中的历史启动与实验结果仅对应当时的设备和配置。

## 2026 年 12 月 22 日离线检查

| 范围 | 结果 |
| --- | --- |
| 9 月视觉控制、完成判定及 BPU 通信协议 | 106 项通过 |
| 11 月前视控制、清扫统计、地面过滤、运动参数 | 40 项通过 |
| 11 月参考点及自测路线几何 | 9 项通过，7 项未通过 |
| 11 月模型、相机和地图等复现文件 | 30 项校验一致 |

未通过的用例在 11 月原工作区中复现。涉及 `test_reference_navigation.py` 的障碍附近目标选择 1 项、`test_selftest_cleaning_geometry.py` 的场地长度与边界判定 2 项，以及 `test_selftest_experiment_geometry.py` 的绕行顺序、测点、直线和圆弧 4 项。本次保留原程序及测试。没有重新部署、实车试跑或检查板端当前版本。
