# 当前工程复用说明（2026-11-14）

本目录复用 `robot_ws_agx` 中的 TCP 控制协议及验证脚本，来源工程未修改。
当前脚本导入同一工作区的 `src/SweepDeviceControl/SweepDeviceControl.py`。
协议帧、3 秒控制器脉冲、ACK 处理及重试行为均沿用原实现。

CLI 新增可选 `--lock-dir`，未指定时仍使用系统临时目录。完整导航运行在独立文件命名空间时，
让所有清扫客户端指定同一可见目录即可共用原设备锁，例如：

```bash
python3 scripts/sweep_test.py status --json \
  --lock-dir /home/slam/robot_j6m_ws_conbine/runtime/sweep_device/locks
```

目录不存在时自动创建；锁名仍由用户 ID 与设备 IP/端口生成。没有新增自动网络配置。
启动动作 `recovery-start` 是“伸杆 3 秒，同时开启清扫盘”；杆脉冲结束后电机保持开启。
底层协议没有杆停止或位置回读，`position_confirmed` 保持 `false`。

复制时源文件 SHA-256：

| 源文件 | SHA-256 |
|---|---|
| scripts/sweep_test.py | 283064d2a9ba947373aca3a4646f9832ec67345afdb3d669bd6b328527e3ea59 |
| src/SweepDeviceControl/SweepDeviceControl.py | 26e9711326008a992d6798b4cdf4f915ba2cc7731106fca3d8b483c6e5e01f24 |
| src/SweepDeviceControl/test_sweep_test.py | 69c899c590034e65177eca1302f51b3ec2ffdbab4fdd6f2e8dafdbc0e197de75 |
| src/SweepDeviceControl/QUICK_TEST.md | d6e38bf8e2ed3103eeb3448121aea196160c1afca71e405582b25daceee510c0 |

复制后在独立网络命名空间运行回环 TCP 测试：原 27 项和新增共享锁目录测试共 28 项，
76.351 秒全部通过。新测试实际持有指定锁，确认另一个 CLI 进程等待释放后才发起查询。
底层协议文件与源文件逐字节相同，测试未连接真实设备。

```bash
bwrap --die-with-parent --unshare-net --ro-bind / / \
  --bind "$PWD" "$PWD" --tmpfs /tmp --dev /dev --proc /proc \
  --setenv PYTHONDONTWRITEBYTECODE 1 \
  python3 -B src/SweepDeviceControl/test_sweep_test.py -v
```

以下保留原控制协议说明和历史设备检查记录；运行路径已调整为当前工作区。

# 清扫装置快速验证

程序：`/home/slam/robot_j6m_ws_conbine/scripts/sweep_test.py`。
直接使用 Python 3 标准库和本目录原 `SweepDeviceControl.py` 中的协议定义，
不需要 ROS、额外安装包或重新编译，可与当前导航同时运行。

## 交互测试

```bash
cd /home/slam/robot_j6m_ws_conbine
./scripts/sweep_test.py --ip 192.168.0.197
```

连接后先显示清扫装置当前状态，再输入以下字符并回车：

| 输入 | 操作 |
| --- | --- |
| `1` | 启动清扫装置，并查询确认开启 |
| `0` | 停止清扫装置，并查询确认关闭 |
| `s` | 只查询当前状态 |
| `e` | 液压杆升出，默认 2 秒 |
| `r` | 液压杆回收，默认 2 秒 |
| `q` | 停止并退出 |

菜单中的 `Ctrl+C` / `Ctrl+D` 也会尝试停止并退出；如果设备通信已断开，程序会
报告无法确认关闭，不会把断开 TCP 连接当成装置已关闭。

## 单条命令

```bash
./scripts/sweep_test.py status --ip 192.168.0.197
./scripts/sweep_test.py on     --ip 192.168.0.197
./scripts/sweep_test.py off    --ip 192.168.0.197
./scripts/sweep_test.py extend  --duration 2
./scripts/sweep_test.py retract --duration 2
```

`on` / `off` 在设备回报目标状态后退出，保持对应开关状态；`on` 命令退出后装置
继续开启，需要 `off` 关闭。返回码 0 表示收到确认状态，2 表示连接/状态确认失败，
130 表示命令被中断。

设备默认 TCP 端口为 `50003`，可用 `--port` 指定。`--timeout 2` 为单次通信超时，
`--settle 4` 为切换后轮询目标状态的等待窗口。

## 液压杆升降（2026-10-13）

已根据桌面新版 `SweepDeviceControl.py` 加入液压杆协议与函数。
在 Qt 的“清扫 → 液压杆升降”中点击“液压杆升出”或“液压杆回收”。
单次动作默认 **2 秒**，时长选择仅提供设备支持的 2 秒、3 秒；不接受其他时长。
命令行 `extend` / `retract` 省略 `--duration` 时同样使用 2 秒。

液压杆的两个方向沿用研究所 demo 的命名，未推断安装机构的升高/降低对应关系。
控制器只返回命令接收应答，不回传位置或到位信号，因此界面显示“指令已接收、
动作计时结束”，不将其当作已到位。升降结果独立显示，保留原清扫启停状态。
2026-10-17 用户确认远程启停恢复可用，自动回收恢复电机与液压联动，替代 10 月 14 日的手动常开安排。
开启相机回收后，进入最终目标小于 10 米范围即启动电机并升杆；完成/取消/中止/退出时停止电机并收杆。
自动动作固定 3 秒，Qt 独立手动升降仍默认 2 秒；液压 ACK 不代表实际到位。

手动清扫启停仍是独立操作。自动回收复用以下联动命令：

- `./scripts/sweep_test.py recovery-start --json`：升出液压杆 3 秒，收到 ACK 后立即启动清扫。
- `./scripts/sweep_test.py recovery-stop --json`：停止清扫并紧接着回收液压杆 3 秒。

两项命令在同一 TCP 连接内连续发出，液压计时和清扫启停重叠执行；完成状态查询及
3 秒计时后释放设备锁。已开启的电机不会在启动时重复切换；自动回收接管后，
`recovery-stop` 同样会关闭原先手动开启的电机。视觉接管不重复调用启动联动；同一轮升出/收杆各至多发送一次脉冲。
联动 JSON 另返回 `hydraulic_sent`，清扫状态由实际回读给出；液压仍只有 ACK，无到位反馈。

Qt/命令行通过同一设备锁串行执行，单次升降期间等待动作时长再释放。
每次点击只发送一次液压杆帧；应答丢失或断线时显示“未确认”，不自动重发。
升降期间点击“停止清扫”会在当前请求结束后停止清扫电机；该按钮不是液压杆急停。
原协议没有提供液压杆停止命令，液压动作由控制器按 2 秒或 3 秒计时执行。

`extend --json` / `retract --json` 除原字段外返回 `duration_s`、`acknowledged`、
`position_confirmed=false`；此处 `success` 只表示已收到命令应答并结束等待，
`state=-1` 不代表清扫器关闭，也不能用来推断杆位置。

## 协议与地址

随附说明书和原程序的主函数使用 **192.168.0.197:50003**，因此验证程序默认
采用此地址；原类构造函数另写了 `192.168.1.197`。实际设备地址如已改动，使用
`--ip 实际地址`，程序不会自动切换到另一个设备。

设备是单 TCP 连接服务器。测试时应退出其他清扫控制客户端，否则可能无法连接。
Qt 的“清扫”页现已接入同一验证程序，提供“启动清扫”“停止清扫”“查询状态”
以及 IP/端口设置。打开页面时每 5 秒查询一次，操作期间只保留一个 TCP 连接；
关闭页面停止轮询。顶栏显示最近一次回读的清扫状态。

启动/查询进行中点击停止，会在当前请求结束后执行停止；不会并发发送切换命令。
Qt 关闭不会自动切换清扫器，离开前需要点击“停止清扫”并确认“已关闭”。
CLI 的交互菜单 `q` 则仍会尝试停止设备后退出。
不要在 Qt 清扫页轮询时同时运行独立测试客户端。

程序接口 `./scripts/sweep_test.py status --json`（也支持 `on`/`off`）在标准输出
返回 `action/success/state/message`，通信日志写标准错误；Qt 异步读取结果，不阻塞界面。

原协议只有一条开/关切换命令，没有独立开机或关机帧。因此程序：

1. 先查询当前状态；已经是目标状态时直接返回。
2. 只在当前状态相反时发送一次切换。
3. 查询实际状态确认；丢失 ACK 时也只重试查询，不重复切换。

收到 `OK!` 只表示命令应答，只有状态帧回报目标状态才显示成功。初始状态未知时
不能推断切换后是开还是关，因此返回具体错误。原启停帧保持不变；
`SweepDeviceControl.py` 已补入新版 demo 的液压杆帧和函数。

## 本次检查记录（2026-09-28）

用户接上网线后，发现新接 `eth1` 有物理链路但没有 IP。已新增并启用
NetworkManager 连接 `autolabor-agx-sweeper`：

- 网卡 MAC：`6C:1F:F7:C4:82:83`（本次名称 `eth1`，ASIX AX88179）。
- 主机地址：`192.168.0.50/24`，无默认网关，自动连接；按 MAC 匹配网卡。
- 控制器实测地址：**`192.168.0.197:50003`**，连接后推送 `v1.0`。
- 使用本验证程序执行 `status`，真实状态回读为 **已关闭**，退出后已释放 TCP 连接。
- 雷达仍经 `eth0` / `192.168.1.50` 访问 `192.168.1.112`。

最初未配置此网口时，两个候选设备地址均超时；该连接问题已解决。
真实查询日志：`log/sweep_device_test_20260928/hardware_status.log`。

软件已用本机回环 TCP 模拟设备检查；实际启停留给操作者现场验证，未向真实设备
发送切换命令。测试命令：

```bash
/usr/bin/python3 src/SweepDeviceControl/test_sweep_test.py -v
```

覆盖 TCP 应答分包、重复启动/停止、ACK 丢失、切换后断线、ACK 与状态不一致、
未知初始状态和菜单退出停机；日志在 `log/sweep_device_test_20260928/`。

### 2026-10-17 联动可靠性修正

联动仍先发3秒升杆并尽快启动电机，正常路径保持重叠。3秒动作结束后重新查询电机，
并要求回读持续稳定0.6秒，避免短暂开启便报告就绪；若电机仍处相反状态，仅根据新查询
补一次切换，不盲目重复toggle。停止前查询失败仍尝试收杆，之后重新查询并完成电机关闭。
回读无效时不发送未知方向的电机切换。JSON增加motor_command_sent和motor_confirmed。
自动管理器每次联动最多3次有限尝试，只补未完成步骤：液压已发则后续仅on/off电机，
液压未发才允许重新联动。已发液压应答丢失不重复脉冲，保留未确认提示。
电机及收杆未全部确认之前保留收尾责任；后续取消/关停可再次核实电机，不再漏掉收尾。
这些回读不等于电机转速测量或液压位置测量，实物结果仍需观察。
