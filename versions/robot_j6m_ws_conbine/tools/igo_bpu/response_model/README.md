# IGO 执行器残差模型对照实验

该目录只实现独立离线实验。它不会启动 ROS、导航、相机、底盘或录包；没有修改生产 IGO 的默认模型。

实验以实际项目的 C++ 优化器为基线，在每次物理状态预测后增加一个三成员网络的平均残差。每个成员为 `8 → 32 → 32 → 2`，输出车速和轮角的变化率修正。输入依次为当前车速、轮角、已延迟应用的请求车速、请求轮角、两种误差、积分时间及车速绝对值，按代码中的固定物理尺度归一化。修正后的状态重新通过原阿克曼耦合约束；完整车廓、扫掠碰撞与制动尾段由原优化器检查。

补偿只用于同向驱动、请求速度绝对值至少 0.12 m/s、积分步长不超过 0.2 s 的预测。原停车、换向和长步长几何种子采用原物理模型。这是实验模型的适用范围，不是新运动使能或速度过滤器。

`train.py` 从现有四次实车实验的对齐缓存中构建 2,732 个样本，以整次实验为单位留一验证；相邻帧不跨训练/测试组。`validate_prediction.py` 另外在留出的整次实验中连续递推两秒。部署候选使用全部四次记录训练，独立车辆模型用于闭环对照。三成员仅作确定性平均，不把成员差异称为已经校准的概率。

## 本机重做

下面路径对应本工程已保存的数据。先为新实验建立独立输出目录：

```bash
cd /home/slam/robot_j6m_ws_conbine
OUT=validation/igo_response_repeat
mkdir -p "$OUT"
cp -a src/navigation_arena/igo_local_planner "$OUT/snapshot"
OPENBLAS_NUM_THREADS=1 python3 tools/igo_bpu/response_model/train.py --output "$OUT"
python3 tools/igo_bpu/response_model/build_candidate.py --root "$OUT"
OPENBLAS_NUM_THREADS=1 python3 tools/igo_bpu/response_model/validate_prediction.py --root "$OUT"
```

闭环入口复用 `validation/igo_highspeed_20261111/run.py`，分别传入候选目录的 `baseline.so`、`full.so`、`speed.so`。本次使用前进 1.6、倒车 0.8 m/s、角速 1.4 rad/s、周期 0.05 s、48 候选、4 次迭代；完整参数保存在实验的 `profile.json` 和每组输出的 `config` 中。例如：

```bash
OMP_WAIT_POLICY=PASSIVE OPENBLAS_NUM_THREADS=1 python3 validation/igo_highspeed_20261111/run.py \
  --library validation/igo_response_bpu_20261111/candidate/full.so \
  --output validation/igo_response_repeat/closed_loop/full --response --steps 1000 \
  --max-forward 1.6 --profile validation/igo_response_bpu_20261111/profile.json \
  --cases straight7,yaw90_stall,leg2_stall,fixed_reverse2 --plants nominal,slow_response --seed 17
```

## 转换、量化和板端

`compile.py` 直接构造 HBIR，没有 ONNX 导出环节。权重来自训练 NPZ，量化范围由实际输入及固定种子的可用状态空间标定；输入/输出保持 F32，内部采用整数矩阵计算。每个形状的 `request.json` 指定 `weights` 绝对目录、`rows`、`quantized:true` 和 `weight_bits:16`。

```bash
python3 tools/igo_bpu/emulated_compile.py \
  --output validation/igo_response_bpu_20261111/hbm_int16_192 \
  --source-script tools/igo_bpu/response_model/compile.py \
  --engine box64 --emulated-openmp --timeout 900 --jobs 1 --opt 0
```

本机为 ARM，复用私有 x86 Python/HBDK 环境。Box64 的原生 libgomp 包装曾耗尽回调槽；`--emulated-openmp` 只在该私有进程内让 libgomp 一起模拟。QEMU 也可用，命令中去掉 `--emulated-openmp` 并改为 `--engine qemu`。旧编译入口的默认行为不变。

`float_or_fakequant.bc → converted.bc → model.hbo → model.hbm`、实际编译命令、算子分布、完整日志和 SHA 均保存在对应形状目录。首次逐张量 8 位权重版本的数值失败保存在 `hbm_a16w8_*`，不混入合格版性能汇总。

板端 `board_bench.py` 使用已有常驻执行器和按模型元数据读写的 stride。它对 NumPy、C++ CPU、C++ BPU 和 Python 调用 BPU 分别预热 50 次、记录 1,000 次，轮换顺序重复 5 轮。NPZ 权重在计时前全部载入内存。`board_profile.py` 根据每个模型真实 stride 生成官方工具输入，保存核心 profiling 和模型信息。

`board_solver.py` 对冻结的真实规划输入调用独立 C++ IGO，可把残差计算逐次交给 BPU，测完整求解及所选指令。这个直接接口仍有时间递推依赖：批量网络吞吐不等于这些独立提交已经合成一次整轮任务。

所有板端实验都使用独立临时目录和现有 BPU 独占锁；不会写固定 release 或启动实际导航。部署路径、环境变量和实际执行命令随实验记录保留。

## 结果

本次输出在 `validation/igo_response_bpu_20261111/`；`report.py` 汇总预测、闭环、板端计时，生成 PNG 和可在 Windows 浏览器直接打开的离线 HTML。`verify_closed_loop.py` 独立重放指令、细分车体扫掠，并追加两秒停车检查。实验报告解释取舍，生产 IGO 沿用原 CPU 实现。
