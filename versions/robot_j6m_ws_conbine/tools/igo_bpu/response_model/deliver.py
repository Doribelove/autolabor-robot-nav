#!/usr/bin/env python3
"""Windows-compatible summary and lightweight, offline experiment viewer."""
import argparse,json,shutil
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);a=ap.parse_args();r=a.root.resolve();b=r/'board'
    train=json.loads((r/'training.json').read_text());validation=json.loads((r/'closed_loop_verification.json').read_text());pred=json.loads((r/'prediction_validation.json').read_text())
    board={n:json.loads((b/f'hbm_int16_{n}/results/summary.json').read_text())for n in [1,48,192,768]}
    stats={};overall=np.zeros(2);checks=0
    for n in board:
        accuracy=json.loads((b/f'hbm_int16_{n}/results/accuracy.json').read_text());overall=np.maximum(overall,np.max([x['max_abs']for x in accuracy],0));checks+=len(accuracy)
        s=(b/f'hbm_int16_{n}/official_profile/profiler.log').read_text();q=json.loads(s.split('***')[1]);node=next(iter(q['model_latency'].values()))
        stats[n]=dict(core_ms=node['Stage2-BpuCoreProcess']['avg_time'],task_ms=q['task_latency']['TaskRunningTime']['avg_time'],cpu_ms=q['processor_latency']['CPU_inference_time_cost']['avg_time'])
    solver=json.loads((b/'solver_results.json').read_text());cpufull={}
    for name in ['straight7_0','leg2_stall_0','yaw90_stall_0']:
        cpufull[name]={mode:float(np.median([x['wall_ms']for x in solver if x['case']==name and x['mode']==mode]))for mode in ['baseline_cpu','enhanced_cpu','enhanced_bpu']}
    sample_n=sum(p['one_step']['baseline']['n']for p in pred)
    rmse={mode:np.sqrt(sum(np.array(p['one_step'][mode]['rmse'])**2*p['one_step'][mode]['n']for p in pred)/sample_n)for mode in ['baseline','full','speed']}
    source_initial=json.loads((r/'manifest_initial.json').read_text());state=json.loads((r/'final_state.json').read_text())
    text=f'''# IGO 增强预测模型与 BPU：2026-11-11 实验结果

本次结论：小型学习模型能改善部分调姿场景，批量推理也已出现 BPU 反超 CPU 的测量点；现有 IGO 的逐步递推调用方式无法直接获得这个收益。增强模型仍有闭环回归，保留为独立实验版本，当前导航继续采用 CPU IGO。本轮没有启动导航、相机、底盘或实车实验。

## 1. 比较的模型与数据

基线为开始实验时冻结的 IGO 源码：48 候选、4 轮迭代、10 控制节点、4 秒预测，20 Hz 调用、3 个 CPU 工作线程；前进 1.6 m/s、倒车 0.8 m/s、角速度 1.4 rad/s。轴距 0.65 m、最小转弯半径 1.23 m，车廓、扫掠碰撞、制动尾段及 0.5 m / 0.3 rad 终点容差保持原值，全局规划没有修改。

增强模型在原延迟和一阶执行器预测上加入三成员小网络。每个成员为 8→32→32→2，三者平均，分别补偿速度与轮角变化率。另做“只用速度补偿”的消融。补偿只用于同向驱动、|请求速度|≥0.12 m/s、积分步长≤0.2 s；停车、换向和长步长几何种子继续用原物理预测。结果重新投影到原耦合阿克曼约束。

训练数据来自四次已有实车实验的轮速、轮角与指令，得到 {sample_n} 个样本；每次留出完整一段实验验证，避免相邻帧跨组。目标采用现有接收时间对齐缓存和固定 0.15 秒延迟假设，不把 FAST-LIO 与主机约 0.8 秒时钟偏移当作机械延迟。三成员平均不是已校准的概率不确定性模型。

## 2. 预测准确性与闭环结果

留一验证的车速一步预测 RMSE 从 {rmse['baseline'][0]:.6f} 降至 {rmse['full'][0]:.6f} m/s，下降 {(1-rmse['full'][0]/rmse['baseline'][0])*100:.1f}%；轮角 RMSE 则从 {rmse['baseline'][1]:.6f} 增至 {rmse['full'][1]:.6f} rad。两秒连续递推也有改善和退化，不能只看一步误差。

最终比较了名义/慢响应独立车辆模型和随机种子 17、31、101，共 {validation['cases']} 组闭环。独立重放检查了 {validation['fine_sweep_samples']:,} 个细分车体位姿，所有组均无车廓碰撞或指令约束违规。追加两秒停车后，原 CPU 基线 16/16、完整补偿 15/16、仅速度补偿 15/16 满足原终点要求。

种子 17 的典型结果（秒，越小越快）：

| 场景 | 原 CPU IGO | 完整补偿 | 仅速度补偿 |
|---|---:|---:|---:|
'''
    closed={m:json.loads((r/'closed_loop'/m/'summary.json').read_text())for m in ['baseline','full','speed']}
    for name,plant,label in [('yaw90_stall','nominal','90° 调姿 / 名义响应'),('yaw90_stall','slow_response','90° 调姿 / 慢响应'),('leg2_stall','slow_response','第二段末端 / 慢响应'),('straight7','nominal','前进 7 m / 名义响应')]:
        values=[next(x['duration']for x in closed[m]if x['name']==name and x['plant_name']==plant)for m in closed]
        text+='| '+label+' | '+' | '.join(f'{x:.2f}'for x in values)+' |\n'
    text+='''
完整补偿的名义 90° 调姿在三个随机种子中均变快，但慢响应第二段的种子 101 从 20.70 秒变为 25.15 秒。完整补偿另有一组在继续停车后位置差达到 0.504648 m，超过 0.5 m 容差约 4.6 mm；仅速度补偿的一组 50 秒未收敛。没有放宽容差或删除失败样本。因此本轮没有将模型加入生产默认配置。

## 3. 板端正确性与规模实验

设备按用户确认写作“J6 系列板卡，nash-m 编译目标”；设备树报告 J6E MatrixB Development Board。工具链为 HBDK 4.11.11，运行库 DNN/UCP 3.15.8、HBRT 4.11.11。训练在本机 ARM CPU / PyTorch 2.4.1 完成，编译复用私有 x86 模拟环境，没有新装 x86 主机。

原先的激活 16 位、权重 8 位版本未通过预设数值误差线，失败产物保留。最终使用激活/权重均 16 位的矩阵计算，HBM 输入输出为 F32。转换报告含 72 个 b30.conv2d；官方 profiling 显示一个 BPU 子图、模型 CPU 算子耗时为零。CPU 仍负责任务提交、数据搬运及优化器的运动/碰撞计算。

'''
    text+=f'''最终四种形状共 {checks} 组固定输入检查通过，包括零、一、首尾脉冲、实际记录与可用状态域输入。残差变化率最大绝对差分别为 {overall[0]:.7f} m/s² 和 {overall[1]:.7f} rad/s；乘 0.2 秒后约为 {overall[0]*.2:.7f} m/s 和 {overall[1]*.2:.7f} rad 的单次修正差。这里验证的是同模型部署数值一致性，不代表预测真值误差。

每条路径预热 50 次、记录 1000 次、独立重复 5 轮，轮换调用路径顺序；共 80,000 次正式模型调用。所有权重在计时前加载到内存。表中为完整模型调用 P50，单位 ms：

| 独立输入数量 | C++ CPU | NumPy CPU | C++ 常驻 BPU | Python 调用常驻 BPU |
|---:|---:|---:|---:|---:|
'''
    for n,s in board.items():text+=f'| {n} | '+' | '.join(f"{s['timings'][m]['p50']:.6f}"for m in ['cpp_cpu','numpy','cpp_bpu','python_bpu'])+' |\n'
    text+='''
768 组时，C++ 常驻 BPU 的速度约为本次更快的 CPU 路径（NumPy）的 1.21 倍，耗时少约 17.6%；经 Python 调用后与 NumPy 基本持平。反超发生在测试的 192 与 768 两档之间，未测到精确转折点。这些数量是一次提交的独立状态预测数量，不是“已经使用 768 条轨迹完成在线规划”的结果。

官方 profiling（1050 帧，未另丢弃预热帧，均值）：

| 独立输入数量 | BPU core process / ms | SDK task running / ms |
|---:|---:|---:|
'''
    for n,p in stats.items():text+=f"| {n} | {p['core_ms']:.6f} | {p['task_ms']:.6f} |\n"
    text+='''
完整 BPU 调用包括输入写入/缓存处理、提交等待和输出读取；core process 是官方工具定义的设备阶段，二者不能混作同一口径。按本次混合加载顺序，首个模型及运行库初始化约 365–373 ms；同进程后续 48 输入模型加载约 1.28 ms，差别主要受首次运行库初始化影响，不代表模型越大就加载越慢。每个模型的 shape、stride、对齐字节均单独查询保存。

## 4. 放回完整 IGO 后发生什么

用三组冻结规划输入，将相同残差模型接入完整 C++ 优化器，分别走 CPU 和真实常驻 BPU 接口；每组重复三次，表中为包括地图准备的调用墙钟中位数（ms）：

| 输入 | 原 CPU IGO | 增强 CPU IGO | 增强 IGO 逐次调用 BPU |
|---|---:|---:|---:|
'''
    for name,label in [('straight7_0','前进 7 m 初态'),('leg2_stall_0','第二段停滞初态'),('yaw90_stall_0','90° 停滞初态')]:text+='| '+label+' | '+' | '.join(f'{cpufull[name][m]:.3f}'for m in ['baseline_cpu','enhanced_cpu','enhanced_bpu'])+' |\n'
    text+='''
三组输入的 CPU/BPU 增强版选出相同首条控制指令，九次 BPU 完整求解均返回有效轨迹；所选轨迹位置分量最大差约 0.000187 m。每轮却调用了 5,908–12,660 次残差网络，单次提交成本累计到秒级。这里测的是直接替换预测接口的诊断实现，没有宣称已经把完整预测时域合成一个 BPU 任务。

当前递推含时间队列、状态相关限幅、换向与碰撞分支，各次网络输入依赖前一步状态。把独立矩阵预测打包的性能直接套用到整个优化器，会漏掉这部分依赖和主机往返。因此“更复杂”本身不够；下一版若继续研究 BPU，应把候选组织为真正的批量递推计算图，并先解决已有闭环回归。当前保留 CPU 规划是本轮数据支持的选择。

## 5. 可复现文件与真实状态

实验工具：tools/igo_bpu/response_model/，其中 README 给出数据处理、训练、闭环和编译入口；候选源码、模型权重、四档 HBM、完整日志、全部逐次计时与失败记录均在 validation/igo_response_bpu_20261111/。初始长步长补偿版本保存在 initial_unbounded_seed_dt/；错误包含 NPZ 懒加载的第一批基准数据单独标记为 invalid_npz_loading，不计入正式表格。

编译实际走 HBIR 构图 → nash-m convert → HBO compile → HBM link，没有 ONNX 环节。第一次编译发现官方生成的 linear 文档与实际权重维度要求不同，以实际 verifier 的 Cout×Cin 为准。Box64 原生 libgomp 包装回调槽耗尽后，采用可选的 x86 libgomp 模拟，后两档编译约两分钟完成；编译器、SDK 原文件未修改。

导航、相机和录制六项服务最终均 inactive / MainPID=0，板端独立推理任务已退出。本轮没有部署增强模型，也没有写入生产 IGO 源码、YAML 或导航库。核心源码与参数哈希和实验开始一致；收尾发现生产导航库的哈希与开工时不同且修改时间更新，已记录于 final_state.json，本轮没有覆盖或回滚该文件。所有对照使用冻结源码单独构建，结果不依赖这个库文件变化。

桌面交付包含 UTF-8 BOM / CRLF 的结果 TXT、三张 PNG 和离线 HTML 轨迹查看器，Windows 记事本与浏览器可直接打开。HTML 中展示的是独立模型仿真结果。

参考：
- PETS 原论文：https://arxiv.org/abs/1805.12114 （用于理解学习动力学与轨迹采样，本实验不是 PETS 的完整复现）
- 地平线官方性能调优说明：https://doc.oe.horizon.auto/3.9.1/guide/tuning_guide/performance_tune/performance_tune.html
'''
    (r/'REPORT.md').write_text(text,encoding='utf-8');(ROOT/'docs/reports/IGO_RESPONSE_BPU_20261111.md').write_text(text,encoding='utf-8')
    dest=Path.home()/'Desktop/IGO增强模型对照实验_20261111';dest.mkdir(exist_ok=True)
    (dest/'实验结果.txt').write_bytes(('\ufeff'+text.replace('\n','\r\n')).encode('utf-8'))
    shutil.copy2(r/'IGO_response_comparison.html',dest/'轨迹对照.html')
    for f in (r/'figures').glob('*.png'):shutil.copy2(f,dest/f.name)
    (r/'delivery.json').write_text(json.dumps(dict(directory=str(dest),files={p.name:p.stat().st_size for p in dest.iterdir()if p.is_file()},accuracy_checks=checks,profile=stats),ensure_ascii=False,indent=2));print(dest)
if __name__=='__main__':main()
