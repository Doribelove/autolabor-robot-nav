# FCOS 碎石、落叶低成本优化记录（2026-11-09）

本轮采用分类阈值与 CPU 二次 NMS，继续使用原六类 FCOS HBM，无需重训、量化或编译。碎石阈值由 `0.60` 调为 `0.58`，二次 NMS 的 IoU 为 `0.30`；落叶阈值由 `0.4579240381717682` 调为 `0.40`，二次 NMS 的 IoU 为 `0.40`。其他类别保持原设置，行人仍不属于清扫对象。

模型 SHA-256：

```text
fefcced06d575f0a9539b2632e47e8519c4b616a41175c9420c92e0ec67b626a
```

## 数据与评分口径

使用用户提供的实物图片及原标注，原 val/test 划分和图像、标注均保留，没有删除难例。全量复测为 256 张、660 个 GT；其中 val 为 104 张、397 个 GT，test 为 152 张、263 个 GT。主要比较集合为四类 test 加落叶 val，共 176 张、510 个 GT。

碎石 test 有 16 张、46 个 GT；碎石 val 仅 6 张、9 个 GT。落叶使用原 24 张 val、247 个 GT，没有独立落叶 test。已打开的 test 参与本轮已知场景调参，后续结果按这个范围解释。各单类包采用 partial label：只对图片声明监督的类别计算 GT、TP、FP 和 FN，其他未标注类别的输出不计为误检。

匹配规则保持 IoU ≥ 0.50、按分数稳定排序、一对一匹配。精确率、召回率和 F1 按实际工作阈值计算；AP50 使用未应用工作阈值的候选分数，采用 COCO 101 点插值、每类每图 maxDets=100。因此，单独调整显示/工作阈值不会提升同一候选集的 AP50。

## 实测结果

下表中的碎石 AP 使用原保存的完整复测输出；落叶 AP 使用本轮从相同真实 BPU 张量重新解码、补足候选后的对照。每一行前后使用相同图片、GT、模型与候选来源。

| 类别及范围 | 配置 | TP / FP / FN | 精确率 | 召回率 | AP50 |
|---|---|---:|---:|---:|---:|
| 碎石 test，46 GT | 原阈值 0.60 | 37 / 5 / 9 | 88.0952% | 80.4348% | 87.7292% |
| 碎石 test，46 GT | 阈值 0.58、二次 NMS 0.30 | 39 / 5 / 7 | 88.6364% | 84.7826% | 88.8278% |
| 落叶 val，247 GT | 原阈值 0.457924，原 NMS | 186 / 27 / 61 | 87.3239% | 75.3036% | 81.6953% |
| 落叶 val，247 GT | 仅降低阈值至 0.40 | 194 / 73 / 53 | 72.6592% | 78.5425% | 81.6953% |
| 落叶 val，247 GT | 阈值 0.40、二次 NMS 0.40 | 192 / 24 / 55 | 88.8889% | 77.7328% | 84.5734% |

碎石单独降至 `0.58` 就能增加 2 个 TP，FP 保持 5；二次 NMS 再改善低分候选的排序统计，使 AP50 增加 1.0985 个百分点。原碎石 val 的 AP50 为 97.7228%，同一二次 NMS 后为 100%；在 `0.58` 工作阈值下仍为 7 TP、0 FP、2 FN。

落叶直接降低阈值会引入较多误报；配合二次 NMS 后，净增加 6 个 TP、减少 3 个 FP。逐 GT 对照为恢复 8 个、丢失 2 个；FP 新增 13 个、移除 16 个。收益来自整体取舍，并非每个物体都得到改善。

原 256 帧保存输出上的完整操作点复算，主要集合由 `435 TP / 35 FP / 75 FN` 变为 `443 TP / 32 FP / 67 FN`，精确率由 92.5532% 到 93.2632%，召回率由 85.2941% 到 86.8627%。这组操作点在补足落叶候选后保持相同；不同候选口径的 AP 不混合成一个新的总体指标。

证据：[阈值及逐图对照](../../runtime/fcos_lowcost_20261109/thresholds/rounded_candidate_report.json)、[落叶充分候选对照](../../runtime/fcos_lowcost_20261109/leaf_operating/summary.json)。

## 落叶 AP 口径修正

先前的落叶 AP50 `79.2044%` 来自六类共同排序后每图最多 100 框的保存输出。部分密集图中的低分落叶候选被这个跨类别上限截断。重新取得同一 HBM 的真实输出张量，并核对图像、NV12、模型身份后，原解码条件完整复现了这 24 张图的保存输出。

在原 class score gate=`0.05`、raw score floor=`0.05` 下，将离线总候选上限分别设为 300、1000，落叶 AP50 均为 `81.6953%`，原工作阈值下仍为 `186/27/61`。所以 `79.2044% → 81.6953%` 是候选容量对评估口径的修正，模型权重和检测能力没有因这一步发生变化。

随后在同一充分候选集上比较原后处理与二次 NMS，得到 `81.6953% → 84.5734%`，增加 2.8780 个百分点，才是本轮后处理收益。`pycocotools.COCOeval` 独立复核两值，与内部评分的最大差异为 `1.11e-16`。

生产请求分数下限仍为 `0.39562660455703735`。对 24 张真实落叶张量按该下限解码，单图最多 74 框，没有触发 100 框上限。因此本轮不修改生产 worker 的候选上限与 class score gate；扩大容量只用于低分 AP 和漏检诊断。

证据：[解码容量对照](../../runtime/fcos_lowcost_20261109/leaf_raw_decode/summary.json)、[独立 COCO 复核](../../runtime/fcos_lowcost_20261109/leaf_independent_verification/pycocotools_verification.json)、[生产分数下限探查](../../runtime/fcos_lowcost_20261109/leaf_operating/production_request_floor_probe.json)。

## 剩余落叶问题与后续训练方向

新操作点仍有 55 个 FN，按充分候选逐 GT 分解如下：

| 原因 | 数量 | 含义 |
|---|---:|---|
| 正确匹配框低于 0.40 | 35 | 已有同类 IoU ≥ 0.50 的框，但分数不足 |
| 没有近邻同类候选 | 14 | 在当前 gate、floor 与原 NMS 后，没有 IoU ≥ 0.10 的落叶候选 |
| 框位置或大小不准 | 4 | 有近邻框，但 IoU 在 0.10～0.50 |
| 二次 NMS 移除了可匹配框 | 2 | 相邻实例之间的抑制取舍 |

这里的“无候选”描述已解码输出，不能扩展为神经网络各层完全没有响应。清单保存在 [新操作点漏检分解](../../runtime/fcos_lowcost_20261109/leaf_operating/leaf_0p4_nms_0p4/failure_breakdown.json)。

原落叶 train 是 25 张沥青场景、883 框；val 是 24 张石板场景、247 框。训练和验证在地面纹理、背景明暗、摄距上存在差异，验证集短边小于 32 像素的比例也更高。后续若做定向微调，应从原 train 取多尺度裁剪、亮度和模糊增强，保留全图及旧类别回放；裁剪要同步处理所有已标实例，部分监督规则保持。val/test 图像及标注不加入训练，不将石板 val 背景复制成训练样本。新权重再沿用已有量化、编译和真实 BPU 复验流程。

## 接入与验证状态

共用模块 [class_postprocess.py](../../distribution/j6m_bpu_navigation/surround/class_postprocess.py) 提供 `apply_class_nms(detections, class_nms_iou=None)`。它只处理配置指定的类别，按分数稳定排序后贪婪抑制，IoU 严格大于阈值才移除；保留原字典、坐标、分数、类别和整体输出顺序。不同 class ID 不互相抑制，缺省配置保持原行为。

[image_detector.py](../../distribution/j6m_bpu_navigation/surround/image_detector.py) 的 self-test adapter 读取可选 `class_nms_iou`，在转换原框后执行该模块，再沿用已有类别分数过滤。未知 NMS 类别在创建远端 worker 前报错。新增配置值为：

```json
{
  "class_confidence_thresholds": {"leaf": 0.40, "stone": 0.58},
  "class_nms_iou": {"leaf": 0.40, "stone": 0.30}
}
```

以上 JSON 只展示变更项，其他类别分数沿用原配置。8 项测试已通过，包括真实 256 帧与冻结离线报告的逐类、逐图一致性；未处理类别逐字相同，行人属性不变；临时新旧 profile 的实际 adapter 行为验证使用 mock transport，没有发起 SSH。

全量真实 BPU 协议复验已完成，`passed=true`。256 张图片通过原 worker、同一 HBM 和实际 adapter；原始框与最终框均为 256/256 张符合预期，坐标、分数最大数值差均为 0。主要集合实测为 `443 TP / 32 FP / 67 FN`，落叶为 `192/24/55`，碎石为 `39/5/7`，其余类别保持原操作点结果。

实际生产配置与本次实测 profile 字节一致，新配置将在下次识别服务启动时使用。此次验证没有启动导航或相机，验证结束后 worker 正常退出。全部 256 张的原始输出最多 74 框，最大响应 header 为 7,477 字节，低于现有 131,072 字节协议上限。

| 实测阶段 | P50 | P95 |
|---|---:|---:|
| BPU 推理任务 | 26.756 ms | 27.049 ms |
| 新增主机二次 NMS | 0.070 ms | 0.190 ms |
| 保存 JPEG 经 SSH 至最终框 | 105.723 ms | 131.192 ms |

最后一行包括本次文件图像的传输、处理与最终框转换，不包含实时相机采集、TF 或地图发布。离线解码耗时也不替代 BPU 推理或导航链路延迟。

证据：[实际协议输出与逐帧验证](../../runtime/fcos_lowcost_20261109/production_protocol/predictions.json)、[实际操作点统计](../../runtime/fcos_lowcost_20261109/production_protocol/operating_metrics.json)。

## 复现命令

以下参数已通过各脚本 `--help` 核对。命令从项目根目录执行；解码和对比输出要求新建空目录，使用单独复现目录保留原证据。前四项只读取保存数据，不启动导航、相机或板端推理。

```bash
cd /home/slam/robot_j6m_ws_conbine
FCOS_REPRO_DIR="$(mktemp -d runtime/fcos_lowcost_20261109/repro-XXXXXXXX)"

python3 runtime/fcos_lowcost_20261109/thresholds/scan_thresholds.py \
  --output "$FCOS_REPRO_DIR/thresholds"

python3 runtime/fcos_lowcost_20261109/decode_leaf_tensors.py \
  --capture runtime/fcos_lowcost_20261109/leaf_tensors \
  --profile runtime/fcos_lowcost_20261109/selftest_fcos.before.json \
  --maxima 100 300 1000 --class-gates 0.05 0.01 \
  --output "$FCOS_REPRO_DIR/leaf_raw_decode"

python3 runtime/fcos_lowcost_20261109/compare_leaf_operating.py \
  --capture runtime/fcos_lowcost_20261109/leaf_tensors \
  --raw "$FCOS_REPRO_DIR/leaf_raw_decode/max1000_gate0p05/predictions.json" \
  --output "$FCOS_REPRO_DIR/leaf_operating"

python3 tools/fcos_selftest/test_class_postprocess.py -v
```

如需再次执行真实板端验证，连接 J6M 后使用下列独立命令；它启动模型 worker，处理保存的 JPEG 后退出，不启动导航或相机：

```bash
python3 runtime/fcos_lowcost_20261109/verify_production_protocol.py \
  --profile runtime/fcos_lowcost_20261109/candidate_profile.json \
  --baseline-profile runtime/fcos_lowcost_20261109/selftest_fcos.before.json \
  --output "$FCOS_REPRO_DIR/production_protocol"
```

阈值扫描的 CSV 和 JSON 会保留原 100 框候选口径，供复现既有结果；落叶当前 AP 结论以 `leaf_operating/summary.json` 的充分候选对照为准。运行所需的私有图片、真实张量和原始报告均位于本机 `runtime/fcos_lowcost_20261109/` 及 `runtime/fcos_retest_20261109/`。
