# 落叶 Gaussian Soft-NMS 接入记录（2026-11-09）

本轮将落叶的二次 hard NMS `0.40` 替换为 Gaussian Soft-NMS：`sigma=0.5`、`score_floor=0.05`，分类工作阈值改为衰减后的 `0.318`。碎石继续使用 hard NMS `0.30`、阈值 `0.58`，其他类别保持原设置，行人仍不参与清扫。

继续采用仅前视识别、单次 1280 输入和原六类 HBM。模型、量化结果及板端 worker 均保持，原生 NMS `0.60`、class score gate `0.05`、全类最多 100 框没有修改；本次没有重训或重新编译。

```text
HBM SHA-256:
fefcced06d575f0a9539b2632e47e8519c4b616a41175c9420c92e0ec67b626a
```

## 检出效果与评分范围

在原 24 张落叶 val、247 个目标上，真实板端协议复验得到以下操作点：

| 指标 | 上一轮 hard NMS | 本轮 Soft-NMS |
|---|---:|---:|
| TP / FP / FN | 192 / 24 / 55 | **199 / 22 / 48** |
| 精确率 | 88.8889% | **90.0452%** |
| 召回率 | 77.7328% | **80.5668%** |
| 同充分候选集 AP50 | 84.5734% | **87.0985%** |

本轮净增加 7 个检出、减少 2 个误报，召回率增加 2.8340 个百分点。AP50 来自相同真实 BPU 张量的充分候选对照，已通过 `pycocotools.COCOeval` 独立核验；生产协议输出已经按工作阈值过滤，因此不再用它计算 AP。

全量 256 张图片都完成真实 BPU 协议验证。四类 test 加落叶 val 的主要集合共 176 张、510 个 GT，得到 `450 TP / 30 FP / 60 FN`，精确率 93.7500%、召回率 88.2353%。烟头、纸屑、碎石和瓶子的操作点与上一轮相同。

同时检查全量输出发现：**非落叶标注图片中的落叶预测由 83 个增至 221 个，增加 138 个。** 这些单类图片没有完整标注落叶，目前不把这部分候选计入正式 FP。落叶 24 图中的误报由 24 降到 22，不能直接推广为混合场景误报也下降；后续混合场景验证应重点核验新增的这部分落叶候选。其他非落叶类别的预测仍逐帧保持一致。

本次使用原图片、标注和划分，没有删除难例。落叶没有独立 test；已打开的 test 和落叶 val 属于本次已知场景调参范围。单类包采用 partial label，只对图像声明监督的类别计算误报，不把其他未标类别当成负样本。

证据：[实际操作点统计](../../runtime/fcos_soft_integration_20261109/production_protocol/operating_metrics.json)、[充分候选对照](../../runtime/fcos_next_20261109/soft_nms/results/report.json)、[独立 COCO 核验](../../runtime/fcos_next_20261109/soft_nms/verification/pycocotools.json)。

## 分数与导航链路

[class_postprocess.py](../../distribution/j6m_bpu_navigation/surround/class_postprocess.py) 的 `apply_class_soft_nms()` 按当前分数动态选取最高框，再对其余同类框执行：

```python
score *= exp(-(iou * iou) / sigma)
```

分数相同按原输入顺序处理；最后恢复原整体输出顺序。坐标和类别不改变，非落叶类别的输出原样保留。

| 字段 | 语义 |
|---|---|
| worker 原始 `score` / 转换前 `confidence` | 原 FCOS 解码置信度 |
| 最终 `confidence` | 落叶经过 Gaussian 衰减后的分数，供后续显示、投影及观测使用 |
| `soft_nms_input_confidence` | 分数确实发生变化时保留的输入分数；没有变化时不额外添加 |

[image_detector.py](../../distribution/j6m_bpu_navigation/surround/image_detector.py) 先执行碎石 hard NMS，再执行落叶 Soft-NMS，最后按各类别阈值过滤。请求 worker 的统一分数下限相应为 `0.318`。Qt/清扫链路沿用最终输出，没有额外的固定 `0.40` 拦截；测试已验证原分数 `0.5` 衰减到约 `0.3463` 的落叶仍通过 `0.318` 阈值。行人框保留，`cleaning_classes` 持续排除行人。

同一类别同时配置 hard 和 Soft-NMS、或指定未学习类别时，在创建远端 worker 前报错。metadata 明确记录 `class_soft_nms` 和“分类阈值作用于衰减后分数”的语义。

本次实际安装的变更项为：

```json
{
  "class_confidence_thresholds": {"leaf": 0.318, "stone": 0.58},
  "class_nms_iou": {"stone": 0.3},
  "class_soft_nms": {"leaf": {"sigma": 0.5, "score_floor": 0.05}}
}
```

其他类别阈值保留在完整 [applied_profile.json](../../runtime/fcos_soft_integration_20261109/applied_profile.json) 中。当前导航、相机和识别服务保持 inactive；配置已安装，下次正常启动识别服务时生效。

## 真实协议与性能验证

使用保存的 JPEG 原字节，经 SSH 交给实际六类 worker 推理，再走生产 adapter，256/256 张原始框、最终框和非目标类别输出都与预期一致，最大数值差为 0，报告 `passed=true`。实际协议配置快照为 [protocol_profile.json](../../runtime/fcos_soft_integration_20261109/production_protocol/protocol_profile.json)。验证结束后 worker 正常退出，没有启动导航或相机。

降低请求下限后有 2 张落叶图的充分原始候选超过 100，但实际保留原 cap=100 仍得到 `199/22/48`，与候选预期相同。全量实测最多返回 100 个原始框，最大响应 header 为 9,958 字节，低于原 131,072 字节上限。

| 实测阶段 | P50 | P95 |
|---|---:|---:|
| BPU 推理任务 | 26.771 ms | 27.100 ms |
| 主机 Gaussian Soft-NMS | 0.062 ms | 0.182 ms |
| 保存 JPEG 经 SSH 至最终框 | 108.491 ms | 129.840 ms |

最后一行包含本轮保存图像的传输、处理和最终框转换，不包含实时采集、TF 和地图发布。证据：[完整协议报告](../../runtime/fcos_soft_integration_20261109/production_protocol/predictions.json)。

## 复现

两组测试共 17 项通过。新 9 项覆盖真实落叶候选与冻结原型逐项一致、原 100 框上限操作点、动态重排、输入不变、行人保留、实际 adapter 和配置错误；旧 8 项覆盖 hard NMS 与旧 profile 兼容。测试使用 mock transport，不执行 SSH。

```bash
cd /home/slam/robot_j6m_ws_conbine
python3 tools/fcos_selftest/test_class_soft_postprocess.py -v
python3 tools/fcos_selftest/test_class_postprocess.py -v
```

真实协议命令已核对 `--help`。连接 J6M 后使用已安装 profile 和新输出目录，保留本次证据：

```bash
FCOS_SOFT_VERIFY_DIR="$(mktemp -d runtime/fcos_soft_integration_20261109/reverify-XXXXXXXX)"
python3 runtime/fcos_soft_integration_20261109/verify_production_protocol.py \
  --profile runtime/fcos_soft_integration_20261109/applied_profile.json \
  --baseline-profile runtime/fcos_soft_integration_20261109/selftest_fcos.before.json \
  --output "$FCOS_SOFT_VERIFY_DIR"
```

此命令启动模型 worker，处理保存的 256 张 JPEG 并退出；不启动导航或相机，也不覆盖原 `production_protocol/` 报告。
