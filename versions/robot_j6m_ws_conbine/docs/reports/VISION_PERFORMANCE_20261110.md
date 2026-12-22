# 四路 BEV 与前视 BPU 识别提速

2026年11月10日，Jetson + J6M实际相机测试，双机当时经Wi-Fi通信。

| 实测项 | 修改前 | 修改后 |
| --- | ---: | ---: |
| 识别结果输出 | 4.97 fps | 9.71 fps |
| BPU模型执行中位数 | 27.13 ms | 27.38 ms |
| BEV投影与JPEG编码中位数 | 37.29 ms | 27.29 ms |
| 观测时刻估算至结果组装中位数 | 444 ms | 468 ms |

前测12秒，末次测量25秒。末次收到243组不同BEV结果，其中前视源图为242个不同帧，
左/右/后源图分别为240/232/230个不同帧；接口错误为零。吞吐量提高约95%。
延迟使用源图接收时间及缓存年龄估算，结果时间戳采于Qt预览编码之前，未包含Qt绘制，
也没有完成四路曝光时钟标定。这次主要改善帧率，未降低整体观测延迟。

## 改动

1. 本机相机读取、BEV合成和检测输出上限设为10Hz。J6M相机服务原有0.18秒发布间隔改为10Hz定时发布。
2. `four_camera_view.py`在本机18885端口提供`/gdc/0`、`/gdc/1`、`/gdc/2`。
   BEV复用采集程序已读取的NV12数据，原始像素、帧号、时间保留，缓存年龄继续累加。
   相同帧率下，三路ISX的板端传输由两次减为一次。
3. 四路JPEG由固定四线程池编解码，质量、尺寸、报文顺序和校验不变。
   取图与BPU推理并行，取图线程以20Hz读取本机缓存，只保留最新一组完整图像。
4. 当前`single_source`拼接直接复制归属相机的像素，省去逐帧浮点加权累加。
   投影映射、有效域、像素归属及原加权融合兼容路径保持。
5. Qt轮询由200ms改为100ms，有图和无图模式均优先使用`runtime/auto_pose_devel`的当前界面，
   解决无图模式继续加载旧Qt的问题。

前视1280×720、ISX 960×540、BEV 600×600及模型1280输入保持。原HBM、JPEG质量、阈值、
地面规则和标定文件保持。仍仅前视识别，四路地面过滤及后视车体排除有效，不显示过滤叠加，ZED深度关闭。

## 文件和部署

- 帧率：`config/four_camera_bev.json`的`preview_hz`，`config/bev_detector.json`的`max_processing_hz`。
- 采集：`scripts/four_camera_view.py`、`scripts/ground_camera_server.py`、`scripts/three_camera_bev.py`。
- 拼接、传输：`distribution/j6m_bpu_navigation/surround/`下的`ground_bev.py`、`jpeg_codec.py`、
  `ground_protocol.py`、`detection_views.py`、`preview_io.py`；推理主循环为`scripts/bev_yolo_server.py`。
- Qt：`src/application/autolabor_operator_gui/src/bev_preview_client.cpp`，入口选择为`scripts/conbine_live_session.py`。
- 当前资源：本机`runtime/surround_performance_20261110`，板端`/userdata/conbine_camera/surround_performance_20261110`。
  新目录复制原`surround_recalibrated_20261101`的manifest文件集合，仅更新`server.py`及其manifest哈希。
  标定和采集库逐项校验一致，原目录保留。`scripts/bev_perception.sh`默认指向新目录。

本轮重启当前无图IGO导航以加载Qt，之后只重启视觉链路进行调优，没有发送车辆目标、速度、清扫开始或录包命令。
雷达未上电时的定位等待维持原状。

## 检查与复测

在工程根目录执行：

```bash
bash scripts/bev_perception.sh status
python3 validation/vision_performance_20261110/measure.py /tmp/bev_fps_check 25

OPENBLAS_NUM_THREADS=1 PYTHONPATH=distribution/j6m_bpu_navigation /usr/bin/python3 -s -m unittest \
  surround.tests.test_parallel_preview surround.tests.test_ground_protocol \
  surround.tests.test_detection_views surround.tests.test_ground_filter \
  surround.tests.test_ground_detections surround.tests.test_ground_bev surround.tests.test_preview_io

bash scripts/build_auto_initial_pose.sh
```

42项Python检查和11项Qt报文检查通过，Qt检查包含当前实际BV02报文。并行/串行JPEG报文逐字节相同，
解码像素一致；旧/新拼接的完整图、四路投影层和有效区计数逐像素一致。
用户目录OpenCV 5.0的一项旧加权投影参考测试存在差异，修改前代码也能复现；实际BEV服务的OpenCV 4.2环境全部通过。

证据在`validation/vision_performance_20261110/`：`comparison.json`、`baseline/summary.json`、
`final/summary.json`、构建与检查日志、Qt截图及修改前文件副本。
后续降低延迟可优先处理ZED取图缓存和双机传输；有线网络尚未在本轮比较测试。
