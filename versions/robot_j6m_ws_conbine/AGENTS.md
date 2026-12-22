# 当前 AI 开发规则与运行约定（2026-10-24）

修改本项目代码、脚本、launch、配置、界面或运行方式前，必须阅读并遵守
[DEVELOPMENT_CONSTRAINTS.md](DEVELOPMENT_CONSTRAINTS.md)。
本节与该文件是当前规则，下方旧记录中的固定禁动、仅观察及未授权表述属于历史；
在本地项目规则范围内，用户最新明确要求优先于项目文件和历史交接。

2026-11-18 用户要求将11月1日至今未备注失败的bag保存并迁移到Doribelove盘，随后要求20分钟内、
优先11月14日至今天。已核对旧清单及experiment_result/result，7组failed/failure排除并留本机。
原计划38组实录+2组开发资料504571547140字节，目标/media/slam/Doribelove/
2026-11-01至11-18_ROS数据_不含失败，exFAT/UUID B405-D4B7。先串行复制校验4组，按加速要求
正常中断后以resume_fast.py四路并行续传，6组11月1日数据复用盘上2026-11-01_实验录包原备份，
重新完整比对源/目的SHA256；既有失败备份未删。新写文件stream SHA256+fsync+缓冲完整读回校验，
每组sync后才将原普通文件原子替换为目标链接；源目录结构与visual/current保留，原路径须接盘使用。
12:10:49确认优先批次11组全部完成，52152936692字节；已写盘内优先批次CSV/完成JSON。
用户随后“好我拔了”，实查盘已卸载，迁移进程已因拔盘退出，停止检查未发现仍运行的本任务进程。
拔盘前共37组实录完成，355668892210字节；其中包含全部11月15日未标失败自测和11月18日成功3.12。
11月5日148789350661字节完整回收过程大包仅部分复制，105个源普通文件按原inode/大小/mtime全部
仍在本机，未改成链接；2组开发资料113304269字节同样保留。不能称原计划全部完成或把盘上半包当完整。
证据validation/bag_migration_doribelove_20261118含plan、逐组receipt、priority_complete、
stopped_after_unplug及完整日志；progress已标stopped_after_user_unplug。旧串行migrate.log中的
KeyboardInterrupt为加速切换，不是数据丢失。桌面Doribelove迁移清单_20261118有CSV/JSON/说明。
最终总索引未及写盘，使用逐组receipt和本机清单；下次接盘核对未完成目录后再续传，勿直接重跑脚本。
导航/相机/录制保持关闭，无目标/机构动作，无提交推送。此条替代先前迁移运行中状态。

2026-11-18 用户要求“关闭完整导航”，已沿原conbine_live.sh stop正常停止
session-20261117_234044-2，主unit inactive/MainPID0，板端guardian_exit returncode0。
Qt、定位/规划/底盘接口、手机语音服务和本次临时AI/区域任务unit均退出；随后按原脚本依次停止
bev_perception、camera_bev、four_camera_view，相关unit全部inactive/MainPID0。
本机18880/18882/18883/18884/18888/18889及板端11583拒绝连接；板端只读进程检查未见对应
ROS/导航/FCOS/采集进程，本机相关Qt/相机/AI进程为空。四采集restore_state为closed=true、
sender_was_active=false，旧camera-link/sender均inactive，未改自启动配置。
两录制unit保持inactive，成功包localization/20261118_003917及其他现有数据保留，无新增删除。
原单客户端锁CLI只读查询清扫器未连接到192.168.0.197:50003，未发送机构动作，不能据此确认
机构物理状态；本次软件退出不代表整机断电。证据validation/navigation_shutdown_20261118。
本条替代此前完整导航/Qt/相机仍运行状态，旧session元数据仅供历史查询；无提交推送。

2026-11-18 用户“成功”，已正常停止并封存第4次完整录制
rosbags/自测3_12自然语言区域清扫_20261118_1米宽_第4次→localization/20261118_003917。
两录制unit均inactive/MainPID0，无.active；11bag（6ROS/5视觉）和5Qt视频索引/容器检查通过，
未全量解码。ROS00:39:24.998437～00:44:19.090618，共294.092180秒（4分54.1秒），约8.10GB。
metadata/finalization按用户判success/user_report；实际任务861f3da1为2×10m、每趟规划1m，
两条线/一次转场均完成，任务COMPLETE/active=false，“区域覆盖及返回起点导航完成”；手机
AI SUCCEEDED/6步全部结束/无error。保留开录别名“1米宽”，metadata额外记录实际2×10m及名称说明，
不把每趟1m误写为实际区域宽1m，不据此声称实物清除率。原完整回执phone_at_recording_end.json保留。
只停止录制，主导航session234044-2/MainPID790527、Qt和相机保持；本轮助手无目标/取消/机构动作。
证据validation/selftest312_recording_20261118_1m_attempt4，原包和失败记录保持，无提交推送。
本条替代上条持续录制状态；第3次仍为用户已要求删除状态。

2026-11-18 00:39:17 用户“快速开始录制”，已标准启动完整第4次录制
rosbags/自测3_12自然语言区域清扫_20261118_1米宽_第4次→localization/20261118_003917。
初检ROS bag178187983字节、视觉bag414011025、Qt视频9056433字节，Qt101帧/video_error=null，
views202帧/vision181帧且error=null，初检ready=true；metadata为3.12/attempt4/not_evaluated，
附已生效AUTO前后档部署记录及当前区域源码。主导航/Qt/相机保持，助手只开录/最小化自身终端，
没有发车、目标、取消或机构动作。当前持续录制；第3次按用户要求已删除，其他旧包保留，无提交推送。

2026-11-18 00:38 用户明确“关闭并删除录制”。已正常停止ROS与视觉录制，两unit均inactive/MainPID0，
随后仅删除当前第3次录制rosbags/localization/20261118_003057及其中文别名
自测3_12自然语言区域清扫_20261118_1米宽_第3次，清理指向它的runtime/localization_recording/current。
实际删除80文件/12,683,870,421字节（约12.68GB），包含本轮ROS/视觉bag、Qt视频及包内快照。
003057目录与两链接均不存在；000914、002507及20261117_235514等旧包保留，未扩展删除范围。
删除回执validation/delete_recording_20261118_003057/deletion.json仅保留名称/大小/操作信息。
主导航session234044-2/MainPID790527仍active，Qt/相机保持；无助手目标/取消/速度/机构动作。
本条替代上条录制持续状态，已删除包不得再称保留或可回放；无提交推送。

2026-11-18 用户重新明确“快速修改、允许倒车微调、完成任务优先”，撤销此前停止修改要求。
先读取当前92aafb4f任务，清扫/停盘/收杆完成，返回已ABORTED4；试图在线改档前任务已FAILED，
因此当次dynamic操作applied=false，未伪称已恢复。随后正常重载空闲区域/AI原unit为
autolabor-conbine-forward-display-20261117/PID1294811及ai-one-metre-20261118/PID1294820，
清扫、转场、返回全部direction0/AUTO，允许普通导航前后档；1m一条/30度及位置容差保持。
原12流程/装置测试已通过，不重复全量构建。主导航session234044-2、定位/Qt/相机/录制不重启。
按用户优先完成当前任务要求，单独用普通move_base action重新执行92aafb4f保存起点
[15.23336241243808,-6.439306852018238,-1.5556628671605435]的剩余返回；没有重新清扫/机构动作。
临时autolabor-conbine-return-recovery-20261118仅本次回程，原任务FAILED保留；IGO/Hybrid实读
direction_mode0，全局success=true且规划倒车距离2.46533m，非已实走距离。00:36:11 Qt日志明确
发布空GoalID取消全部目标，恢复goal收到PREEMPTED2，临时unit正常退出并恢复原profile；未成功返回，
未覆盖现场取消或自动重试。新的区域节点IDLE，手机parse/control恢复/AI IDLE，等待操作者新指令。
持续录制003057不停止，证据validation/coverage_auto_direction_live_20261118含旧状态、在线改档
未执行原因、重载、独立返回目标/轨迹/回执及取消日志来源。README/SWEEP_DEVICE_VOICE同步，
磁盘AUTO草稿现已生效，本条替代下条未加载状态。原数据保留，无提交推送。

2026-11-18 用户中止改动“ 不改了 ”后再次要求“开始录制”。已停止继续修改/部署；此前AUTO前后档
改动只写入relative_coverage节点/几何及语义源码，未重载到实车，当前仍为AI1007686/区域1007846
原运行版本。不要把磁盘草稿当作已生效，也不要自行继续这项被中止的修改。草稿原文件备份
backups/coverage_auto_direction_20261118，保留待明确要求处理，本轮无运行参数调整或重启。
先正常封存上一失败第2次包002507：ROS00:25:14.931076～00:30:56.172790，共341.241714秒，
约9.54GB；12bag/6Qt视频索引容器通过，无.active，failed/user_report；任务f82f63e2完成单条
清扫及停盘收杆，返回收到ABORTED4，不据此推断碰撞原因。原始日志保留于包及validation/
selftest312_recording_20261118_1m_attempt2，助手未发目标/取消/机构动作。
00:30:57新开rosbags/自测3_12自然语言区域清扫_20261118_1米宽_第3次→localization/20261118_003057。
ROS录制active/MainPID1251568，视觉active/MainPID1251607；初检ROS214385936→331561469，
视觉473978480→712152896、Qt19872605→32300821字节；Qt186帧/video_error=null，四路和BEV
源新鲜/error=null。新包not_evaluated，metadata明确运行未变及AUTO草稿未加载，assets/loaded_*
取自上次实际运行源码快照，避免误存草稿为部署版。主导航session234044-2/Qt/相机保持，
当前持续录制等待用户任务及结束；旧包全保留，无提交推送。

2026-11-18 00:25:07 用户“开始录制”，已标准启动完整录制
rosbags/自测3_12自然语言区域清扫_20261118_1米宽_第2次→localization/20261118_002507。
ROS unit active/MainPID1194296、视觉unit active/MainPID1194338；初检ROS bag131855473→236870652，
视觉bag304430845→514349091、Qt视频3155313→5379165字节。Qt131帧/video_error=null，views/vision
新帧持续写入/error=null；MV01实含前左右后四路与BEV，序列间隙原样保留。metadata为3.12/attempt2/
not_evaluated，保存源码、初检、桌面图；开录只读task_at_recording_start为旧f0dd38ea CANCELED/
active=false，不当作新任务启动。导航session234044-2/Qt/相机保持，助手仅开录及最小化自身终端，
未发目标/取消/速度/机构动作。当前持续录制，等待用户开始及结束；前两失败包均保留，无提交推送。

2026-11-18 用户“结束，标记失败”，已标准停止封存
rosbags/自测3_12自然语言区域清扫_20261118_1米宽→localization/20261118_000914。
ROS/视觉录制均inactive/MainPID0，无.active；18bag（9ROS/9视觉）和9Qt视频索引/容器检查通过，
未全量解码。ROS00:09:22.260371～00:18:05.857946，共523.597575秒（8分43.6秒），
约13,965,763,200字节/13.97GB。recording.json/finalization按用户判定failed/user_report。
时间范围内两relative_coverage任务均1×10m/单条且completed_swaths=1：a8ab8bed最终FAILED/
“导航动作结束：4”；f0dd38ea封存快照RETURNING/active=true，未称完整返回成功，也不凭状态码
推断原因。快照和录后只读状态分别保留。补存当前重载AI/coverage、装置与手机日志。
本轮仅停止录制，无助手目标/取消/速度/机构动作；主导航session234044-2保持active/MainPID790527，
Qt及相机保持。证据validation/selftest312_recording_20261118_1m，原失败包/地图/模型不删不改，
无提交推送。本条替代上条持续录制状态。

2026-11-18 00:09:14 用户“开始录制”，已沿标准完整录制入口启动
rosbags/自测3_12自然语言区域清扫_20261118_1米宽→localization/20261118_000914。
ROS录制active/MainPID1048469、视觉录制active/MainPID1048508，ROS/视觉bag和Qt视频均增长；
Qt5fps初检47帧、video_error=null，views/vision新鲜且error=null；实包含front/left/rear/right及BEV。
metadata标3.12/relative_coverage/not_evaluated，拟1×10m、每趟1m及新到点容差；这些是本次计划设置，
不代表用户任务已开始。附当前源码、部署节点、初检及Qt桌面图，最小化本助手终端以露出Qt。
主导航session234044-2、地图/定位/相机/模型不改，助手仅开录，未发任务/速度/机构动作。
当前持续录制等待用户手机发令及结束，上一失败包及所有旧数据保留，无提交推送。

2026-11-18 用户判刚才3.12失败并要求停止、允许容差，随后明确每趟规划1m、语音1m宽只走一条。
已标准停止封存rosbags/自测3_12自然语言区域清扫_20261117_混合A星→localization/20261117_235514，
ROS23:55:23.108750～23:59:02.605632，共219.496881秒、约6.27GB；8bag/4Qt视频索引容器通过，
无.active，metadata/finalization标failed/user_report。录后任务CANCELED/active=false，装置OFF，
助手原cancel_task接口回执“当前没有活动AI任务”，未重复发机构动作/收杆/返航/新目标。
原任务cebc910c第一条完成，首次换行0.2m/.15rad（8.59度）过严：末位姿约.0487m/20.81度，
23:57:49全局terminal_pose_missed后反复.8s搜索超时；IGO valid=true/v0/goal_reached=false，
并非已经收到自动ABORTED。录制内仍TRANSIT；23:59:08后的取消位于录制外，独立post状态保留。
只改RelativeCoverage任务容差：换行.30m/至少30度，直段/返回原位置（当前.50m）/至少30度，
返回复核与实际生效一致；任务结束恢复原IGO参数，3.5和普通导航不改。几何按每趟规划1m、间距1m，
1m宽一条/2m宽两条，首条角点沿长边。规划宽度独立于历史实测刷宽.65m，原面积统计/车廓不改。
10几何/编排/真实残差与12装置周期/编排检查通过，未实车验证新容差整圈效果。
只重载空闲区域节点autolabor-conbine-forward-display-20261117/PID1007846与AI节点
autolabor-conbine-ai-one-metre-20261118/PID1007686，PartOf/BindsTo主导航；主session234044-2及Qt/
定位/手机保持，原parse/control恢复。1×10地图显示只发预览不发目标，新实验由用户语音启动，
当前未录包。证据validation/relative_coverage_failure_20261118、备份backups/relative_coverage_tolerance_20261118，
README/SWEEP_DEVICE_VOICE/RELATIVE_COVERAGE_TOLERANCE报告同步，无提交推送。

2026-11-17 23:55:14 用户“开始录制完整包”，已沿标准record_cleaning_experiment.sh启动
rosbags/自测3_12自然语言区域清扫_20261117_混合A星→localization/20261117_235514。
ROS unit active/MainPID919674、视觉unit active/MainPID919714；初检ROS bag59,123,644→203,876,387，
视觉bag164,430,151→469,555,887、Qt视频5,724,391→19,328,054字节，Qt113帧且video_error=null。
views/vision新帧持续写入且error=null，MV01实含front/left/rear/right和BEV ground，保留采样序列间隙，
不称无损全帧录制。Qt首帧提取成功，包内assets/qt_initial_frame.png；元数据标3.12/relative_coverage/
not_evaluated，附实际部署SHA、当前几何与节点源码。导航session234044-2/Qt/相机不重启，
助手仅开录，未发目标/速度/机构动作；当前持续录制，等待用户现场任务及结束指令。
证据包内initial_recording_check.json与views_metadata_at_start，旧数据保留，无提交推送。

2026-11-17 用户要求语音区域清扫增大间距、角点出发、向左展开、前进转场并允许端部外转场，
特别重申清扫行驶路线全程由Hybrid A*生成。现2×10m为4条交替朝向条带、3次前进转场，间距.60m，
首帧base_link为右下角，+X长边/+Y向左；全部清扫滚动目标、换行和返回均为普通Hybrid目标，
use_direct_reference=false，未给IGO下发几何条带直跟参考。IGO任务direction=1，退出恢复原配置。
六步首帧固定→伸杆2秒启盘→覆盖转场→停盘→收杆2秒→返回保留。有效R1.64、车廓与速度不改。
Hybrid增加仅前进模式下的CSC/CCC解析候选及前进最短路基线，仍走原全车廓/曲率/代价检查；
原AUTO/倒车分支不改。独立构建通过；开阔快照4直段/3转场/返回均成功，零倒车/密采样违规；
真实冻结地图原起点第二转场和返回.8s内未求得，沿原朝向+3m布局8段成功、零违规；+5m布局有失败
且一转场密采样违规，原结果均保留，未推荐+5m或称实车完成。端部建议预留6.24m，仅显示非障碍围栏。
浅灰细线为条带，粗紫色仅来自实时ordinary_plan，细紫框为该规划的车体占用范围；空规划清旧路径。
8几何/流程、10装置周期/流程及5状态竞态检查通过，最终加强断言确认无reference/enforced执行请求。
标准有图重启session-20261117_234044-2/MainPID790527，8月29日室内图；保存真实map-base并经原ICP
接口恢复LOCALIZED，自动初值IDLE/attempt0。板端move_base154225实际/proc/root映射库SHA
a0f3c53e79c9225a0164d22d197042775ddbc55ba6e9cfc318ff795104090ac7，与新构建一致；4Hz/20Hz。
最后仅重载空闲relative_coverage显示节点为autolabor-conbine-forward-display-20261117/MainPID880992，
PartOf/BindsTo主导航，定位/Qt/手机不再重启。手机connected/ASR READY/parse与control true/AI IDLE，
任务IDLE、无活动目标、两录制inactive。最新TF显示车位较冻结图已移动约2.8m且航向变化，建议起点
标记是旧快照+3m参考，不代表助手开车或新当前位置已完成规划验证；下次语音仍取真实当前角点。
本轮未发运动/机构/录包命令。新前进周期尚无实车完成结论；旧五条倒车周期的用户COMPLETE记录保留。
备份backups/forward_corner_coverage_20261117，证据validation/forward_corner_coverage_20261117，
README/SWEEP_DEVICE_VOICE及同名报告同步；原地图/包/模型/其他修改保留，无提交推送。

2026-11-17 用户要求启动室内有图导航，已沿navigation_mode.sh igo mapped --global-planner hybrid_astar
正常停开，当前session-20261117_230755-2/live PID498828；8月29日室内通道地图
map_20260829_221335_gimp_cleaned（1311×670格、0.1m），原不可变板端地图与默认mapless配置不改。
通过原auto_initialize接口仅调用一次，自动LOCALIZED且原clear_costmaps成功；复核ICP overlap.9842/
RMSE.1728是配准指标，不当作实尺定位误差。Hybrid4Hz/IGO20Hz/.96/.48及底盘链正常，Qt地图实见。
发现relative_coverage先于有图move_base参数启动，构造时误用camera_init。RectangleTrack仅将缺省
frame改为从启动前已有/conbine/session.mapping_mode选择map/camera_init，已有global_frame优先。
语法检查及实际重载确认frame=map；空闲relative/rectangle/cleaning分别正常退出并使用临时
autolabor-conbine-mapped-{relative-coverage,selftest-experiment,selftest-cleaning}-20261117 units重载，
PartOf/BindsTo当前主导航；本次局部重载未再重启主导航/定位。备份backups/indoor_mapped_start_20261117。
手机connected、独立ASR READY、原parse/control已恢复、AI IDLE，Qwen ready，前视FCOS BPU live。
两录制inactive，无活动目标；助手未发送清扫目标/机构动作或开录。用户此前2×10周期已实际启盘2秒、
完成1条清扫线后第二条转场收到取消，原记录及before_phone.json保留，不称完整周期通过。
证据validation/indoor_mapped_start_20261117含启动日志/实际状态/Qt截图，旧地图/包/模型均保留，
无提交推送。本条替代此前无图session及三cycle临时unit运行状态，后续实验由用户开启。

2026-11-17 用户明确要求“清扫车头正前方宽两米长十米，完成后返回本次起点”联动首帧路线、
伸杆2秒启盘、全部覆盖转场、结束收杆。已部署完整六步：prepare_relative_coverage记录真实
camera_init起点并保存/显示几何→start_sweep_device(extend_seconds=2)→start_relative_coverage
复用首帧→stop_sweep_device等OFF→retract_sweep_device(duration_s=2)等ROD_DONE→return。
2×10生成5条清扫线/4次转场；青色实线、紫色虚线转场端点示意，后者非碰撞可行路径承诺。
覆盖用既有set_reference_path软参考接口，转场释放参考后用原Hybrid倒车连接；完整避障保持，
速度/车廓/模型/地图未改。Qwen只提交经原语义验证的覆盖/返回高层任务，本地按用户本次配置
展开装置周期；显式装置指令/否定/其他任务不自动套用。Qt单独组合启动仍3秒，原2/3秒杆按钮兼容。
失败/取消释放本次区域任务并关本任务仍持有的盘，不伪称收杆或返回完成。收杆2秒为与伸出一致的
实现假设；设备无杆位置反馈。15原worker、23原agent、8原coverage、5状态竞态和8新定向检查通过；
原状态竞态fixture因新预览少route_pub，补隔离preview后5项通过；旧失败日志保留。本机真实Qwen
解析预览16.28秒，得到全部六步，使用mock工具后端且execute=false，无实车发令。
只重载空闲AI/relative_coverage/装置节点为临时PartOf/BindsTo主导航unit
autolabor-conbine-ai-cycle-20261117/PID407962、coverage-cycle/PID408126、device-cycle/PID408499；
主导航仍session-20261117_221649-2/PID63616，Qt/手机64954/Qwen/定位原点不重启。恢复原parse/control，
手机connected/ASR READY，任务IDLE，无活动目标，start_2s/retract_2s/reference服务在线。
eth0实际status查询成功state0，旧装置正常shutdown也回读OFF且previous_state0/motor_command_sent=false，
无助手伸杆/收杆/切盘/发车动作。旧节点此前用户手动retract_2s回执保留于旧日志，非本次助手动作。
两录制inactive，等待用户在手机提交该语音；未运行2×10完整实车周期，未自动录包。
证据validation/front_coverage_cycle_20261117、备份backups/front_coverage_cycle_20261117；README及
docs/SWEEP_DEVICE_VOICE.md同步，无提交推送。本条替代上条旧两个reload unit/PID，原1×3失败及后续
用户1×3导航COMPLETE任务20261117_223900_6a1c25ee保留；不把后者称为新装置周期实测成功。

2026-11-17 用户手机3.12的1×3m覆盖在22:28:38误报“本次区域任务状态不可用或编号变化”。
实存任务222837_5d8852ed已接收PREPARING，随后被AI异常清理取消，completed_swaths=0；手机原文、
计划和失败事件完整复制至validation/selftest312_status_race_20261117，原记录保留。旧后端仅检查
状态新鲜度，服务ACK后读到缓存IDLE/前轮任务就误判；隔离检查精确复现同一AgentError。现后端
在原2.5s窗口等匹配run_id，节点在start/return回执前立即发布状态；未到达状态/异任务仍失败，
当前任务真实FAILED立即保留，无伪造成功。5项新竞态检查通过，原8项几何/编排通过；原首目标>7.9m
断言不适用当前滚动前瞻（实际5.108m），改为独立检查首目标在车前首清扫线上且未越清扫终点，
旧断言失败日志保留。无实车发车测试。源码备份backups/selftest312_status_race_20261117。
仅正常SIGINT退出空闲AI/relative_coverage并用两个临时PartOf/BindsTo主导航unit重载：
autolabor-conbine-ai-reload-20261117/MainPID224097、autolabor-conbine-coverage-reload-20261117/MainPID224254；
沿原手机网关进程读取同一session环境/令牌（不输出秘密），恢复原parse/control授权。主导航仍
session-20261117_221649-2/MainPID63616，Qt/Qwen/手机ASR/定位/相机未重启，定位原点未重置。
下次标准完整启动直接加载修复源码；停止主导航同时停止这两个临时unit。助手未自动重发指令、
未发车速/机构动作、未开录；等待用户手机重试，尚无修复后3.12实车完成结论。无提交推送。

2026-11-17 用户准备3.12自然语言任务分解，要求启动无图完整导航、手机App发令并推荐可用语音。
已按标准conbine_live.sh start --mapping启动session-20261117_221649-2，主unit active/MainPID63616，
Qt实际标题为IGO局部规划·无图定位。重启后板卡10.100直连不通，1.100经wlan0可通；按此前方式
仅用NM device modify恢复wlan0两条/32运行时路由，未改持久profile/默认网关。板端可达MID360与本机；
正常停止开机legacy camera-link/sender及板端receiver（未disable），标准四路采集与前视FCOS BPU均live。
实读camera_init定位/TF新鲜、scan与LIO约10Hz/IMU约200Hz、有效scan1292点，底盘96%/四急停false；
启动早期CAN参数未取到的inf日志随后恢复反馈，未通过默认假值绕过。Hybrid4Hz/IGO20Hz、.96/.48保持。
手机18889说明页200、18888经原CA认证状态connected=true、手机独立ASR READY、Qwen3-VL-8B ready。
按本次手机执行任务要求通过原接口开启parse/control，当前IDLE/task_active=false，无本机麦克风授权。
真实本地Qwen仅plan+mock检查“请清扫车头正前方宽一米、长三米的区域，完成后返回本次起点。”，
18秒解析为start_relative_coverage(width_m=1,length_m=3)→return_to_coverage_start，未执行实车任务；
区域覆盖节点IDLE，刷具仍需单独操作，eth0当前无物理链路。本轮未发目标/速度/装置动作，未开录；
两录制unit inactive，等待用户明确开始录制及手机发令。不把解析验证当作3.12实车通过。
证据validation/selftest312_prepare_20261117含路由、实时状态、语义计划、手机授权回执和Qt截图。
原地图、模型和全部录包保留，无提交推送。本条替代11月15日导航关闭状态。

2026-11-15 自测录制结束后用户要求关闭完整导航。已正常执行conbine_live.sh stop，主unit
autolabor-conbine-live inactive/MainPID0，板端session045924-2 guardian_exit returncode0；Qt、定位/
规划/底盘接口随原流程退出。随后依次停止bev_perception、camera_bev、four_camera_view；本机相关
unit均inactive/MainPID0，板端没有对应ROS/FCOS/采集进程，11583及本机18880/18882/18884拒绝连接。
四采集退出按其restore_state恢复了历史j6m-b-camera-sender（was_active=true），已再用原systemctl
正常停止该ZED发送服务；与旧camera-link均inactive，未disable或更改自启动配置。
原单客户端锁CLI只读查询清扫器成功，state0/电机关闭，未发电机切换或拉杆动作。两录制已停止封存，
本轮无重新录制或数据删除。设备软件停止不代表整机物理断电；j6m-b-clock等无关服务保持。
证据validation/navigation_shutdown_after_selftests_20261115含板端退出/进程、装置回读及最终units状态。
本条替代此前完整导航/相机仍运行状态，旧session.json仅保留历史会话元数据，不能据此判导航运行。
所有地图、模型、实验包和代码保留，无提交推送。

2026-11-15 用户“结束标记成功”，已正常封存rosbags/自测3_1清扫效果_20261115_第2次→
localization/20261115_065211。实际ROS和autolabor-conbine-cleaning-visual-record均inactive/MainPID0，
无.active；16bag（8ROS/8视觉）和8Qt视频索引/容器检查通过，未全量解码。ROS跨度06:52:18.839420～
06:59:43.452431，共444.613011秒（7分24.6秒），约10098820277字节/10.10GB。
recording.json/finalization按用户现场判定标success/result_source=user_report；封存的selftest_rectangle/
selftest_cleaning任务目录中，没有时间与本轮录制重叠的任务，因此actual_task_modes=[]、expected_task_started
为false；不凭此断言没有现场清扫，不伪称专用3.1自动任务完成或实测清除率。所有ROS/视觉/Qt原始数据保留。
仅停止录制，导航session045924-2/Qt/相机保持运行，助手未发目标/速度/取消或装置动作。
证据validation/selftest31_recording_20261115_attempt2；第一次及旧包保留，本条替代持续录制状态，无提交推送。

2026-11-15 06:52:11 用户准备3.1并明确“开始”，已启动完整第2次录制
rosbags/自测3_1清扫效果_20261115_第2次→localization/20261115_065211。实际ROS录制unit
autolabor-conbine-localization-record及视觉unit autolabor-conbine-cleaning-visual-record均active，
初检ROS bag69273084→101701855字节，视觉bag和Qt视频同步增长，状态无error；包内initial_recording_check。
metadata标3.1/expected_task_mode=selftest_cleaning/attempt2/not_evaluated，附准备状态、BPU和装置只读查询。
准备时3.1 preview成功、任务IDLE、定位/雷达/观测在线、四急停false；专用eth0已连通，原status查询
控制器回报state0，未发送动作。ROS最近装置回执为操作者extend_3s成功、ROD_DONE，不视为盘已开启。
助手仅开录，无目标/速度/清扫盘/拉杆指令，导航session045924-2保持。等待用户Qt开始3.1及现场装置操作，
当前持续录制等待结束；第一次成功包及其他旧数据保留，无提交推送。

2026-11-15 用户已接清扫装置并要求检查连接。实际eth0 UP/LOWER_UP，192.168.0.50/24，
192.168.0.197直连eth0；ping2/2回复约.3ms，ARP为00:90:b2:b8:c5:2e。使用原单客户端锁CLI
`sweep_test.py status --json --ip 192.168.0.197 --port 50003 --timeout 2 --lock-dir /tmp`只读查询成功，
TCP真实应答state=0（装置关闭）、motor_command_sent=false，查询后正常断开。未发送电机启停/拉杆
动作，不将查询成功当作机构实物动作测试。Qt/ROS缓存UNKNOWN可能仍保留，因为此CLI查询不伪造发布
最近动作回执；实际硬件连通已确认。证据validation/sweep_device_connected_20261115/query.json及.log。
导航/录制/网络配置均未改。本条替代此前eth0无物理链路的状态，原数据保留，无提交推送。

2026-11-15 用户“结束，记录成功”，已正常封存rosbags/自测3_1清扫效果_20261115→
localization/20261115_060802。实际ROS和autolabor-conbine-cleaning-visual-record均inactive/MainPID0，
无.active；10bag（5ROS/5视觉）和5Qt视频索引/容器通过，未全量解码。ROS跨度06:08:11.521974～
06:12:34.725285，共263.203311秒（4分23.2秒），约5.94GB（追加录后状态前5936148738字节）。
recording.json/finalization按用户现场判定标success/result_source=user_report。时间范围内实际任务
060832_063a6d为fixed_tracking，封存时TRACKING、随后只读状态COMPLETE/active=false；3.1专用
selftest_cleaning仍IDLE，未生成任务目录，actual_task_modes和expected_task_started_in_recording=false
如实保留，不能据本包声称自动视觉回收任务完成或统计实物清除率。录后状态独立保留，未覆盖封存快照。
仅停止录制，导航session045924-2/Qt/相机保持，无助手目标/速度/取消/机构动作，清扫装置现场操作由用户。
证据validation/selftest31_recording_20261115，旧包全部保留，无提交推送。本条替代上条持续录制状态。

2026-11-15 06:08:02 用户准备3.1并明确“开始”，已启动完整录制
rosbags/自测3_1清扫效果_20261115→localization/20261115_060802。实际ROS录制unit
autolabor-conbine-localization-record及视觉unit autolabor-conbine-cleaning-visual-record均active，
初检ROS bag170418066→199886710字节，视觉bag和Qt视频同步增长，状态无error；包内initial_recording_check。
metadata标3.1/expected_task_mode=selftest_cleaning/attempt1/not_evaluated。preview_cleaning成功，32×3.6
参考与20m布点段已发布；ICP LOCALIZED，四路与前视FCOS BPU live，实际/selftest_cleaning/observations
收到新观测。准备时任务IDLE/active=false；清扫装置eth0显示NO-CARRIER，ROS装置状态UNKNOWN/未操作，
已明确告知用户，未假称刷盘已开或执行任何装置命令。清扫盘由操作者单独开启，用户Qt“开始3.1巡线回收”。
助手只开录及预览，无目标/速度/机构动作。导航session045924-2不改，当前持续录制等待结束；
准备证据validation/selftest31_recording_20261115/preparation.json与包内同份，旧数据保留，无提交推送。

2026-11-15 用户“结束，标记成功”，已正常封存rosbags/自测3_7动态避障与急停_20261115→
localization/20261115_051013。实际ROS和autolabor-conbine-cleaning-visual-record均inactive/MainPID0，
无.active；6bag（3ROS/3视觉）和3Qt视频索引/容器通过，未全量解码。ROS跨度05:10:20.922383～
05:12:35.687001，共134.764618秒（2分14.8秒），约3058890066字节/3.06GB。
recording.json/finalization按用户现场判定标success/result_source=user_report；原任务051053_4ae432
为straight20，日志最终FAILED/“避障导航无法继续：4”，未自动完成，原状态完整保留，未将现场急停实验
成功解释为20m终点完成，也未据状态码推断中止原因。仅结束录制，导航session045924-2/Qt/相机保持，
助手未发目标/速度/取消/机构动作。检查validation/selftest37_recording_20261115；原数据不删不改，
本条替代上条持续录制状态，无提交推送。

2026-11-15 05:10:13 用户准备3.7动态避障与急停并明确“开始”，已启动完整录制
rosbags/自测3_7动态避障与急停_20261115→localization/20261115_051013。实际ROS录制unit
autolabor-conbine-localization-record及视觉unit autolabor-conbine-cleaning-visual-record均active，
初检ROS bag160830419→188873220字节，视觉bag和Qt视频同步增长，状态无error，包内initial_recording_check。
metadata标3.7/expected_task_mode=straight20/attempt1/not_evaluated，附selftest_preparation。
准备时任务IDLE、无活动目标、ICP LOCALIZED、实时障碍层均enabled，四路live；chassis_info四急停false，
原coverage chassis_ready/avoidance_ready=true。可选chassis_monitor单次5s未获消息，准备文件如实记录，
未新增门控/改急停或将缺该帧当系统不就绪。用户点击“开始20米直线”发车，助手只开录，无目标/速度/机构。
导航session045924-2不变，当前持续录制等待用户结束，旧数据保留，无提交推送。

2026-11-15 用户“结束，标记成功”，已正常封存rosbags/自测3_6静态避障_20261115→
localization/20261115_050310。实际ROS和autolabor-conbine-cleaning-visual-record均inactive/MainPID0，
无.active；6bag（3ROS/3视觉）和3Qt视频索引/容器通过，未全量解码。ROS跨度05:03:17.006207～
05:06:03.612821，共166.606614秒（2分46.6秒），约3.74GB（追加状态前3744402085字节）。
recording.json/finalization按用户现场判定标success/result_source=user_report。实际任务050336_6f59f9
为straight20，封存时状态TRACKING，随后只读复核FAILED/active=false，detail“避障导航无法继续：4”，
参考进度20m；不把参考进度冒充实车终点到达。封存时快照和录后状态分别保留，后者task_after_recording.json
及finalization.post_recording_task_observation，不覆盖用户成功判定、不伪称自动完成。未进一步诊断/调参。
仅停止录制，导航session045924-2/Qt/相机保持，助手未发目标/速度/取消或机构动作。
检查及日志validation/selftest36_recording_20261115；原包保留，无提交推送。本条替代上条持续录制状态。

2026-11-15 05:03:10 用户准备3.6静态避障并明确“开始”，已启动完整录制
rosbags/自测3_6静态避障_20261115→localization/20261115_050310。实际ROS录制unit
autolabor-conbine-localization-record及视觉unit autolabor-conbine-cleaning-visual-record均active，
初检ROS bag45392646→76085932字节，视觉bag和Qt视频同步增长，视觉/视频状态无error；包内initial_recording_check。
metadata标3.6/expected_task_mode=straight20/attempt1/not_evaluated，附selftest_preparation。
准备时20m直线preview成功、IDLE/active=false，定位与雷达、四路正常；用户点击“开始20米直线”发车。
助手只开录，未发目标/速度/机构动作，导航session045924-2保持；当前持续录制等待结束。
旧实验和地图/模型均保留，无提交推送。本条替代上一等待开录状态。

2026-11-15 用户新增车头20m直线参考并要求车辆运动选项，已实现straight20模式，Qt测试页首行
“前方20米直线 · 到终点停车”，预览/开始/停止，服务preview_straight20/start_straight20及原cancel。
开始时按真实车位与朝向生成135点/20m单程线，执行期间固定；沿原滚动净空目标/Hybrid4Hz/IGO20Hz
实时避障，终点停车，不返回、不测P点、不自动开刷/录包。沿用.96/.48速度及连续终点.5m/45度，
新直线入口从出发保留障碍层，不调用环线2s忽略窗口。新START/FINISH/方向箭头，与矩形切换删除
本节点旧标注；状态和完成记录区分单程与环线。4项定向无硬件检查及Qt构建通过；旧几何测试含历史
坐标断言，未泛跑整套。真实preview确认20m/135点/7个直线Marker及IDLE，验证脚本首次漏导入Marker
的NameError仅发生在诊断脚本，补导入后通过，生产无该错误。
正常重启当前车库2有图配置至session-20261115_045924-2/MainPID840686；保存实测map-base经原ICP
恢复LOCALIZED，自动初始化IDLE/attempt0，无重叠搜索。3.5原固定anchor SHA0b9f...e1ab保持。
证据validation/straight20_20261115，源码备份backups/straight20_20261115；README/自测说明同步。
助手没有发车/速度/机构/开录，尚无新20m实车结果；用户随后要求准备3.6静态避障，按该直线模式准备，
计划名自测3_6静态避障_20261115，准备文件validation/selftest36_recording_20261115/preparation.json。
两录制inactive，等待用户明确“开始”才录制，不自动发车。原地图/模型/旧包保持，无提交推送。

2026-11-15 用户“结束，标记成功”，已正常封存rosbags/自测3_9循迹覆盖_20261115_第4次→
localization/20261115_045104。实际ROS和autolabor-conbine-cleaning-visual-record均inactive/MainPID0，
无.active；6bag（3ROS/3视觉）和3Qt视频索引/容器通过，未全量解码。ROS跨度04:51:13.489685～
04:53:54.489037，共160.999352秒（2分41秒），约3690786026字节/3.69GB。
recording.json/finalization按用户现场判定标experiment_result=success/result_source=user_report。
录制内实际任务045125_0290ce为fixed_tracking/COMPLETE，完整返回、跳过0辅助点；actual_task_modes及
expected_task_started_in_recording=false如实保留，不将其写成3.9专用S门点入口。全部原数据和第3次失败包保留。
仅结束录制，导航session040308-2/Qt/相机保持运行，未发目标/速度/取消或机构动作。
证据validation/selftest39_recording_20261115_attempt4；本条替代上条持续录制状态，无提交推送。

2026-11-15 04:51:04 用户准备3.9并明确“开始”，已启动完整第4次录制
rosbags/自测3_9循迹覆盖_20261115_第4次→localization/20261115_045104。实际ROS录制unit
autolabor-conbine-localization-record及视觉unit autolabor-conbine-cleaning-visual-record均active，
初检ROS bag4117→69554737字节，视觉bag和Qt视频同步增长，视觉/视频状态无error；包内initial_recording_check。
metadata标3.9/attempt4/not_evaluated，附selftest_preparation。准备时preview_s_bend成功、IDLE/active=false，
ICP LOCALIZED、雷达新鲜、四路live，入口(16,3.6)/出口(1.8,3.6)已标注；3.9点击开始时按车位固定路线。
等待用户Qt“开始3.9”，助手只开录，未发目标/速度/机构动作。导航session040308-2不变，当前持续录制
等待用户结束；上次第3次失败包和全部旧数据保留，无提交推送。

2026-11-15 用户“结束，标记失败”，已正常封存rosbags/自测3_9循迹覆盖_20261115_第3次→
localization/20261115_044549。实际ROS和autolabor-conbine-cleaning-visual-record均inactive/MainPID0，
无.active；8bag（4ROS/4视觉）和4Qt视频索引/容器通过，未全量解码。ROS跨度04:45:56.887040～
04:49:19.970423，共203.083383秒（3分23.1秒），约4552988754字节/4.55GB。
recording.json及finalization明确experiment_result=failed/result_source=user_report，原数据全部保留。
录制区间实际任务044616_055251为fixed_tracking/COMPLETE，未启动3.9专用S门点任务；actual_task_modes
及expected_task_started_in_recording=false如实记录，任务完成回执不覆盖用户失败判定，不将模式差异冒充失败原因。
仅结束录制，导航session040308-2/Qt/相机保持运行，未发目标/速度/取消或机构动作。
检查脚本和输出validation/selftest39_recording_20261115_attempt3；本条替代上一持续录制状态，无提交推送。

2026-11-15 04:45:49 用户准备3.9并明确“开始”，已启动完整第3次录制
rosbags/自测3_9循迹覆盖_20261115_第3次→localization/20261115_044549。实际ROS录制unit
autolabor-conbine-localization-record及视觉unit autolabor-conbine-cleaning-visual-record均active，
初检ROS bag44927297→73959187字节，视觉bag和Qt视频同步增长、状态无error，包内initial_recording_check。
metadata标3.9/attempt3/not_evaluated，附selftest_preparation；准备时preview_s_bend成功、IDLE/active=false，
ICP LOCALIZED、雷达新鲜、四路live，S入口(16,3.6)/出口(1.8,3.6)已标注。3.9仍点击开始时按车位固定
32×3.6路线，不使用3.5持久anchor；等待用户Qt“开始3.9”，助手未发目标/速度/机构动作。
导航session040308-2不改，当前持续录制等待用户结束；此前3.5和两次3.9包保留，无提交推送。

2026-11-15 用户“结束”后已正常封存3.5录制：rosbags/自测3_5定位精度_20261115→
localization/20261115_043457。实际ROS和autolabor-conbine-cleaning-visual-record均inactive/MainPID0，
无.active；12bag（6ROS/6视觉）及6Qt视频索引/容器检查通过，未全量解码。ROS跨度04:35:10.994734～
04:40:27.933694，共316.938960秒（5分16.9秒），封存约7035460548字节/7.04GB。
只按录制时间交集筛选任务：043538_de522f失败未到P点；043541_c3e25b记录P1～P4均完成，最终
return_origin因目的点完整车廓被占用或超出地图FAILED。未把同session的早期040909完成任务计入本次。
recording.json标stopped，experiment_result仍not_evaluated，未替用户判断实尺定位精度或自测通过。
包内finalization记录任务和文件清单，检查脚本/输出validation/selftest35_recording_20261115。
仅结束录制，导航session040308-2/Qt/相机保持运行，未发目标/速度/取消或机构动作；原数据保留。
本条替代上一条持续录制状态，无提交推送。

2026-11-15 04:34:57 用户准备3.5并明确“开始”，已启动完整录制
rosbags/自测3_5定位精度_20261115→localization/20261115_043457。实际ROS录制unit
autolabor-conbine-localization-record及视觉unit autolabor-conbine-cleaning-visual-record均active，
本次标准脚本已正常运行，不是旧临时conbine-cleaning-visual-record。初期ROS订阅建立时bag只有4117字节，
随后实读111836454→131006996，视觉bag和Qt视频同步增长、状态无error；initial_recording_check保留两次检查。
metadata标3.5/attempt1/not_evaluated，包内附准备状态和固定anchor。准备时ICP LOCALIZED、雷达新鲜，
已preview_precision，3.5固定路线/四点停车/15度正确，任务IDLE、无活动目标。等待操作者Qt“开始3.5”，
助手只开录，没有发目标/速度/机构动作。导航session040308-2保持，当前持续录制，等待用户结束。

2026-11-15 用户报告P3附近再次转向，并要求保存现有固定路线、新增P点不停的独立按钮。实读任务
035301_a2d1a6：03:56:09.424绕行切回参考线后，全137点P2→P3旧路径重新交给IGO，局部目标退到
约8.72m外旧弯道，随后再次绕行/调姿；有非零线速度，不是零线速原地转命令。已告知并通过原
cancel结束本轮，原轨迹/日志保留。global记录reference_begin_，首次绑定或接回只交付最近索引后的
剩余参考，之后4Hz保持同片段；完整地图参考和原碰撞/接回条件不改。隔离真实插件检查：旧完整输入
复现错误远端目标，新片段索引135/137仅余2点，IGO恢复真正P3；检查不发布实车速度/目标。
新增fixed_tracking及start/preview_fixed_tracking，Qt测试页首行“固定路线连续循迹 · P点不停”，
绿色“开始 固定路线”。使用当前已前移8m的同一持久anchor与整圈几何，467点、约68.88m，P1～P4
不停车/不等待测量；滚动目标避障并返回固定起点结束，原3.5测点停车保持。3项针对检查与Qt/global
定向构建通过。正常重启当前有图配置至session-20261115_040308-2/MainPID324953，保存实测map-base
经原ICP接口恢复LOCALIZED，自动初值节点IDLE/attempt0，无重叠搜索。板端实际move_base加载global
SHA87951e9ab578d84f4440c3d00689b406607b254cec21f7b3d4129fe7a384c94c，与本机一致；IGO等未改。
真实preview_fixed_tracking成功，IDLE/active=false/fixed=true/automatic_stops=false，467点逐点吻合
已保存前移8m路线；anchor SHA仍0b9f86987e35133c01a32af4f023b304d7fc2ead586658fe92cfed7624a1e1ab。
Qt实见新按钮已启用，停在测试页待用户开始；四路与BPU实际live，切页后的可选模块灰色徽标不作停机判断。
两录制inactive，助手未发新目标/速度/开刷/录包，无新实车跑圈结论。证据validation/igo_turning_20261115，
备份backups/igo_reference_progress_20261115；README/自测说明/修复报告同步，无提交推送。
本条替代旧session及活动任务状态，保留现有地图、模型、速度参数和旧失败记录。

2026-11-15 用户查看全局固定路线后要求沿矩形长边移动8m，按原路线+X朝远端整体平移实施，车辆不动。
仅修改车库2固定anchor原点，由[39.86004380704129,4.069322725880359,1.5606395666460753]改为
[39.94129649121359,12.068910090320777,1.5606395666460753]，地图ΔXY=[.08125268417229764,7.999587364440418]。
32×3.6/R1.8及相对P点10/23保持，四P新map坐标为(40.042862,22.068394)/(40.174898,35.067724)/
(36.575084,35.104287)/(36.443048,22.104958)。原始冻结来源保留，manual_adjustments记录旧/新原点与原因。
先实读IDLE/active=false及无move_base目标，再正常RPC停止空闲rectangle_track；shutdown回执的
ConnectionRefused为节点已退出后的传输重试，master确认原节点注销，原日志留存。仅用临时unit
 autolabor-conbine-precision-shift8-20261115（BindsTo主导航）重载节点，主session033202-2及Qt/ICP/
相机/规划均不重启。真实preview服务后467路径点逐点吻合新几何、4个P标签已更新、仍IDLE且LOCALIZED。
助手仅点击综合页展示，无目标/速度/机构/录包；两录制保持停止。新桌面目录“自测3_5固定路线_前移8m_20261115”
导出BOM CSV/JSON/Qt截图，旧布点文件不覆盖。证据validation/selftest35_shift8_20261115、同名backups，
README与3.5说明同步；无编译/仿真/实车运动、无提交推送。本条替代旧固定原点及旧四P map坐标，
其他模式仍沿原起点规则，原地图/模型/历史任务与录包不改。

2026-11-15 用户认为偏离原直线惩罚小、绕行过大，断电后要求继续。已完成3.5参考约束优化并正常
恢复有图车库2完整导航至session-20261115_033202-2/MainPID46627。3.5参考lease用precision35-前缀，
全局Hybrid解析/格点边均加入距原线平方2.5及航向0.5的软代价；其他任务默认零。3.5绕行期间每次
复核原线，距线≤.6m/航向≤.6rad且当前接入及全剩余参考的完整车廓扫掠通过才接回；原线仍挡时
复用可行绕行缓存，其他模式维持原锁存。昂贵首连接不再提前缩短参考任务搜索，仍原.8s总预算，
合理候选后才用原短改进窗口。IGO及global cache中间cusp使用原.2m（仍受相位长1/4约束），
不再被最终.08收紧；停稳AUTO修正范围至少.6m，保留原碰撞/制动及最终.08/15度。
全局/IGO构建成功；4个冻结几何场景密采样碰撞/曲率零违规；硬障碍例旧11.10m/倒车.39m，新
10.37m/无倒车，但横偏.86→1.04m，不宣称所有横偏减小，首次复杂搜索约556～806ms而非保证4Hz。
真实global插件隔离检查证实3.5障碍移除后接回、普通tracking缓存保持；真实IGO静态复现末位姿
距cusp约.271m时correction=true/.2m且有非零候选，未错报到达；候选仅/test_cmd_vel，未实车积分。
固定起点/启动/局部profile恢复3检查通过；初始权重候选曾更差，failed_candidate_*完整留档且未部署。
断电后主机三unit inactive；wlan0 runtime原两条/32路由恢复板端联通，未改保存profile/默认网关。
正常停开机legacy相机link/receiver（未disable），标准启动四路及BPU已live。旧位姿未强行恢复，
仅一次现有auto_initialize，无重叠搜索，最终LOCALIZED/overlap约.96/RMSE约.164并原clear_costmaps成功。
实读Hybrid4Hz/IGO20Hz/.96与.48/.4膨胀/7m，真实move_base进程加载新三库，板端与本机SHA一致：
global a5d9c32ecb25d920c9566fa190820ff290baa8b84b6ab704c9ad5542423c6bc8；
Hybrid ca226e0c0bfbe21c8104a1a6546dfe2800991542acdd13f34fc4ccbc1891e53d；
IGO df46fdc7bd946719c7d0ba51ce46b60906fb05139a6fc6a28d2604afce955c42。
固定anchor SHA3decd385...a93e0f3未改，四P点/地图/32×3.6/模型/旧包保留；Qt实看地图/BEV恢复。
当前3.5 IDLE/active=false、两录制inactive；助手未发目标/速度/机构动作/录包，新的实车贴线/到点
效果待操作者下一轮，不称实车通过。证据validation/selftest35_reference_bias_20261115及同名backups，
README/3.5说明/SELFTEST35_REFERENCE_REJOIN_20261115报告同步，未提交推送。本条替代上条仅只读状态
与断电前会话状态，固定地图点仍有效。

2026-11-15 用户问3.5到P1绕大圈/倒车原因，本轮仅只读日志/轨迹/锁存状态，不改生产代码参数、不发目标/速度/录包。
逐轮route.json确认五次P1均[39.96160966225666,14.068806931430881,1.5606395666460753]且anchor文件SHA
与固定时相同。最新025024_4259bf从正确O附近、同向出发，目标直距10.009m；02:50:27.097931启动点云
忽略结束，02:50:28.739日志remaining_collision转Hybrid绕行，目标仍P1；代码reference_detour保持到该
目的点结束，期间不再复核原直线是否恢复可用，直线权重实际上作用于绕行全局路径。起点/终点坐标未漂移。
实录地图TF轨迹约1Hz抽样累计34.351m、耗190.588s，横向最大3.969m；最近P1仍.235m/16.44度，取消时
.32383m/12.104度，未有同时进入.08m/15度样本。02:53:35操作者取消，不是P1到达。只是TF估计轨迹，
非独立实尺/轮式里程。末次锁存global缓存仍reference_detour=true，逆向代价4、半径1.64，路径含一次
换向/倒车.0818128m；IGO kinematic/cusp=true、gear=forward、xy=.08、cusp_yaw=.15、correction=false，
末位姿距中间cusp约.271m，超过当前2×.08=.16修正激活范围，近点又被中间换向点困住；最后valid=true
但v/omega0。锁存是取消前末帧，不作全程档位记录。建议3.5短绕后接回直线，近点修正独立于小cusp，
保留测量8cm/15度，不在本次分析擅改。02:40旧轮从固定O前16.87m起步、P1在后6.87m，另有初始姿态
原因；02:35首轮P1实录17.07s/横偏<.065m到达，说明不能把各轮混为同一故障。
本轮未录全ROS/历史costmap，碰撞触发的具体实物/噪声身份无法追溯，不将当前地图冒充当时快照。
证据validation/selftest35_p1_loop_20261115含板端日志副本、时间事件、统计JSON及实走对照图；导航/Qt/
相机保持active，当前任务CANCELED/active=false、两录制inactive。未提交推送，原数据保持。

2026-11-15 用户要求3.5路线固定到地图，准备在四P点做地面标记。已在当时LOCALIZED/任务IDLE
捕获map→base原点[39.86004380704129,4.069322725880359,1.5606395666460753]，固定到车库2。
新增precision_route_anchor.py及config/selftest_precision_fixed_route.json，按frame+map_id保存origin，
同一地图仅首次freeze，预览/开始/继续/完成后预览及重启都读取同一原点；首定位尚未就绪时也可显示已有
真实地图固定路线，不虚构机器人TF。无保存记录的新地图首次有真实TF时固定一次；其他模式仍按原逻辑。
Selftest idle_preview/start_mode共用route_origin，fixed_map_origin及precision35_route_fixed状态明确；
四P相对固定原点仍(10,0)/(23,0)/(23,3.6)/(10,3.6)，地图坐标依次(39.961610,14.068807)、
(40.093645,27.068136)、(36.493831,27.104700)、(36.361795,14.105371)，15度/.08m/R1.8及既有避障不变。
只刷新空闲rectangle_track节点，旧69500正常退出僵尸、XML shutdown回执重连ConnectionRefused日志保留；
新临时unit autolabor-conbine-precision-fixed-20261115/MainPID170427 BindsTo原导航，实际服务已恢复。
导航session021945-2/live68192、Qt、ICP与四路/BPU均未重启；3个无硬件持久化/跨车位预览/开始/活动任务
检查通过，真实preview_precision两次几何完全相同，状态IDLE/active=false/fixed=true、ICP仍LOCALIZED。
Qt单目标已编译（静态说明下次Qt正常重载），当前Qt通过原状态/Marker接口立即显示固定图形和P点；
仅抬前综合页并调整相机显示视角，最终截图实看整圈及四P标记，没有发目标/速度/清扫/录包。
证据validation/selftest35_fixed_route_20261115，原源文件备份backups/selftest35_fixed_route_20261115；
桌面地平线挑战杯/自测3_5固定路线_20261115导出BOM CSV/路线JSON/PNG。README/自测说明同步，
无提交推送，原地图/模型/录包/其他修改保留。本条替代3.5预览随车/开始重采起点行为，其他模式不变。

2026-11-15 用户要求启动完整导航，已按当前3.5专用有图配置正常启动
session-20261115_021945-2/live68192，车库2未知free版地图，Hybrid4Hz/IGO20Hz、底盘链正常，Qt实见地图。
重启后10.100及1.100走eth1超时，wlan0直定向1.100可通；通过原NM runtime device modify恢复
1.100/32直连与10.100/32 via1.100，持久Wi-Fi profile前后相同，未改默认网关/板端网络，两端互ping通过。
首次SSH地图检查失败日志保留；网络恢复后原start成功。因早期SSH失败，标准四采集一度仅ZED，且
板端自启旧j6m-b-camera-receiver1481持有识别锁；正常停宿主旧camera-link和该板端service，不disable。
仅重启标准四采集及识别，保留BEV/导航，现四路live、FCOS六类BPU live，processed289→666增长；
识别沿当前生产profile未改模型（启动日志d6f35...14fb6）。没有另开相机预览窗口，图像在Qt。
原计划用现有自动匹配完成启动；首检查/move_base/status因WAITING_INITIAL_POSE尚无话题而超时，
尚未请求服务。操作者02:21:53手动设置初值，02:22:01确认LOCALIZED；复查自动节点IDLE/attempt0，
助手未发初值或重叠搜索。当前ICP LOCALIZED、scan/LIO/轮式odom新鲜、4/20Hz/.96/.48匹配。
3.5节点IDLE/active=false、15度、32×3.6，新Qt与Python已加载；未实际发车验证新直线/圆弧设置。
两录制unit inactive，助手未发目标/速度/清扫或开录，仅点综合页抬前展示，导航/相机保持运行。
证据validation/full_navigation_start_20261115（路由、旧失败、实际状态及Qt截图），原地图/模型/包/
其他修改保留，无提交推送。本条替代断电后导航关闭状态；旧legacy服务仅停，重启仍可能自启。

2026-11-15 用户报告断电并要求结束录制、3.5测点航向改15度且尽量直行/大弯。
本机02:04:50已重启，导航及两录制unit均inactive；沿原stop完成日志/路线归档。第2次3.9包
rosbags/自测3_9循迹覆盖_20261115_第2次→localization/20261115_015903，断电前可用ROS
01:59:11.360～02:00:05.246共53.886秒，约1,320,227,020字节/1.32GB，2bag/1Qt视频索引和容器通过。
下一ROS/视觉bag.active及Qt视频均0字节，无可恢复内容；原空文件只改名加.empty_after_power_loss
完整保留，power_loss_tails.json记录原路径，未删除或伪称断电后仍录制；result保持not_evaluated。
3.5 PRECISION_YAW=π/12、状态/地图标签/Qt文案15度，位置仍.08m、四P坐标/32×3.6路线不变。
3.5分段仅P1→P2→P3→P4→原点，保留全部参考采样；P2到P3连续通过原R1.8远端半圆，中间
ARC_IN/FAR_TURN/TURN/S_ENTRY/JOIN仅作地图标签和几何，不逐点下目标。直段path权重×1.6/
heading×2；前方5m内航向变化>20度转曲线设置path×1.3/heading×1.5、局部前瞻2.8m，出弯恢复。
任务结束/取消沿原事务恢复参数并保留外部改参；IGO仍可倒车调姿/避障，速度、车廓、.4膨胀、7m感知
及3.3/3.9/普通tracking45度均不改。Qt单目标编译成功；5项无硬件profile/四次人工继续/取消/停止
回执/参数恢复检查通过，几何检查证实长直线及完整R1.8半圆、整圈采样不变，无仿真/实车发车。
当前未启动导航/Qt/相机/录包或发目标、机构动作，新代码/Qt在下次正常启动加载；不宣称新实车效果。
备份/检查/构建backups/selftest35_yaw15_straight_20261115，录包封存validation/selftest39_recording_20261115_attempt2；
README/自测说明同步，原地图/模型/旧包/失败及其他修改保留，无提交推送。本条替代上条录制运行与3.5 45度状态。

2026-11-15 01:59:03 用户准备第2次3.9并明确“开始”，已启动完整录制
rosbags/自测3_9循迹覆盖_20261115_第2次→localization/20261115_015903。两实际录制unit active，
初检ROS/视觉bag/Qt视频字节持续增加、视觉/视频状态无error，initial_recording_check在包内。
metadata标3.9/attempt2/not_evaluated；等待用户自行从Qt开始3.9，助手未发目标/速度/启刷或自动发车。
当前录制持续等待用户结束，之前录包保留，导航session013934-2及地图/参数不改，无提交推送。
本条替代上条两录制停止状态。

2026-11-15 用户要求结束3.9录制，已正常封存
rosbags/自测3_9循迹覆盖_20261115→localization/20261115_015637。两录制unit inactive/MainPID0，
无.active；2bag（1ROS/1视觉）和1Qt视频索引/容器检查通过，未全量解码。ROS跨度
01:56:45.104～01:57:04.927，共19.823秒，封存约556,715,968字节/556.7MB。原包及前两次3.3保留。
本段没有新的rectangle任务目录，Qt日志无“开始3.9”回执，包内任务状态只含上一轮普通tracking已完成状态；
finalization明确expected_task_started_in_recording=false、actual_task_mode=null，不将历史任务当本次3.9。
experiment_result仍not_evaluated，未标成功/失败；只结束录制，不发/取消运动目标、不开刷/关导航。
验证validation/selftest39_recording_20261115，实际session013934-2保持，无提交推送。本条替代上条持续录制状态。

2026-11-15 01:56:37 用户准备3.9并明确“开始”，已启动完整录制
rosbags/自测3_9循迹覆盖_20261115→localization/20261115_015637。两实际录制unit active，
ROS/视觉bag/Qt视频初检字节持续增加，Qt/四视图/识别BEV录制状态无error，initial_recording_check在包内。
准备时上一普通循迹COMPLETE/active=false，3.9 start_s_bend服务存在，雷达/定位新鲜、ICP LOCALIZED。
用户自行从Qt“开始3.9”发起；助手未发目标/速度/启刷或自动开始车辆任务。32×3.6参考范围不变，
experiment_result not_evaluated。当前录制持续等待用户结束，之前两3.3包均保留，session仍013934-2。
metadata标3.9并附selftest_preparation.json；无提交推送。本条替代上条两录制unit inactive状态。

2026-11-15 用户结束第2次3.3录包，已正常停止并封存
rosbags/自测3_3建图质量_20261115_第2次→localization/20261115_015048。两实际录制unit均
inactive/MainPID0，无.active；6bag（3ROS/3视觉）与3Qt视频索引/容器检查通过，未全量解码。
ROS跨度01:50:56.529～01:53:39.612，共163.083s（2分43.1秒）；封存约3,761,997,574字节/3.76GB。
录制中操作者新建015141_40ef1d，实际仍普通tracking，已COMPLETE/active=false、返回起点；
没有3.3独立mapping产物，metadata已如实记录actual_task_mode=tracking/independent_map_exported=false。
只确认录制完整，experiment_result仍not_evaluated，未替用户判自测通过；原始点云/IMU/轨迹与Qt/视觉
均保留，上一包不改。脚本/日志validation/selftest33_recording_20261115_attempt2，包内finalization.json。
助手未发目标/取消/启刷/关导航；完整导航session013934-2继续运行，无提交推送。本条替代上条持续录制状态。

2026-11-15 01:50:48 用户再次准备3.3并明确“开始”，已启动完整第2次录制：
rosbags/自测3_3建图质量_20261115_第2次→localization/20261115_015048。两实际录制unit active，
ROS/视觉bag/Qt视频两秒字节增加且状态无error，initial_recording_check.json在包内。experiment_result
not_evaluated，待用户结束；上一包完整保留。准备检查仍见014601_4f01b7为普通tracking/active=true，
未擅自取消/重启/切换任务或发送目标；已告知需先停旧循迹，再由Qt点击“开始3.3”，避免再错用入口。
当前完整录制持续，原导航session013934-2、地图/模型/参数不变，无提交推送。本条替代仅上轮录制已停状态。

2026-11-15 用户要求准备3.3建图质量实验并等待“开始”；01:45:24收到开始后启用原完整录制，
命名rosbags/自测3_3建图质量_20261115→localization/20261115_014524，ROS/视觉/Qt均确认增长。
用户要求结束保存后已正常封存，两实际录制unit（autolabor-conbine-localization-record和
conbine-cleaning-visual-record）均inactive/MainPID0，无.active，8bag（4ROS/4视觉）和4Qt视频的
索引/容器检查通过，未全量解码。ROS时间01:45:32.134～01:49:04.837，共212.703s（3分32.7秒），
封存约4,852,806,585字节/4.85GB；最终大小以finalization及文件实际为准。experiment_result保持
not_evaluated，未替用户标通过。实际操作启动的是experiment=tracking/014601_4f01b7，而非3.3独立
建图入口，因此包内未生成本轮mapping地图；真实雷达/IMU/定位及Qt/视觉数据保留，可供后续重建。
metadata明确actual_task_mode与independent_map_exported=false，不将旧全局地图冒充新建地图。
仅结束录制，没有取消/发送导航目标、启刷或关闭导航；session仍013934-2。验证脚本和日志在
validation/selftest33_recording_20261115，原包/源码/模型/地图保留，无提交推送。

2026-11-15 01:43 用户报告地图又消失。实读/map仍926×1147/.1m、1057464自由/4658占用格，ICP
LOCALIZED；Qt绘图区纯黑，非地图丢失。positionRvizOverlay在原生窗口重新显示/几何变化后以Qt
singleShot(0)恢复Ogre target visible/active、windowMovedOrResized、panel update、manager startUpdate/
queueRender，保持原单RViz/稳定父窗口，不改规划/目标/速度/地图。Qt构建成功，正常重启至
session-20261115_013934-2并经原ICP接口恢复保存位姿，无新全局搜索；重启前无活动目标。
测试页→综合页返回后的after_expose_fix.png已实看全图恢复；独立只读RViz渲染探针亦显示真实地图，
探针已正常退出，无目标/速度。后续操作者01:42:06自行开始连续循迹，助手未点击任务开始/发车；
01:42:50仅点跟随车辆，restored_map.png实见静态图、实时点云/车廓/新32米路线，任务继续执行。
未再重启/取消任务，未录包。证据backups/map_display_20261115（旧失败截图、构建、真实地图数据、
新Qt及探针截图、保存/恢复位姿均保留），本条替代旧导航session及IDLE状态，未提交推送。

2026-11-15 01:35 用户要求改善普通循迹转弯、终点航向45度，随后要求3.6×28改3.6×32并同步P点。
已改共享路线及3.1/3.3/3.5/3.9/普通循迹、Qt说明/坐标标记：P1(10,0)、P2(23,0)、P3(23,3.6)、
P4(10,3.6)，均长直线；R1.8不变，远端(32,1.8)、圆弧出口(30.2,3.6)，S入口(16,3.6)、出口(1.8,3.6)。
参考68.879885m，名义周长71.2m，点击时固定起点规则保留，route revision为20261115_rectangle_3p6x32_straight_points。
复盘原011601_052a35（用户取消）：远端24..35m用42.84s/横偏最大.846m，末段98.93s，终点附近
仍追Hybrid中间换向点。普通tracking弯前5m航向变化>20度时滚动目标5..5.5→2.8..3.3m、续接阈值3→1.4m，
IGO局部前瞻2.8m/path权重×1.3/heading×1.5；出弯恢复。中途滚动目标通过原逐目标协议免末端航向，
reference lease仅匹配同plan_id可绑定，offset普通目标使用tracking UUID；不改变其他任务所有权/检查。
普通tracking最终仍真实起点，.5m位置/45度航向；IGO几何路径在真实最终目标容差内并已停车时允许完成，
不再强行走未完成中间cusp，保持原制动与碰撞。3.5仍.08m/45度。原速度.96/.48/.84、车廓1.94×.90、
7m避障、邻点滤波、双scan有限回波标记/inf仅清除、膨胀.4均保持，地图/模型/录包不变。
IGO/global/Qt成功构建，两例隔离真实IGO静态位姿检查（容差内完成/外不完成）通过，无车辆积分或实车发车。
正常stop/start已加载session-20261115_013258-2，有图车库2；保存map-base并经原ICP初值接口恢复LOCALIZED，
非新自动全局搜索。板端IGO SHA2fc92987a8f97132c3e4e70a7b81ab0e7ec1c8b341543fe58157a9dfc24f1416，
global ded5add6296837ba86bf0db4bb88083b5411ffcf09fbf65097140c044ade2159，与本机/实际payload一致。
真实服务仅静态参考lease→同owner航向策略→释放→普通tracking策略→preview成功，无move_base目标/速度/清扫动作。
诊断最后读错obstacle_layer单数KeyError，未影响已完成服务，随后独立只读实际obstacles_layer参数证实7m/.4/双来源。
Qt实看32米新文案/四新P点，任务IDLE、active=false、无活动目标、两录制服务inactive，未自动发车或开录。
证据backups/tracking_turn_20261115与backups/rectangle_3p6x32_20261115，含真实旧轨迹/静态检查/重载/新示意图。
尚无新实车转弯结果，不宣称已改善实测误差；原失败/取消保留，无提交推送。本条替代旧28米/9与20米测点及旧会话状态。

2026-11-15 用户报告普通“开始循迹”失败，随后指出P1为噪声，并要求避障半径7m、询问新圆形障碍。
005457_be5836在0进度失败，005500_9185d0仅.74857m后失败，均是跟踪模式复用固定P1必达检查；这是
助手此前模式划分错误，不是定位中断。旧任务/日志保留。tracking的build_plan已改为单一reference_lap，
无测点停车；follow_section分流为滚动净空目标，P1～P4仅标记，不作为普通循迹固定目的点。
滚动目标前方5～5.5m，完整padded车廓须在当前车位6.9m内；原线目标都被挡时，选邻侧.8～2m
净空接回目标并经原普通Hybrid A*规划。原线可用仍走自适应参考全局接口，IGO为唯一局部控制；
被挡滚动目标可更换，非外部取消的ABORTED/REJECTED可试后续窗口目标，外部取消保留。返回终点
仍原点，不侧移终点；记录返回时剩余参考里程，不以轨迹偏离强迫绕回每个采样点。3.5固定测点/
8cm/45度保持。普通模式没有逐点继续/开刷/录包。真实地图只读选目标检查成功：单滚动段、0停车，
前方约5.09m有净空目标，未发运动目标；不把此检查称完成实车。
P1静态地图占用0格而实时层7格；原12m一帧高度带2225点中77点在.2m内少于2邻点。原始
雷达/FAST-LIO不改，仅避障converter加可选空间邻点过滤，当前launch开.20m/2邻点。独立二进制
已编译，conbine_session打包runtime/avoidance_devel/lib/robot_bringup/livox_custom_to_pointcloud，
可复现构建脚本scripts/build_avoidance_filter.sh和scripts/avoidance_filter/CMakeLists.txt已保存。
新binary SHA e8a226bdbd04cacabb519e2d8c93e2ddc1fd8af360a5efcf4009e19b1b39c58b 与板端一致。
避障native范围、LaserScan、双costmap标记/清除均改7m，24m局部窗口/速度/车廓/膨胀.4保持。
先重启到010843并实读7m/滤波参数，P1实时占用7→0；不同帧、不同量程的孤立点计数不作精度提升结论。
该次7m标记=range_max且原inf_is_valid=true把无回波变成7m边界点，产生假障碍圆环；是助手配置
错误，已按用户发现修正，不是故意布置障碍。当前IGO双costmap用同一/scan分两观测：scan只标记
有限真实回波（marking=true/clearing=false/inf_is_valid=false），scan_clearing只清除
（marking=false/clearing=true/inf_is_valid=true），两者仍7m，无额外传感器或运动门。
正常重启最终session-20261115_011506-2；当前session以runtime/conbine_live/session.json为准。保存map-base经原ICP恢复，无新自动搜索。真实7m环带
占用639→64，Inf射线761→764，非同帧；截图已实看连续假环消失，剩余真实环境点未批量删除。
源码/失败/快照/12m与7m点云/选择记录及构建见backups/tracking_noise_20261115；圆环前后
配置/ROS实读/截图见backups/scan_ring_fix_20261115。README和自测说明同步，未跑测试/仿真、无提交。
助手仅预览和点Qt“综合/跟随车辆”，没有点击开始或发目标。操作者已于01:16:01点击启动tracking，
最新只读状态20261115_011601_052a35为TRACKING/active=true、参考进度52.361/60.880m；继续运行，
未替操作者标自测成功。其他源码/地图/模型/录包保留；此条替代普通循迹固定P点和旧12m当前设置。

2026-11-15 用户要求循迹参考线被挡时全局绕障、目的点优先，并追加独立一键循迹按钮。
全局插件makeReferencePlan现在按实际车位/完整车廓复核剩余参考；受阻或偏离转原普通Hybrid A*到
同一目的点，IGO继续20Hz控制。每段首次转入绕行后保持，复用原可行路径缓存；新障碍挡住剩余路线
才重新搜索，参考lease刷新不切回被挡原线；全局仍4Hz。普通导航接口不变，增加reference_guided/
reference_detour状态。reference_goal默认只检查目的点净空，不再要求原线3m接近段畅通。
3.3/3.5/3.9改直接发当前段终点；普通辅助点被占用或ABORTED/REJECTED可跳过，日志reached=false，
不冒充测量或门点到达；P1～P4、S门点和起点仍须到达，外部取消/PREEMPTED不跳过。必达目标本身
被占用仍明确失败。skip清单记录，完整任务结束说明跳过数量，formal_result仍not_evaluated。
Qt测试页首行增加绿色“开始循迹”/“停止循迹”及预览；新tracking模式一圈3.6×28连续经过四长直线点
后返回，不等待测量、不启动3.3独立地图保存/S门点/装置或录包。start_tracking/preview_tracking使用
原任务节点与相同取消服务，只有用户点开始才发车；3.5测量入口与8cm/45度保持。
只构建global插件及Qt目标成功，未跑测试/仿真或发实车目标。先加载绕行至004538会话，追加按钮后
最终正常重启当前3.5有图配置至session-20261115_005040-2，保存map-base经原ICP确认LOCALIZED，未触发全局搜索。
已仅调用preview_tracking，实际IDLE/active=false/tracking、目的点优先/遇障绕行策略、非测量停车/无S门点、
全局局部膨胀均.4。两项软件加载与真实绕行效果分开，尚未由助手实车跑新策略。
新global SHA 5b43f186a499e04824b46ed341e2da7f7c9b322cbab7f2584c3393083a3a509a 与板端overlay一致，
源码/旧库/构建与加载记录见backups/reference_global_detour_20261115；按钮前源码、Qt日志与加载状态
见backups/one_click_tracking_20261115。Qt已抬前并仅点击“测试”标签，未点击任何开始/装置按钮。
README、自测模式及测量说明同步；当前导航/Qt/视觉保持运行，原地图/模型/历史任务/录包及其他修改
保留，无提交推送。本条替代旧循迹完全绕过Hybrid搜索的当前行为描述，其他硬件与限速不变。

2026-11-15 用户要求迅速将障碍膨胀改0.4m。IGO配置全局/局部inflation_radius均.5→.4，
通过原dynamic_reconfigure在线应用，两端返回值与ROS参数均实读.4；无重启、不打断当前任务，
路线/四个直线P点/8cm与45度容差/车廓/速度/衰减等其余参数未改。README当前值同步，备份及
在线返回记录backups/inflation_0p4_20261115；未跑测试/仿真，未发目标/速度/清扫/录包，无提交推送。

2026-11-15 用户要求快速将膨胀改0.5m且P2/P4移到直线，P1/P3同步。IGO配置全局/局部
inflation_radius均.8→.5，先通过原dynamic_reconfigure在线应用，再正常重启加载持久配置；衰减3、
车廓/速度/制动/感知保持。新测点P1(9,0,0)、P2(20,0,0)、P3(20,3.6,π)、P4(9,3.6,π)，
均在3.6×28环线长直线，半径R1.8/整圈几何不变。新增FAR_TURN非测量转角参考及独立S_ENTRY导引，
保持S入口(14,3.6)/出口(1.8,3.6)；3.9跳过通道内P4中间导引以保留整个入口至出口单段实时避障。
四P点仍8cm/45度及人工继续，转角仅经过。Qt提示、地图标注、三项PNG/CSV/JSON、README与自测说明同步。
原任务001434_f3a759已CANCELED/active=false，未中断活动任务；仅构建Qt目标，不跑测试/仿真。
保存实测map-base并正常重启当前3.5有图配置至session-20261115_002254-2，原接口ICP恢复LOCALIZED。
实读IDLE/active=false、四P新坐标/45度、全局与局部膨胀均.5，新revision20261115_rectangle_3p6x28_straight_points；
已调用preview_precision发布标注，助手未发车/清扫/录包，未把参数生效称实车通过。
备份、构建/加载记录及新图在backups/selftest35_straight_points_20261115；原地图/模型/失败记录/录包
与其他修改保留，无提交推送。下一次开始仍以当时车位为新起点，需要按新版测点布置地面标记。

2026-11-15 用户要求3.5到达航向容差45度。selftest_experiment_node.py在3.5测点精确接近时设置
IGO yaw_goal_tolerance=π/4（0.7853981634rad），仍保持xy最多.08m；退出精确接近及任务结束/
取消沿用原profile恢复逻辑，3.3/3.9及普通导航不变。地图标记及状态显示45度，自测35说明同步。
修改前任务000501_41dd2a已COMPLETE/active=false，原状态及源文件备份于
backups/selftest35_yaw45_20261115；没有终止进行中的测量。仅正常退出旧可选rectangle_track节点，
以autolabor-conbine-selftest-yaw45-20261115加载新节点3062043，BindsTo现有完整导航，下一次正常
启动由原session脚本加载源码；导航/Qt/ICP/相机均未重启，地图位姿不重置。实读新节点IDLE/3.5/
[28,3.6]/precision35_yaw_tolerance_deg=45；空闲IGO普通yaw仍.3rad，四点接近时才应用45度。
未发目标/速度/清扫/录包，未跑测试或仿真；实际新容差停车表现待操作者下轮实验，原数据及其他
修改保留，无提交推送。

2026-11-14 用户要求迅速改路线为3.6×28。已更新共享几何及3.1/3.3/3.5/3.9、Qt提示和地图标注，
前方28/左侧3.6，P1(14,0)、P2(28,1.8)、P3(14,3.6)、P4(0,1.8)；R1.8半圆适配3.6m短边，
ARC_IN(26.2,0)、TURN(26.2,3.6)、JOIN/S_EXIT(1.8,3.6)，S_ENTRY(14,3.6)。仍点击开始固定车位。
原地图/车廓/速度/IGO修复/避障/2s窗口均未改。只构建Qt目标并正常重启当前3.5有图配置至
session-20261114_234446-2；原实测map-base经原接口ICP恢复LOCALIZED=True，未触发全局匹配。
preview_precision实际成功，状态IDLE/active=False，dimensions[28,3.6]/radius1.8/
revision20261114_rectangle_3p6x28及四P点为新值。未发车、未开录，未跑测试或仿真；生成三项参考PNG/
JSON/Windows CSV供标注，备份及加载记录backups/selftest_3p6x28_20261114，README与自测说明同步。
当前待操作者开始；不称新路线实车通过，原失败任务/地图/模型/录包与其他修改保留，无提交推送。

2026-11-14 23:39 用户问自动匹配后障碍未清除。当前233228会话，操作者新任务233448在自动匹配
提交初值后被原定位门取消；自动初始化attempt1最终LOCALIZED/idle，匹配分数及原状态已备份。
自动初始化源码此前只发布初值/等待LOCALIZED，没有刷新costmap；地图坐标对齐变化不会搬移已标记的
动态障碍。已通过原/move_base/clear_costmaps刷新当前两costmap，调用时无活动move_base目标，
前后静态/map仍4658已知障碍格/0未知；全局>=99格67493→61855（含膨胀内接区域，不能等同真实
障碍数量或全部认定为残影）。不删静态障碍，不停实时雷达观测。automatic_initial_pose.py成功确认
LOCALIZED后新增一次原clear_costmaps调用；失败仅记录costmaps_cleared=false/error并告警，不改定位
成功状态、不重试、不加运动门/速度通道。仅正常退出旧空闲可选初始化节点，以临时user unit
 autolabor-conbine-auto-pose-refresh-20261114 载入；BindsTo当前完整导航，随其停止，下次正常启动由
原session脚本加载新源码。导航/Qt/ICP/相机保持，本轮无全链重启、无新匹配/目标/速度/清扫/录包。
备份/原状态/清理统计和补丁在backups/auto_match_clear_20261114。未跑测试或仿真，原地图/任务
与其他修改保留，无提交推送；自动成功后的新分支尚未经另一次实际匹配触发验证。

2026-11-14 23:33 用户报告4×26的P2又停住并要求修复。232654_1d6545实际仍TRACKING，P1完成，
ICP持续LOCALIZED；P2最近位置约.204m/航向.427rad，停住后约.48m/.409rad，不符合测量到达要求。
真实IGO连续41帧valid=true但v/omega均0，terminal两段中phase0/cursor0，首调姿段仅.142845m，
距其中间端点约.15349m/.08886rad。core.cpp短段重规划原要求cursor>0，首点停住无法重算；
已移除此条件，并在短几何段加入连贯早起步/停车脉冲候选，仍走原执行器/整车扫掠/停止尾段评估，
不直接覆盖速度。P点.08m/.3rad、速度/加速度、车廓/避障和4×26路线不变。先通过原cancel结束
卡住任务，仅构建igo_local_planner目标成功，不跑测试/仿真、不做实车运动验证。正常重启3.5有图配置
至session-20261114_233228-2，沿用当前地库2；保存map-base经原ICP恢复LOCALIZED，未另发自动搜索。
新IGO SHA df5322f78b944ba753f9e8cd81c0bfc95c75c7758198c030b359ad6965a687e5与板端overlay一致。
证据validation/p2_stall_4x26_20261114及backups/igo_p2_stall_20261114；任务待机，助手未发新目标/开录/
清扫。下一轮点击开始仍以当时车位为起点，需操作者先回到现场起点；不能把本次代码修复称实车通过。
原失败记录/地图/模型/录包及其他修改保留，无提交推送。

2026-11-14 用户要求各循迹任务6×24改4×26，明确快速修改、不做各种验证。共享几何及3.1/3.3/3.5/3.9、
Qt说明和地图标注已同步；P1(13,0)、P2(26,2)、P3(13,4)、P4(0,2)，辅助入口(24,0)、TURN(24,4)、
JOIN(2,4)，去掉与P4重合的LEFT_OUT。4m短边用连续R2半圆，S入口(13,4)/出口(2,4)，名义周长60m、
实际圆角参考57.42258m。原点仍点击开始时底盘顶点并固定；四点停车/人工继续、直接参考路径/IGO、
既有速度/车宽/感知/2s启动窗口不变。仅重编Qt单目标并正常重启当前3.5有图配置，主PID2658469；
沿用未知free的地库2地图，保存实测map-base经原初始化接口重新ICP确认LOCALIZED，未触发全局搜索。
已调用preview_precision，实际IDLE/active=false、map、dimensions[26,4]和四P点均为新版，Qt路线标注已发布。
没有运行测试/仿真、没有助手发车/清扫/录包。旧源码备份、新图及加载记录在backups/selftest_4x26_20261114，
README和三份自测说明同步；不代表新路线已完成实车自测。保留原地图/模型/录包及其他修改，无提交推送。

2026-11-14 23:17 用户问P2到达失败原因，仅只读分析。231410_fb11bf已完成P1，P2段运行24.48s，
实际状态CANCELED/收到取消消息，不是任务报告不可达或IGO规划ABORTED。自动匹配23:13:28由操作者
启动，助手23:13:34恢复旧已定位初值后原搜索仍继续；两初始化重叠未处理好。自动搜索23:15:14.1778
提交新初值，板端rosout.1821证实localizer接受并ALIGNING；原localization_cmd_vel_gate在失去
LOCALIZED时发空GoalID取消目标；本任务.3375结束，比提交晚.1597s。23:15:17.21重新LOCALIZED，
任务不自动恢复。原门控未改，不能通过关闭其定位检查掩盖初始化并发问题。建议丢弃/延后任务期间
旧搜索结果而非新增运动许可，尚未实施。当前搜索已结束，ICP正常、cmd/odom0、四急停false。
P2也尚未收敛：82个样本进.08m位置容差但无样本同时满足.3rad朝向；最近位置样本yaw差.5267rad
约30.2度，不能算实际尺量精度。取消前在倒车调姿，XY差.7775m、yaw差.1065rad；不能据本轮
取消断言不受打断时一定能完成或一定不收敛。证据validation/p2_failure_20261114含任务原始记录、
初始化最终状态、板端事件摘录和analysis.json。未修改代码/配置、未重启/发目标/清扫/开录，无提交。

2026-11-14 23:15 用户明确要求更新地库图未知为可通行并减少远端感知，不做仿真、快速加载。
地下车库建图2两张926×1147/.1m二维PGM各将513081未知格改free，4658已知障碍格及原free像素
逐像素保留；原3D PCD SHA55c112...6d02不变。/map分区26G满，不能在原图目录写备份；原图完整
保留作回退，复制更新版到/userdata/conbine_navigation/maps/garage_mapping2_20261101_unknown_free_20261114，
manifest保留原map_id/complete并注明用户未知区策略。4个引用车库2的config更新路径和摘要，源码启动
路径检查/namespace映射增加原有/userdata地图根支持，原哈希核对保持。初两次旧路径限制导致未启动
的日志保留，未把systemd-run受理当成功。默认无图选择不改，当前仍3.5独立有图配置。
IGO局部窗口40×40→24×24m，扫描20→12m，双costmap标记18→10m/清除20→12m；标准完整导航
输入avoidance点云max_range实读12m，FAST-LIO原始点云/3D定位不截断。速度.96/.48/.84及加速度、
4/20Hz、.7m车宽/余量、P3圆弧和2s启动窗口保持；online_coverage独立旧20m扫描分支保留。
正常启动最终session-20261114_231243-2/live2548779；保存的实测map-base作为新坐标系初值，经原ICP
重新确认LOCALIZED，非静态假TF。/map实读unknown=0/occupied=4658，扫描907有效射线最大11.9826m，
窗口/10-12m/速度参数全部匹配。操作者随后启动3.5，实读TRACKING/active=true，非助手发车，也不
据此宣称整轮自测通过。操作者23:13:28另点原自动匹配，最近仍在候选搜索；现有ICP已LOCALIZED，
助手未重复触发该搜索或改其阈值。无仿真/运动验证或额外录包，仅文件校验、板端加载及运行检查。
证据validation/garage_unknown_free_20261114含原图/配置备份、新图、摘要、失败启动和deployed.json；
旧包/地图原版/并行源码保留，无提交推送。本条替代旧图未知禁行与旧20/18m/40m感知设置。

2026-11-14 23:01 用户保留P3(12,4)修改到达路线，3.5指定地下车库建图2有图导航。实际原故障在
P2后的TURN24,4，非P3；新共享路线P2(24,2)→R2左弧→TURN(22,4,π)→原P3，后段/四测点/S两端
保持，参考55.62276m。黄色高亮改为真实圆弧片段，Qt提示/当前说明/布点图同步。原失败后实读栅格
527个细分车廓无占用，47项检查通过（含新圆弧切向/曲率），非新实车绕行验收。新增独立
config/selftest_precision_mapped.json；session在mapped也启自测节点，默认3.5，默认普通启动仍无图。
修复ROS把_default_experiment:=3.5解析float导致show_plan KeyError，规范为str。首次有图225218
启动及自动全局匹配通过，ICP确认LOCALIZED；Qt收到地图但视口黑屏，先居中/切页无效证据保留。
Qt初始化改为Ogre前曝光native父窗口、布局后显式startUpdate/queueRender，重编后正常重启，已实见
静态地图和实时障碍/路线，未用截图代替实时渲染。重启前保存实际LOCALIZED的map-base位姿，以新
camera_init-base转换为原自动初值接口的猜测，新点云重新通过原ICP；未伪造TF或降低定位条件。
最终session-20261114_225947-2，mapped/garage_mapping2_20261101，实读3.5 IDLE/map/新TURN与
P3坐标，速度.96/.48/.84、加速度1.2/.6、4/20Hz保持，cmd采样0。ICP复核overlap.9864/RMSE.1611m
是内部配准残差，非实尺精度。沿用地面标记须恢复原布点起点朝向再点击新一轮；助手未发运动目标/
清扫/录包，用户期间手动取消记录保留。证据validation/p3_rounded_mapped_20261114，报告
docs/reports/P3_ROUNDED_MAPPED_20261114.md。地图/旧包/失败/并行源码保留，无提交推送。
本条替代旧TURN24,4、旧无图当前会话及自测节点仅无图可用状态；默认启动配置不改。

2026-11-14 22:43 用户询问启动后停车。只读查明224152_5a9170为3.5/to_P1，起步6.528s后FAILED，
末位姿(2.939,.777,.333)，参考进度2.993m；点云窗口正常结束，restore_error为空，两障碍层true。
任务异常来自follow_section对最终P1整车占用的立即失败检查，finally取消目标，move_base为PREEMPTED，
非测量等待或急停。事后两代价地图实查：P1位姿(12.0145,-.0092,.000515)的含余量车廓内各有1个
lethal格(12.25,.35)、无unknown且未越地图边界；这是事后快照，不冒充失败瞬间的完整地图。
底盘四急停false，当前cmd/odom0，导航与相机保持。证据validation/stop_after_departure_20261114，
本轮未改运行代码/重启/发目标/清扫/开录，未提交；本任务失败不等于用户正式自测结果已评定。

2026-11-14 22:40 按用户明确要求，3.1/3.3/3.5/3.9整轮首次出发前暂忽略雷达障碍2s：
startup_obstacle_window.py复用两costmap/obstacles_layer动态enabled，保存原值、禁用并调用原clear_costmaps
去掉既有动态标记，wall timer到期恢复；取消/失败/退出提前恢复、RPC恢复失败重试。采集/FAST-LIO/
静态图层/急停不关，测量继续不重复，3.12和普通点选不启用。无新增速度/TF通道。真实ROS代价地图
lo隔离：两层631个lethal→0→631，2.0156s恢复；提前取消恢复通过。最初测试漏接增量图而超时的
脚本/记录保留，修正测试全图发布后通过；非实车发车验证。46自测+8相对覆盖、2运动配置检查通过。
用户随后要求IGO速度为原60%，已改前进.96/倒车.48/角速度.84，线加速度1.2/角加速度.6；保留
原制动.18、延迟/死区/转向响应/车廓/膨胀及4/20Hz。源码igo.yaml、Qt IGO保存值、板端独立
coverage_igo.yaml默认及相关限值同步并备份，TEB独立配置不改。README/IGO/自测说明同步。
原223330任务实读已CANCELED、未额外发目标。正常重启至session-20261114_223944-2/live2262044，
无图原点重置，两临时refresh随旧导航退出。新任务从源码正常加载，实读IGO五参数全匹配、4/20Hz、
两障碍层enabled=true，3.1/矩形IDLE。两录制服务inactive，助手未发目标/清扫机构/录包动作。
证据validation/startup_obstacle_window_20261114及igo_speed_60_20261114/manifest.json，原失败/地图/
录包/并行修改保留，无提交推送。本条替代旧速度1.6/.8/1.4、旧导航会话及临时任务PID状态。

2026-11-14 用户快速调整P2为(24,2)。共享MEASUREMENT/GUIDE同步，P2合并原ARC_OUT圆角出口，
移除重复零长度段；后续TURN24,4/P3/S两端不变，3.5仍四点停车继续。46自测回归通过，更新README/
自测说明和路线图。确认原3.5已由操作者取消、3.1空闲后，仅刷新两可选任务节点：rectangle-refresh
2194748、cleaning-refresh2194761，均BindsTo导航；原父会话/Qt/定位原点/相机保持。在线preview_precision
实读P2=(24,2)、Marker文字一致、任务IDLE；无目标/机构/录包动作，未提交。证据validation/p2_24_2_20261114。
当前session仍20261114_222506-2/live2138532；下次标准启动直接加载源码，不需刷新服务。旧任务和证据保留。

2026-11-14 22:27 用户要求循迹路线直接替代Hybrid全局参考，并将真实宽度.8改.7、修复P1精细停滞。
新增CoverageGlobalPlanner/set_reference_path（复用原srv、AUTO档位），3.1巡线/3.3/3.5/3.9按原
顺序整段交IGO，无Hybrid/Navfn搜索；原逐段必经点/8m前向片段/停点继续不变。普通点选及3.1
视觉目标接近仍Hybrid，3.12显式保持原策略；取消/测量等待/视觉切换只释放本任务参考。IGO保留
整车/制动碰撞，复用局部Dubins/RS种子及障碍旁接回候选，进度评分抑制拖延，近终点才调姿。
真实前后+1.22/-.52不变、左右±.35；padding.1保留，总1.94×.90。代价地图/覆盖几何/建图自体
宽度/BEV边沿同步，速度1.6/.8/1.4、频率4/20、膨胀/高度/刷宽/模型/标定保持。RViz全局层改名
Active global reference route，已有整圈/当前段及P点显示保持。P1纠偏触发由2*xy改最终AUTO至少
.60m，普通缓存用尽且未达真实容差则失效；没有放宽3.5的.08m到位容差。原冻结P1残差场景多次
独立延迟车辆回放仍停滞，尚未彻底解决所有精细恢复，失败证据保留，不能以整圈成功代替此结论。
54任务/相对覆盖、12缓存及IGO核心/两原调姿回归通过。最终真实插件+独立延迟车辆lo隔离整圈：
3.5三障碍113.32s、四点稳定偏差8.18/4.99/.31/2.19cm，等待无新目标/零命令；3.9三代表锥筒
92.87s，独立轨迹按序过S两端；共21814细分车廓无碰撞，余量.312/.526m。全局413/362次均
reference_path，任务后参数恢复；非实车尺量/真实S通道验收。不同候选/超时/早期脚本失败均保留。
正常重启已加载session-20261114_222506-2/live2138532/Qt2139879/rectangle2139875/3.1节点2139877，
无图原点重置，任务IDLE，5秒cmd0/scan-LIO-odom约10Hz/IMU200Hz。J6 move_base584533加载
IGO00516a5ba8e976b16a7dd70eca8b7d8eb3c34c2b1f45ea7d14cbb0effbcad9c7、global26a8788fadff1e368cbf6d5a3b9136e609e3d538f69a32111923e2142385fdf6，
inode/本地SHA一致、新服务注册、两costmap实读±.35/padding.1。BEV重载2138518，四路35381/
FCOS1072750继续；Qwen READY，两录制服务inactive。助手未发车/目标/清扫动作/开录，无提交推送。
证据validation/reference_igo_20261114与terminal_width_fix_20261114，报告docs/reports/REFERENCE_IGO_WIDTH_20261114.md。
本条替代上一条改动尚未实施/旧会话状态；旧地图/包/失败记录/并行源码均保留。



2026-11-14 21:40 用户反馈未到P2就停、路径走大弯。只读本轮213507_112866证实仍在to_P1，
无任何measurements/guides，P2未开始；约26cm位置残差后车体长时间不动，任务仍TRACKING/active。
实读IGO xy=.08、参考档位前进、reference_correction=false；终点纠偏条件只有2*xy=.16m，
比当前残差小，缓存又在.60m偏差内复用并已到最后一点，存在终点纠偏无法切入的逻辑缺口。
采样cmd有0至.22m/s、odom为0、四急停false；不能仅凭此断言硬件死区值或机械故障。
当前障碍快照中起点相对约9.3～11.5m直线段整车范围碰障，必须绕行；起步大弯缺当时完整地图，
不能以现在栅格冒充当时所有绕行原因。当前机制只下发分段点，参考线不是规划器的连续循迹约束。
已告知用户后调用原任务cancel，保留原起点/轨迹/地图与所有记录，不发新目标；导航/Qt/相机保持，
未重启定位/修改算法/放宽容差/开录。证据validation/selftest_field_stop_20261114含前后ROS快照、
真实地图/当前缓存路径、轨迹图与diagnosis.json。此条仅定位现场问题，终点纠偏及更紧贴参考线的
改动尚未实施或验证；此前模拟完成不等于本次实车成功。无提交推送。

2026-11-14 21:31 用户要求同时修改楼梯绕行和P1→P2抄近路。新增共享selftest_route_geometry，
3.1/3.3/3.5/3.9统一O→P1(12,0)→(22,0)→R2→(24,2)→P2(24,3)→TURN(24,4)→
新P3(12,4)→JOIN(2,6)→原左R2→(0,4)→P4(0,3)→O，参考56.47976m；S入口12,4/出口2,6。
开始一次采样车位/朝向并固定完整路线；分段目标不得越过当前参考点，不再直接P1导航P2。沿用8m前视，
参考接近段被挡可取段内最远整车净空接回点；普通Hybrid/IGO实时绕障/AUTO调姿，非强制路径。
辅助圆角入口/出口在1m内且原航向容差内自动接下一段；TURN/S端点仍原.5m/.3rad；3.5四测点仍
2m内收至.08、退3m恢复，收到规划器停稳回执后4次人工继续。3.1保留前视伺服/目标记忆/0.8m收尾，
分段进度累计不重置目标编号。3.12代码、车体/高度/膨胀/速度/求解器/模型不变。
地图增方向箭头、O/TURN/JOIN、新P3、黄改线/洋红当前段，S标签偏移避开重叠。Qt及桌面PNG/CSV/
说明已同步，旧资料备份保留。46项自测+原矩形8+3.12共8项回归通过，Qt编译及8类真实Qt隔离交互通过。
真实Hybrid/IGO+独立延迟车辆lo隔离：3.5三障碍208.72s完成/4次零速等待，模拟位置偏差78.5/69.7/
17.2/8.1mm；20910细分车廓无碰撞/最小余量.221m。3.9代表锥筒108.19s/11183姿态/.677m，顺序
经过两端；均非实车尺量或实物S验收。三次早期调姿过慢中断记录保留，不标通过。模拟之后仅改S标签
显示偏移，在线预览校验通过。证据validation/selftest_stair_detour_20261114/delivery_manifest.json、
validation/selftest_stair_ui_20261114；报告docs/reports/SELFTEST_STAIR_DETOUR_20261114.md。
已正常重启默认无图至session-20261114_212732-2/live1644534/Qt1645912/3.1节点1645904，定位原点重置；
实读Hybrid4Hz/IGO20Hz、scan10.01/LIO9.97/odom10/IMU200.18Hz，cmd0/无活动目标。其后仅空闲
rectangle节点正常退出，由BindsTo导航的autolabor-conbine-rectangle-refresh/PID1661677加载标签修正，
无再次重置定位；下一次正常start仍正式session加载。Qt实见全路线，preview_s_bend通过，新任务IDLE。
P1/P3/P4当前完整车廓净空，P2在40m滚动地图外未观测，不等于实物被占。两录制inactive，未助手发车/
任务/速度/机构或录包；相机/BEV/新地库FCOS保持，原地图/包/模型/并行工作保留，无提交推送。
本条替代20:49直接测点策略及21:00会话状态；实际3.5/S现场结果仍由用户测量与记录。

2026-11-14 21:00 用户要求重启默认完整导航。已正常stop/start，新session-20261114_205929-2/
live1404496/Qt1405929/自测1405926；临时rectangle-refresh随旧导航退出，最新版真实环境绕障任务已由
正式session入口加载。默认无图camera_init、Hybrid4Hz/IGO20Hz、底盘链/1.6/.8速度保持，定位原点重置。
实读scan10.01/LIO9.97/odom10.00Hz、IMU200.40Hz，底盘反馈约3Hz、四急停false，cmd0/目标空。
Qt实见点云、障碍及FAST-LIO健康100/100、四路BEV/BPU识别；四路35381/BEV22100/新地库FCOS1072750
沿用active，未重启或改模型。两录制服务inactive；未发目标/速度/机构动作或录包。旧任务/地图/模型/
录包和并行资料保留，无源码或参数改动、无提交推送。证据validation/default_restart_20261114_2059。
本条替代20:49导航会话及临时自测进程状态，3.5修正与现场待复测结论保持。

2026-11-14 20:49 用户反馈3.5参考线上障碍导致无法到下一点，并要求循线考虑真实环境。已停止本轮
3.5任务20261114_203652_9c86eb（P1后至P2，约197.88s，最接近.183m/航向误差.019rad，未到8cm），
保留起点/目标/轨迹；捕获IGO中间cusp容差也被收至.08，快照P2位于当时40m滚动地图外，不能据此
判P2实物占用；大幅坐标变化未证实定位跳变，未改FAST-LIO。代码改3.5各段直接普通Hybrid到固定测点，
不追矩形中间目标；所有本模块环线允许AUTO前后绕障。普通参考段在3m直线接近区被挡时仍可选择完整
车廓净空的接回点，由原Hybrid/IGO检查实际绕行路径。测点2m内才用.08，退至3m外恢复原容差，避免
长绕障途中收紧所有cusp；测点被占或离开地图覆盖则明确结束，不换点冒充到达。点位/朝向/四次停车
人工continue保留；无速度/膨胀/高度/车廓/模型调整，无新速度通道或全局门控。
14任务回归通过；独立lo真实插件＋延迟车辆三1×1m障碍(9,0)/(22,1.1)/(9,6)四点及返回145.38s完成，
模拟停稳42.0/64.0/40.2/26.2mm，15456细分车廓无碰撞/最小含余量间隙.033m。驱动误将新case列入
取消收尾断言，原失败JSON保留；修正驱动并对原始完整轨迹/5个目标/4次零速等待独立复核通过，未改原
结果。该次恢复参数快照未采到，恢复由单测与S完整回归覆盖。S回归6995位姿无碰撞/间隙.570m；均模拟，
非现场实尺或S验收。报告docs/reports/SELFTEST35_ENVIRONMENT_NAVIGATION_20261114.md。
仅正常shutdown已取消的rectangle节点，以BindsTo导航的autolabor-conbine-rectangle-refresh/MainPID1306385
加载；下一次正常start仍由session入口加载。导航session-20261114_200843-2/live980853、Qt982223、
相机/BEV/新地库FCOS1072750保持；定位原点未重启。仅preview_precision，新节点IDLE/3.5/active=false，
原xy.5/方向0恢复，scan/LIO/odom约10Hz、IMU200Hz，cmd0，旧目标PREEMPTED；两录制inactive。
未自动续跑/发新实车目标/开盘/录包。若沿用地面已量四点，用户须回原布点起点/朝向再开始；新start
仍以点击车位取原点。说明/桌面资料更新，证据validation/selftest35_obstacles_20261114/delivery_manifest.json。
模型/地图/原包/并行照片训练材料均保留，无提交推送。本条替代旧3.5全段8cm与固定参考中间目标策略。

2026-11-14 20:32 用户要求停止本轮照片采集，已正常stop autolabor-zed-training-photos-20261114；
manifest状态stopped，索引67张加首次确认1张，共68张，目录总计13451211字节，
采样实际132.8秒。照片/metadata/模型快照全部保留于桌面ZED地库石头训练素材_20261114_202921，
停止记录stopped_summary.json。仅停止照片采集，未关闭导航/相机/BPU或发实车动作；本条替代下条持续采集状态。

2026-11-14 20:31 用户要求从当前ZED采照片供后续训练，并明确现场4块石头。已启动独立
采样autolabor-zed-training-photos-20261114（1156685），输出桌面ZED地库石头训练素材_20261114_202921。
复用现有18885/frame左目校正RGB JPEG92、1280×720，无框/深度/BEV变形；每2s尝试，近似重复跳过、
至少30s保留一张，运行1800s自动结束，BindsTo原四路采集。非持续rosbag录制，不修改导航/识别。
新增tools/fcos_selftest/collect_zed_samples.py，保存原JPEG字节、帧号/SDK时间/内参/hash、模型配置快照，
未用识别结果筛选；漏检画面也保留。scene stone=4仅用户场景信息，非每图GT；所有图片未标注，
同场景split_group避免邻帧训练/验证混用。最初7帧尺寸/hash实查通过、0采集错误；实看参考帧确有4块，
记录reference_frame_review.json，不预造标注。桌面说明BOM/CRLF；current路径runtime/zed_training_collection_current。
原导航980853/四路35381/BEV22100/BPU1072750持续运行，识别约9.6fps；未发目标/速度/清扫动作，
无模型更改/提交推送。后续数量与是否仍采集须读manifest及service，停止可直接systemctl --user stop
该采样unit；保留全部既有文件/录包/并行工作。

2026-11-14 20:21 用户明确授权切换地库新FCOS。仅暂停识别，原pipeline_v2 --resume完成21图
固定NV12量化对照及104/166/21图真实JPEG94板验；再用备份旧profile同协议复测三组，数据/adapter
哈希一致。地库AP50均1，AP50:95 .887410→.910382；固定stone .58为旧21TP/1FP、新21TP/0FP。
旧104图五类AP50均值.928756→.929243，leaf .809776→.790855略降；公开person .997140→.997869。
公开集部分垃圾类退化，非全域提升；地库21图为AI复核框，非独立人工/现场验收。新HBM BPU固定NV12
任务中位27.718ms/P95 28.357ms；未把无标注类None当量化失败，stone AP50量化损失0。
新HBM 20791016字节SHA d6f35babec32c8fc8312685acccd22a28fac06c86a141484f1bc5c86bd214fb6，
已原子持久化/userdata/conbine_navigation/models/fcos_garage/<SHA>/model.hbm并校验；config/selftest_fcos.json
已切换第4轮新模型，旧fefcced...626a及原profile保留。阈值/NMS/Soft-NMS/地面过滤/模型接口不变。
识别1072750 live，5秒新增48帧约9.55fps，实际API模型哈希一致；Qt视觉页实见实时前视与BEV。
导航仍session-20261114_200843-2/live980853，四路35381/BEV22100未重启且全部live；本轮仅识别启停，
无助手目标/速度/清扫动作或录包，两录制服务inactive。证据validation/fcos_garage_switch_20261114，
报告docs/reports/FCOS_GARAGE_20261114.md及桌面BOM/CRLF训练状态更新，pipeline已记录production_activated。
原训练失败记录/源码/地图/录包与并行工作保留，无提交推送。本条替代旧“新HBM未板验/未加载”状态。

2026-11-14 20:10 用户已到场地并要求重启默认完整导航。已正常stop/start，板端旧guardian退出0，
新session-20261114_200843-2/live980853/Qt982223/自测节点982213，默认无图camera_init、Hybrid4Hz/
IGO20Hz、底盘链与1.6/.8速度保持。MID360已恢复：实读scan9.99Hz/LIO10.07Hz/IMU200.12Hz，
轮式odom9.99Hz、底盘反馈约2.91Hz、四急停false，采样cmd0/目标空。Qt真实窗口已实看点云及障碍膨胀、
FAST-LIO健康100/100、四路BEV和前视BPU识别中；四路均live，识别无错误。清扫装置UNKNOWN空闲，
两录制服务inactive；未发实车目标/速度/机构动作或录包。所有自测按钮由操作者点击，未自动执行。
仅正常重启与只读核对，未改源码/参数/模型/地图，未提交推送；证据validation/field_default_restart_20261114。
本条替代19:49导航会话与“雷达仍断开”状态，原任务实现与自测待现场验收状态保留。

2026-11-14 19:49 用户要求Qt新增3.3建图一圈、3.5四点停车人工继续、3.9实际S弯避障三个入口。
已新增独立SelftestExperiments节点替换session的rectangle入口，父类仅preview返回marker列表，3.1/3.12
运动方法未改。6×24/R2参考57.4226m；3.5 P1(12,0)/P2(24,3)/P3(12,6)/P4(0,3)，真实SUCCEEDED
停车回执后WAITING_MEASUREMENT，人工逐次continue，P4后继续回原点；末接近临时xy<=.08/AUTO，原yaw
及速度保持，退出仅恢复仍属任务的参数。3.9依用户最新指示保持y6直线，S_ENTRY(18,6)→S_EXIT(6,6)，
中间只发普通Hybrid出口目标，实时全车廓避障；没有预设S曲线/弯中点/虚拟锥筒/硬通道。70cm+锥筒，
原base高度过滤.25～.80m(离地约.50～1.05m)不变。最终按末段切线停车，不额外恢复起步航向。
10状态机/取消/S目标回归、8原rectangle、4几何、8真实Qt隔离检查通过；真实插件+独立延迟模型3.3
54.02s、3.5 81.96s(含4×2s停等)、3.9 62.20s完成，四点模拟停稳35.8/11.4/19.7/11.2mm；S仅3个
代表性锥筒，6930细分位姿无碰撞/最小padded车廓间隙.703m，不能称现场S通道或实尺定位通过。停等
取消/外部goal均不发P2；3.3模拟未生成地图。旧S提案、首轮S直线接近检查拒绝、中断/环境失败均保留。
Qt三卡移测试页顶部，预览/开始/停止，3.5等待时同按钮变继续。正常stop/start加载至
session-20261114_194651-2/live838325/Qt839722/任务839715；旧rectangle-refresh已inactive。
Qt实际进程与文件SHA8352fc0fc6ac46c1c51a52040b0e305a2d5132e45e8239df07f9ae048b903c3c一致，九
Trigger注册。仅调用preview_s_bend核验P1～4及入口出口，IDLE/relative_preview；默认无图camera_init/
Hybrid4Hz/IGO20Hz、1.6/.8/1.4不变。MID360仍按用户安排暂断，5s无scan/LIO/IMU，不能称发车就绪。
底盘采样cmd0，装置UNKNOWN，未发实车目标/速度/机构动作，未录包；相机35381/BEV22100/BPU沿用active。
两录制unit inactive，模型/地图/所有包与其他修改保留，无提交推送。Qt综合页已实见；用户终端处于活动窗口，
未抢焦点切测试页，三卡实看来自隔离Qt，截图已明确标注。说明docs/SELFTEST_RECTANGLE_MODES.md、
docs/SELFTEST35_MEASUREMENT_POINTS.md、README及桌面三模式准备资料更新；报告
 docs/reports/SELFTEST_RECTANGLE_MODES_20261114.md，证据validation/selftest_modes_20261114/
delivery_manifest.json及selftest_navigation_ui_20261114。本条替代19:31“只标注无停车”和旧导航会话状态。

2026-11-14 19:31 用户要求3.5四点标注，为与3.9联测做准备，当前车不动且起点定义为(0,0)。
已采用P1(12,0)、P2(24,3)、P3(12,6)、P4(0,3)m，X前/Y左，航向0/90/180/-90度；均在实际
6×24/R2路线直段，测量基准为初始base_link地面投影，四点偏差均≤100mm。统一坐标来源
scripts/selftest_precision_points.py，rectangle_track.preview增加四点粉色十字/坐标/箭头/0.1m圈，
每轮route.json保存变换后坐标。无TF时仅显示显式RELATIVE PREVIEW/WAITING FOR LOCALIZATION
相对示意，不发机器人位姿或TF；有定位后按起始车位转换，任务期间固定。原任务停车/速度/避障未改，
这次没有逐点自动停靠；原循迹仍连续行驶。8原rectangle回归通过，四点到实际polyline距离均0；
已读到当前ROS19个marker/386点path，Qt订阅两话题正常，状态IDLE/relative_preview。
只正常shutdown空闲rectangle_track并以临时autolabor-conbine-rectangle-refresh载入更新（PID697073），
BindsTo原导航，正常关闭导航即同停；下次正常start由原session入口加载。未重启完整导航/定位，仍
session-20261114_190259-2/live470281，其余Qt/相机/BPU不动；助手未发目标/速度/机构动作/录制。
用户仍在终端操作，本轮未抢焦点或点击地图，地图订阅已核实；静态布点PNG已实看。
桌面自测3_5定位精度准备_20261114含PNG、BOM/CRLF空白CSV和说明TXT；docs/SELFTEST35_MEASUREMENT_POINTS.md
及README更新，证据validation/selftest35_20261114/manifest.json。原3.1工作及全部包/地图/模型保留，无提交推送。

2026-11-14 19:11 用户要求准备3.1参考巡线＋ZED视觉回收。已新增selftest_cleaning node/geometry、
front_visual_servo及本轮已见目标记忆，Qt“测试”页新增3.1预览/开始/停止；默认空闲，只点开始才发目标。
6×24米参考环线、首直线22米含20米布点段；20单体（12常规/8难扫）和5混合堆仅作实物摆放标记，
绝不当检测。只取前视原始成员五类垃圾，排除person；横向±3米内最近优先、锁定后接近，其他已见点
保留记忆，失视野先重新观察且需新ZED帧才接管。前视API增加原始帧序号/SDK采集时间/原尺寸，按
采集时TF投地面；近端刷宽内消失后从第一张缺失图车位累计0.8m前向行程，不把远丢失/断流计成功。
复用move_base及原Hybrid/IGO/雷达碰撞，不发布新速度或TF，不启停清扫盘；刷具由操作者提前开启。
退出只取消自身goal、恢复仍属自身的参数，外部目标/取消不会被cleanup抢回。巡线进度须实际靠近
参考点2米，长绕行实际到达已发接回点才能跨窗推进，修复远处索引空转。末段前进，进度及原位置容差
达标即结束，不再额外终点调姿；8米真实接回可略过短段，此3.1功能不代表3.9严格全段/S弯。
6几何/28视觉记忆/21任务测试和9类隔离Qt检查通过。最终真实ROS插件＋独立延迟车辆＋合成前视
full_scene_190223约438.234s完成，35/35正向前刷交叉（12+8+15），29次0.8m事件(.801～.825m)、
pending0、45557细分车位无碰撞（空场）；末样本距起点.447m但仍.436m/s，不能称停稳误差或实物入箱。
无目标52.94s和剩余路段接回40.63s通过；此前静态障碍95.17s/最小整车间隙.637m证据保留。最终视觉
脱线整车范围约24.71×13.73m，4m通道/28×10参考场地不包含全部机动范围。所有失败/旧版本结果保留，
没有把模拟当BPU精度或正式3.1通过。报告docs/reports/SELFTEST31_VISUAL_PATROL_20261114.md，
说明docs/SELFTEST31_VISUAL_PATROL.md；桌面自测3_1巡线视觉回收准备_20261114含Windows可读TXT/
图/清点CSV/真实Qt截图。完整录制封包会复制任务记录；本轮未开录。
正常重启已加载至session-20261114_190259-2/live470281/Qt471778/任务471776，保持IDLE；
Qt SHA e82f4a540dc1bdf9bd021137d3823bbed787d21acede788435884edf0a17d41a，任务SHA
8150ccb86dcd133abd09289c9b00b25210d5529c88e376ed363191dac1124213。沿用默认无图camera_init/
Hybrid4Hz/IGO20Hz、速度1.6/.8/1.4，模型仍fefcced...626a；四路35381/BEV22100/BPU299089 active，
两录制服务inactive/MainPID0。用户已确认MID360及清扫控制器暂时断开、实验前恢复；当前无scan/LIO/IMU，
不是已就绪发车。底盘反馈在线、采样cmd/odom0，助手仅点Qt测试标签，未发实车目标/启盘/开录。
证据validation/selftest31_20261114/final_manifest.json及selftest31_ui_20261114；隔离模拟进程均退出。
原源码/模型/地图/录包及其他工作保留，无提交推送。本条替代此前导航会话及雷达在线状态，3.4/3.11/
3.13用户确认完成不变，3.1仍待实车清点。

2026-11-14 18:14 用户明确确认自测3.4大范围建图、3.11人机交互、3.13装备参数已完成。
已将桌面车库自测流程_20261113/01_自测结果记录表.csv三项记为可完成，备注来源用户确认；
3.4未补造具体面积或材料路径，3.13沿用用户提供40L/650mm。3.11既有包localization/20261113_224531
recording.json由not_evaluated改为success/result_source=user并记录确认时间，原封包验证报告与
ROS/视觉/视频数据不改；3.12失败记录及其他条目保持。已完成项累计3/13。此次仅更新档案，
未操作导航/硬件/录制。原记录备份与更新清单在validation/selftest_result_confirmation_20261114_181458，无提交推送。
本条替代此前3.4待完成、3.11未评定、3.13待完成的进度描述，不替代历史录制时间与实测来源。

2026-11-14 18:13 用户明确默认无图并要求启动完整导航。config/conbine_live.json已改mapless，
README默认入口同步；保留车库2为显式--mapped及原独立配置，未改速度/车廓/模型/地图。
启动前本机相关服务均inactive；恢复wlan0当前连接到板端1.100/32及10.100经1.100的临时路由，
SSH和板端回程10.50正常，未改保存profile/默认网关/清扫网口。普通start已实际启动
session-20261114_181059-2/live21911/Qt23060，无图camera_init、Hybrid4Hz/IGO20Hz、底盘链启用。
10秒只读采样scan/LIO/轮式odom约10Hz、IMU200Hz、底盘反馈约3Hz，四急停false，cmd为0且无目标；
camera_init→base_link实测TF年龄约.038s。Qt实见无图定位和实时点云/障碍，未实施行驶验收。
旧B link/receiver再次占识别锁、板端旧ISX采集残留；按原stop接口停止旧链路及重启采集后，
四路35381全部live、BEV22100、前视FCOS35594 live约9.5fps，沿用旧生产fefcced...626a模型；
未启用地库新HBM。Qwen READY，清扫装置仅空闲节点，未发机构动作。ROS及视觉Qt两录制服务
inactive/MainPID0，助手未发目标/速度/清扫任务或开录。证据validation/mapless_start_20261114_1810，
原源码/模型/地图/录包及其他会话工作保留，无提交推送。本条替代下方默认有图和旧会话/缺雷达状态。

2026-11-14 17:30 用户要求Qt体现清扫装置，并追加伸出/收回2s和3s按钮。新增顶部状态卡及
“清扫装置”页：组合启动、仅停盘、四个独立杆动作、刷新最近状态；直接异步调用原ROS接口，
订阅/status同步语音动作，不依赖ICP或AI授权。受理不冒充ON，杆计时完成不冒充到位；run_id仅tooltip。
runtime/node增extend_2s/extend_3s/retract_2s/retract_3s四Trigger，复用原CLI --duration，
EXTENDING/RETRACTING→ROD_DONE，独立杆不发电机开关/查询；忙时拒绝新杆动作，stop串行排队。
不自动重发脉冲，rod-only关闭不额外关盘；原语音仍组合启动3s和停盘，独立杆本轮只提供Qt按钮。
15worker测试、3组真实隔离ROS/CLI/TCP模拟、9类真实Qt隔离检查通过。首次功能通过但链接旧纵向
布局，保留first_build_vertical_layout；重编后两列界面所有按钮与状态同屏。最终Qt SHA
550095c2fa74d982d785fa12520792e49817a6ca0dc764184c4dc5b0ee005366，旧二进制备份
backups/qt_sweep_device_20261114。必要正常stop/start已加载至session-20261114_173034-2/live976804，
沿用车库2有图/Hybrid4Hz/IGO20Hz、底盘链启用；Qt已实看并仅点击顶部“清扫装置”标签，未点动作。
7业务服务均注册（另有ROS日志服务），生产状态UNKNOWN/run_id为空；Qwen READY，原采集587928/
BEV562545/FCOS607569保持active，两录制服务inactive。仍未收到雷达/底盘反馈/未完成地图定位，
不宣称行驶或实物动作验收通过；没有助手目标/速度/清扫start、未开录，未改模型/标定/速度。
证据validation/qt_sweep_device_20261114，说明docs/SWEEP_DEVICE_VOICE.md和README已更新。
源码/地图/录包及并行工作保留，无提交推送。本条替代旧Qt无装置页与旧导航会话状态。

2026-11-14 16:40 J6恢复连通（hobot/aarch64，当前经Wi-Fi路由，两端10.50/10.100互ping正常），
按用户此前启动授权已续启默认车库2有图完整导航，session-20261114_164039-2/live583982，Qt585224
已显示静态地图，实读Hybrid4Hz/IGO20Hz。Qwen READY，清扫节点585214空闲UNKNOWN，未发装置动作。
四路曾因旧SSH失败而缺ISX，正常重启采集至587928后四路live，BEV562545继续；FCOS被旧B接收器3015
占全局preview_worker.lock，正常停止宿主j6m-b-camera-link及板端j6m-b-camera-receiver（未disable、
未停clock/改源码），当前识别607569/板worker10544恢复live，2秒269→288帧约9.63fps，无错误。
udev目标设备重新登记已生效，清扫eth0已managed/administrative UP，原profile激活、IP0.50/24，
但carrier仍0/NO-CARRIER，控制器0.197不通；软件网口启用完成，实际物理链路待接通，不称机构就绪。
导航服务保持运行但未完成行驶就绪：5秒无scan/LIO/轮式odom/底盘反馈，CAN查询无回复且参数inf；
MID360配置IP1.112不通，ICP WAITING_INITIAL_POSE，Qt参数同步等待规划器服务。没有绕过原检查、
没有助手目标/速度/清扫start、没有开录；雷达/底盘供电连接恢复后再匹配位姿。桌面解锁且Qt窗口实见。
证据validation/default_start_sweeper_network_20261114/running_status.json及
validation/fcos_runtime_recovery_20261114/result.json。本条替代下条J6不通/Qt未开/等待认证状态；
保留源码/模型/地图/录包，不提交推送。旧B服务只停止，本机重启后仍可能自启，勿直接并发占识别锁。

2026-11-14 16:35 用户要求启动默认完整导航并启用清扫网口。已调用原start（默认车库2有图/
Hybrid4Hz/IGO20Hz），但J6 192.168.10.100不可达、备用1.100也No route to host，板端静态图
核验阶段失败，导航unit inactive/Qt未打开，未发目标/速度/清扫机构指令、未开录。标准视觉入口
仍启动四路PID562543与BEV562545，前ZED实时、左右后三路缺板连接，BPU识别unit inactive。
当前采集按原逻辑暂时停止开机自启的旧B sender3200，旧camera-link3199仍active；未改旧工程。
清扫eth0(MAC6C:1F:F7:C4:82:83)仍DOWN无IP；nmcli managed yes被接受，但启profile报strictly
unmanaged，udev信息缺初始化/UDI placeholder。sudo -n需要密码，已发起仅此设备的标准pkexec
udevadm trigger --action=add --subsystem-match=net --sysname-match=eth0，等待操作者桌面认证，
exec session99760可继续poll；尚未确认修复或网线物理状态。已异步请用户完成认证并确认J6接线。
没有重启NetworkManager或改eth1/Wi-Fi。桌面截图为黑屏，不能据此确认认证窗口显示。证据
validation/default_start_sweeper_network_20261114/status.json；下一轮先核实认证/网卡/J6状态再续启，
不要把本次启动命令返回0当成导航启动成功。此条替代此前所有视觉采集关闭状态，源码/模型/包保留。

2026-11-14 16:37用户新增网线后要求检查J6。原eth1至192.168.10.100仍ARP失败，USB eth0
（原清扫网卡）仍unmanaged/DOWN；sudo -n提链路因需密码未执行，未更改该口或其原profile。
定向从wlan0探测板端另一口192.168.1.100成功，NM运行时新增该IP/32直连及.10.100/32 via .1.100，
恢复默认地址SSH；实读hobot/aarch64/J6E MatrixB、两板端地址符合原设备，未改板端网络。
当前走Wi-Fi局域网（host .1.117），不是已验证eth1直连；只改当前活动连接路由，已保存Wi-Fi profile
路由前后相同，不改默认网关。证据validation/j6_reconnect_20261114，原导航/相机/录制服务均inactive。
FCOS 12轮/4800次更新已于夜间完成，训练约8101s，选第4轮；地库21图float AP50=1，严格AP50:95
.918154→.948300；旧五类mean .923526→.910966，其中旧stone .978398→.881188，非全域均改善。
O0/default nash-m HBM约8113s编译，05:51完成，20791016字节，SHA
 d6f35babec32c8fc8312685acccd22a28fac06c86a141484f1bc5c86bd214fb6，文件/目标/哈希实查一致。
连通后已启动autolabor-fcos-garage-board-20261114继续pipeline_v2 --resume，复用完训/导出/HBM，
私有临时HBM已上传校验，目前保存图板验进行中；生产profile仍旧fefcced...626a，不启动导航/相机或运动。
首次板验因板端开机自启旧j6m-b-camera-receiver持有preview_worker.lock退出1；无相机TCP连接，
旧结果仍11月1日，已正常停止该空闲旧service（inactive/MainPID0），无禁用开机项或修改原配置。
失败产物保留failed_attempts，autolabor-fcos-garage-board-retry-20261114已重新启动同一--resume验证。
后续进度实读runtime/fcos_garage_20261114/pipeline_v2/pipeline.json。本条取代仍训练/板卡离线描述，
保留所有旧失败/原包/源码/其他会话工作；未提交推送。尚未验证双机ROS回程，离线板验只需SSH。

2026-11-14 用户要求复用robot_ws_agx的清扫装置，未来用自然语言执行“转盘＋拉杆伸出3秒”。
已只读复制原SweepDeviceControl与sweep_test，后者仅增加--lock-dir；原TCP地址192.168.0.197:50003，
复用recovery-start（一次伸杆3s/ACK后开盘/等待定时及电机回读）和off --verify-stable（不收杆）。
新增sweep_device_runtime/node、config/sweep_device.json及三个MCP工具，完整导航正常启动空闲节点；
实际控制仍经原AI授权，明确请求才动作，普通覆盖/视觉清扫不隐式开刷。异步同run_id等ON/OFF，
重复启动不重发伸杆，启动中stop串行排队；装置启动失败/启动中取消尝试停盘并记录是否确认。协议无杆位置反馈，
position_confirmed=false，get_status为最近操作缓存。正常导航退出仅停本会话用过的装置，不收杆；
原控制器只有单TCP客户端，启动脚本跨bwrap私有/tmp绑定原宿主锁同inode，配置坏不阻断普通导航。
28原协议/共享锁＋11worker＋23装置Agent＋25原Agent＋9MCP测试通过；仅lo隔离真实ROS/node/CLI/
模拟TCP和真实ROSBackend三方法联调通过，无map/odom/ICP也能ON→OFF，无实物动作；坏配置启动脚本
及跨namespace flock检查通过。测试进程均退出，未加载Qwen/ASR、未启动导航/相机/录包或发车。
专用网卡MAC6C:1F:F7:C4:82:83当前eth0无carrier且unmanaged，原NM profile autolabor-agx-sweeper
为192.168.0.50/24；本轮未改网络，控制器线路接好后再启原profile，勿覆盖eth1的J6/雷达链路。
代码下次正常导航启动加载，实物验收待完成；六导航/视觉/录制服务inactive/MainPID0。证据
validation/sweep_device_20261114、说明docs/SWEEP_DEVICE_VOICE.md；来源工作区、其他模型训练与源码
改动保持，无提交推送。本条只新增装置接入状态，不替换此前6×24避障/3.12修复或FCOS训练进度。
组合任务已允许“启动装置→覆盖→停盘→返回”；覆盖与返回间只放明确的停盘/状态查询，
保留用户要求的停盘和返回顺序，不插入其他移动或新覆盖。

2026-11-14 地库FCOS验证协议修正：初始旧模型在模型辅助标注val上AP50/AP50:95均1.0，
旧pipeline在27次更新、0完整epoch时停止，DataLoader因service SIGTERM失败原日志保留，未选新权重。
21张val重新从无框原图独立画紧框，标注仍为AI非外部人工GT；data_v2的训练/测试注释和val图身份
与原版一致，仅21验证框改变。v2在首个epoch结果前冻结：AP50不降>.01、旧mean/person不降>.03，
按AP50:95严格提升，平局时固定0.58 F1改善；10边界/真实COCO阈值匹配及原采样检查通过。
从原生产权重重开autolabor-fcos-garage-20261114-v2，启动2026-11-14T01:20:07.221886+08:00，trainer120655；
运行目录runtime/fcos_garage_20261114/pipeline_v2，数据data_v2，当前开始基线评估/12轮后台训练。
v2基线完成：地库stone AP50=1、AP50:95=.9181536、固定.58为21TP/0FP；已实跑25批，
损失/梯度有限、新旧图实际混合，尚无整轮新验证结果。旧目录pipeline及data完整保留，不作为新对照提升；独立框SHA1602aaa692786e52a56cb8bafc9b5b6044ae564050b20e83ad3fa5c69f962550。
新trainer SHA c994c8310e02070ec882411dc61104186fb3a6978e99f8c09d7221a404f4db67；桌面状态/恢复命令
与报告已指向v2，原模型/运行阈值不变，设备仍关闭。本条替代下条正在运行的v1进程与AP50选模规则；
未获得正式训练提升或新HBM结果，后续须实读pipeline_v2/pipeline.json与train/run.json。

2026-11-14 用户要求用62GB卷aaa模型训练的地库实拍训练当前FCOS，允许夜间慢慢训练。
五ZIP241图全复制到runtime/fcos_garage_20261114/source并校验，源盘不改；原包无标注。
AI逐图补框/校正后保留102图168框：新train60图88框、地库val21图21框、test21图59框。
石头按完整连拍段A/B/D训练、C验证、E测试，连续近重复及5张严重模糊/截断另列排除，原图全保留；
四小类25图全train。标签为AI视觉复核非用户人工GT，同车库同实物不能称跨场地泛化；test未用于选模。
混入旧2045图，原104实物/166公开验证独立保留；官方EfficientNet-B3 FCOS六类1280，初始化当前
06c44d...68d8权重，FP32/固定BN/12轮×800采样/batch2/lr2e-5，新旧各50%，新域石头权重3/7。
4步真实Orin CUDA smoke约11.94s通过，1158669个未知背景类别梯度检查通过；50批保存可恢复last，
每轮不可变epoch；选模预冻结地库stone AP50提升且旧五类均值/公开person分别不降超过3个百分点。
01:14:30 systemd后台autolabor-fcos-garage-20261114启动，pipeline PID99475/trainer99482，初始阶段
baseline_evaluation。主机Linger=yes，终端断开不结束作业；这是正在训练，不是新精度或HBM已完成。
后台后续为合格候选导出/核对、train64张校准（新域2/2/2/8/2/0）、共享参数分离、nash-m O0/default
编译和私有板验。Box64实读HBDK4.11.11/hmct2.8.4/tc_ui3.5.16；J6M当前No route to host，
编译后如仍离线则保留模型并标等待板连接，不启动设备或替换生产profile。无合格候选则保留旧模型。
新增prepare_garage.py/train_garage.py/run_garage_pipeline.py，原PTQ入口只增可选域和逐类校准配额，
旧调用缺省保持。64张校准隔离检查及6项恢复检查通过；失败产物留failed_attempts，恢复需同数据/初始化。
证据validation/fcos_garage_20261114，说明docs/reports/FCOS_GARAGE_20261114.md，桌面
地库FCOS训练_20261114含BOM/CRLF使用说明和动态阶段TXT。当前导航/Qt/四路/BEV/识别/录制均关闭，
未运动/启相机/发目标/提交推送；原模型/阈值/地图/录包与其他会话修改保留。后续进度须读
runtime/fcos_garage_20261114/pipeline/pipeline.json和train/run.json，不能仅凭本条认定完成。

2026-11-14 用户要求6×24参考环线实时避障并修复之前两个语音执行问题。已改任务Python、
Qt和IGO全局扫描配置：不再ENFORCED_SWEEP，8m前向目标/最多18m寻接回点，整车检查及3m
接近段、完整和增量代价地图；全局扫描标记5→18m/清除20m，物理高度/膨胀/速度保持。
环线从当前顶点前24左6，三个远端角R2，最后直边回顶点，57.4226m，终点相对初始朝向-90deg；
取消额外恢复起点朝向的倒车复位，避免其绕圈。仍无S弯/不自动判3.9通过，按钮只点击发车。
3.12中心线先行、共7条，后续倒车换行/前进清扫，再独立返回；清扫参考线也普通Hybrid避障。
任务退出恢复方向/容差，原速度1.6/.8/1.4与全局4/局部20Hz保持；无图前进2米先前修复保留。
Qt最终编译通过，21任务/几何+24语言/后端回归通过；实际payload有/无图展开验证18/20m，
校时测试mock更新，均无远程运行。隔离真实ROS插件+独立延迟车辆：静态停放车辆/途中6m外
新增障碍环线分别52.02/52.03s完成，含余量车廓最小间隙.714/.734m，回顶点误差.393/.368m；
3×10七条及返回229.94s/.342m。独立Shapely细分35348位姿无碰撞；均模拟非实车，详细限制
见docs/reports/COVERAGE_AVOIDANCE_20261114.md、validation/coverage_avoidance_20261114。
早期绕圈/停滞/过近接回点/无效障碍插入/中断证据保留，未删除失败或标正式自测成功。
暂停期间本机00:39:18重启，旧导航/Qt/相机/录制均退出；恢复工作时J6 192.168.10.100
无路由，备用已知1.100超时。本轮没有重启生产、发实车目标/速度/任务或开录；新Qt和配置
尚未实机加载，设备恢复后正常start --mapping应用。原默认有图模式未改，原地图/模型/所有
录包及其他修改保留，无提交推送。本条替代此前“修正未实施”和“旧会话继续运行”状态。

2026-11-13 23:49:19用户结束3.12录制并明确标失败。正常封存
rosbags/自测3_12自然语言任务分解_20261113 → localization/20261113_234557，ROS跨度
23:46:02.989～23:49:19.856（196.868s），封包时4,172,908,603字节约4.17GB，4ROS+4视觉bag+4Qt视频；
索引/容器检查通过，无.active，未全量解码。experiment_result=failed、来源user，两录制服务inactive。
只读复盘：Qwen宽3长10/覆盖后返回分解正确，首条入场点在任务起点后.5m右.235m、同朝向；
Hybrid首选11.4516m全前进路线（有效半径1.64m/倒车权重4/反向0/换向0），实走TF累计10.2223m，
全为TRANSIT、横向左偏最大3.359m。15.56秒后切清扫时MODE_ENFORCED_SWEEP+GEAR_FORWARD
被真实插件拒绝“planner mode and expected fixed gear are inconsistent”（非Hybrid需GEAR_AUTO）。
任务FAILED/active=false/完成0条、未执行返回；旧模拟服务替身始终返回success，未覆盖此协议。
本轮没有修改或重试运行代码，首条入场及档位接口仍待修复；修正应以当前车位直入首条，后续
换行按车体约束设计，再用真实插件服务验证。证据validation/selftest312_failure_20261113与包内
failure_analysis（含实走/规划对照PNG与报告）。导航2810596、Qt/相机/BEV保持运行，未发新目标。
本条取代本包持续录制状态；3.11及其他数据保留，无提交推送。

2026-11-13 23:45:57用户要求开始3.12录包，已启动完整录制
rosbags/自测3_12自然语言任务分解_20261113 → rosbags/localization/20261113_234557。
ROS录制2849071、视觉Qt录制2849109均active；两秒检查ROS/视觉bag/Qt视频字节持续增加，
视觉状态随包initial_recording_check.json；桌面ScreenSaver=false。所有ROS话题含未来新增话题、
Qt录屏、四路相机与BEV结果持续记录；metadata标3.12、结果not_evaluated，保存本轮接口修复说明。
沿用session-20261113_234104-2无图Hybrid4Hz/IGO20Hz，未重启导航、未发目标/速度/清扫start；
任务由用户手机语音发起。3.11包保留，新3.12包当前持续录制，等待用户结束；未提交推送。
本条替代上条两录制服务停止状态，导航/视觉配置不变。

2026-11-13 用户报告3.12手机“前进两米”被静态地图ICP拒绝。已修复无图相对导航：按当前
导航frame与新收到/Odometry对应时刻的base_link TF计算位移，沿用原0.8s接收超时；有图
仍检查ICP/地图摘要。无图普通目标不依赖静态覆盖管理器，桥/global普通策略移除写死map，
按实际IGO/TEB取无朝向协议，IGO声明既有协议。复用原SSH校时脚本新增--host，完整启动前
一次校时（失败仅日志非新门控）；Wi-Fi转接时原NTP未同步，两端原差约1.6s，本次校时-5ms。
53后端+29桥+8区域任务测试通过；隔离真实ROS插件合成(5,5,90deg)→(5,7)目标/路径/完成回执
通过，终点用合成位姿注入，非实车运动。当前session-20261113_234104-2/live2810596，
无图camera_init/Hybrid4Hz/IGO20Hz，底盘正常启用；新会话原点已重置。Qt/四路1850681/
BEV1850683/FCOS1850709继续运行，AI为会话内正常子进程2811937，旧临时AI/区域服务inactive。
手机解析与控制授权恢复，现场TF约0.161s时间差、相对2m目标仅内存截获未下发，任务和区域IDLE。
新global库4b74155e80b17a52677b5606d23de8fcaf7cfe5d524891dd66c1359c99ae1a15，IGO
60b11b8996da385852f33a5a0eaba205cecfc2260ef995763cf55294bf48e600，实加载哈希一致。
两录制服务停止，3.11封存包保留，未开3.12包/发目标/自动清扫；3.12仍由手机用户发起，
手动开刷，覆盖完成再返回，本轮不宣称实车通过。证据validation/ai_mapless_relative_20261113，
说明docs/reports/AI_MAPLESS_RELATIVE_20261113.md；早期测试配置失败记录保留，无提交推送。
本条替代旧导航会话/临时AI进程状态；其他录包、地图、模型与修改保留。

2026-11-13 23:18用户要求保存3.11录制，已正常停止并封存“自测3_11人机交互_20261113”
→rosbags/localization/20261113_224531。ROS跨度22:45:37.711～23:18:05.323，1947.612秒
（32分27.6秒），40,853,335,057字节约40.85GB；33个ROS包＋33个视觉包＋32个Qt视频。
全部bag索引与视频容器检查通过，无.active；未全量解码所有帧。recording_state=stopped，
experiment_result=not_evaluated（用户称录制完成，未替其判自测通过），包内finalization.json。
两录制服务inactive/MainPID0；导航2292080与四路1850681/BEV1850683/FCOS1850709保持active，
未取消/发送车辆任务，未开新包。原包/源码/地图/模型保留，无提交推送；核对日志
validation/selftest_hci_language_20261113/finalize_hci.log。本条替代上条本包持续录制状态。

2026-11-13 23:00用户要求保存环线并准备3.11/3.12，明确手机网页App录音，已确认手机可打开。
6×30m顶点版本保存于backups/selftest_rectangle_6x30_20261113_224529（源码/Qt二进制/证据与SHA清单）。
22:45:31开始完整录制“自测3_11人机交互_20261113”→localization/20261113_224531，
ROS2359563与视觉Qt2359594持续active；未停止/删除本包，结果未评定。
新增前方矩形覆盖与返回两个MCP工具，Qwen按宽3长10分解；region在执行起始base坐标前刷1.22m
前方长10m、左右合计3m，0.65刷宽/至少15%重叠生成6条前向线，两端加原0.5m容差余量。
线间转场与返回使用原Hybrid/IGO，允许倒车和区域外调姿；实际刷具仍由操作者手动开启。
独立relative_coverage节点复用rectangle的原目标/参考线接口，按任务编号取消，失败不执行返回；
返回点在覆盖开始时记录，使用当前camera_init，无伪静态地图/新速度通道。原6×30行为测试仍通过。
新增8项几何/模拟编排/取消顺序测试、原环线7项与AI63项回归通过；真实Qwen三种说法均正确，
13.46～16.42s；实际手机HTTP文字→AI→ROS任务计划预览通过25.87s，未执行实车覆盖。
期间发现并修复源码MCP包无法导入新生成srv的问题（extend_path）；pytest缺失后用项目已有nose。
保留session-20261113_223631-2/navigation2292080及原相机；仅更新空闲AI并增相对覆盖节点，
临时systemd服务autolabor-conbine-relative-coverage、autolabor-conbine-sweeper-ai-refresh均BindsTo
原导航，会随其停止；原AI2293388已退出为待父进程回收僵尸，无运行代码。下一次启动由session脚本
正常管理新节点。phone ASR READY、Qt会话有效，用户本次授权下已启用原parse/control开关；
本机麦克风授权仍false，手机录音独立可用。已告诉用户可开始，助手未发目标或清扫任务。
记录validation/selftest_hci_language_20261113，包内selftest_language_ready.json；AI语音事件均录ROS，
stop时复制relative_coverage任务记录及AI日志。当前录制继续，等待用户操作/结束指令；未提交推送。

2026-11-13 22:38用户将矩形循迹改为6×30m、从顶点出发。已更新geometry/node/Qt/README：
点击时base_link为顶点，前方30m、左侧6m，逆时针2m圆角（保留2m短边直线），先前进2m入环，
沿环一圈再由原Hybrid返回点击位姿，允许短倒车；环线461点/68.56344m，名义周长72m，
入环返回另计，不含S弯。预览绿色箭头标顶点/车头；原车廓/速度/规划器参数保持。
七项几何及模拟任务编排测试通过、Qt最终编译成功；正常重启无图导航至
session-20261113_223631-2/live2292080，实读Hybrid4Hz/IGO20Hz、camera_init、矩形IDLE，
在线预览反变换边界[0,30,0,6]及入环点[2,0]通过。scan/LIO/odom约10Hz、IMU200Hz；
无活动目标、cmd采样0，但轮式odom采样非零，未宣称实车静止或已完成循迹实测。
四路1850681/BEV1850683/FCOS1850709沿用active，两录制服务inactive/MainPID0；未发任务/目标，
未开新录包。证据validation/rectangle_corner_20261113/，含路线图及重启前后记录。
原地图/其他录包/模型及其他会话改动保留，未提交推送。本条替代旧10×30短边中点设置与旧导航会话。

2026-11-13 22:21用户明确要求停止录包并删除本次包。已正常停止ROS与视觉Qt两录制服务，
均inactive/MainPID0，无.active；核对名称/会话后删除“自测3_9_10x30矩形循迹建图_20261113_第1次”
对应localization/20261113_221409全部51文件、8,568,650,208字节，并移除命名链接及指向它的
runtime/localization_recording/current。未删除其他录包、独立session建图/源码/模型。
无图导航2093533、四路1850681/BEV1850683/FCOS1850709仍active，未发目标或改任务。
证据validation/rectangle_track_20261113/deletion.json。本条替代下方本包持续录制状态。

2026-11-13 22:14用户要求3.9循迹自测：重启无图导航，Qt增加点击时以车体为短边中点、
沿车头前方30m/左右5m的10×30m矩形循迹建图按钮，并明确由助手录ROS、用户拍现场视频。
已实现scripts/rectangle_track_node.py及geometry，Qt“测试”页“循迹覆盖 · 10×30米矩形一圈并建图”
和停止按钮。默认空闲，点击才采样当前TF，自动入环→3m圆角矩形一圈→返回点击位姿；中心线
约74.8477m、名义矩形周长80m，入环/返回另计、不含S弯，不自动报正式3.9通过。
复用现有move_base及set_enforced_path，12m前向片段/剩4m续接，保留碰撞/速度约束；重复点击
不叠加任务，普通取消/外部目标终止本轮。每次单独建图保存二维图与PCD、路线和实走轨迹；
online_coverage_mapper新增fixed_frame可选项默认仍map，矩形使用camera_init，无新增TF/速度中继。
完整录制stop时复制session/rectangle_track到包内selftest_rectangle；七项几何和模拟任务编排测试
通过，Qt编译及实看按钮通过；未由助手点击开始或做实车环线验收。README含操作方法。
已正常停旧有图，start --mapping启动session-20261113_221145-2/live2093533；实读全局Hybrid4Hz、
IGO20Hz，两代价地图camera_init，底盘链启用，scan/LIO约10Hz、IMU200Hz、odom约9.07Hz。
采样无目标、cmd/odom0，四急停false；原相机/BEV/FCOS服务继续运行。默认配置仍车库有图，
此次显式无图。22:14:09开始完整录制rosbags/自测3_9_10x30矩形循迹建图_20261113_第1次
→localization/20261113_221409，ROS2112406/视觉Qt2112448 active；Qt52帧、视觉86帧/四路108帧
无错误并继续增长，桌面已解锁。当前持续录制，用户自行点击发车；未替用户标成功。
只读预览504采样点中320在当前滚动地图内，14点落在>=99代价格，远端未观测；需用户按现场
调整起点/朝向，未为固定矩形清除障碍。证据validation/rectangle_track_20261113/及包内selftest_setup。
导航/Qt/相机/录制保持运行，未提交推送，原地图/模型/录包和其他改动保留。

2026-11-13 21:40用户要求加载上次地下车库地图。已核对成功录包“地下车库建图2”及板端原地图，
默认conbine_live.json改mapped/garage_mapping2_20261101，二维926×1147格/.1m，原PCD1587414点，
PCD SHA55c112a302f308e7fe4353cbd2e2491d2a79b281fe01513be0f11587a1656d02；全文件哈希一致。
保留混合A*4Hz/IGO20Hz及昨日车体/速度/膨胀设置，按原车库配置保留手动初值高度-0.201389，
不套用旧XY/yaw、覆盖路线；原8月地图及独立命名导航配置不变。README说明默认入口已同步。
正常默认start启动session-20261113_214046-2，导航/Qt/底盘接口及四路/BEV/前视BPU均active，
主PID1850530、视觉1850681/1850683/1850709。ROS地图内容与原PGM完全一致，先验点云发布131715点
（定位器降采样），启动等待初值；21:42:08界面自动匹配因数据未更新拒绝。21:43:29操作者使用
手动初始位姿，21:43:37 ICP为LOCALIZED、map到base_link连通，参数同步完成；助手未发初值或匹配请求。
末次只读采样定位overlap .4619/RMSE .2972m，为ICP内部残差而非独立实测误差；scan/LIO约10Hz，
IMU约183Hz。底盘反馈有延迟，末次coverage报告odom stale，不能称行驶验收就绪；未放宽检查。
助手未发目标/速度/清扫，采样cmd为0、活动目标空，两录制服务inactive/MainPID0。导航/Qt/相机
保持运行，记录validation/garage_default_mapped_20261113/；未提交推送，原地图/模型/录包保留。
本条替代此前默认无图/8月地图和全部关闭状态；本次仅地图切换加载，未进行新行驶测试。

2026-11-13 用户要求混合A*全局默认频率提高到4Hz。已更新conbine_live、navigation_igo_hybrid、
navigation_teb_hybrid三个JSON、session缺省、组合与导航两层launch条件默认，以及现有打包检查。
Navfn仍1Hz，IGO仍20Hz，TEB仍10Hz；全局/局部地图刷新5/20Hz及昨日巷道优化保持，未改求解核心或库。
README当前说明、IGO文档与桌面导航切换说明同步；桌面5/6入口自动使用4Hz。实际打包函数的远程
调用全部mock，4个payload及有/无图8组合展开检查通过，语法与diff检查通过；不是4Hz实车/板端性能
验证，不承诺每次新搜索均在250ms内完成。证据validation/hybrid_global_4hz_20261113/，原2Hz实测记录
保持历史值。下次正常启动加载，本轮未启动导航/Qt/相机/底盘/录制或发目标，未提交推送。
本条取代下方当前全局默认2Hz描述，原始录包/地图/模型与其他工作保留。

2026-11-12 用户要求优化11月11日混合A*＋IGO录包中的巷道抽动、慢调姿、保守膨胀及左右换路。
本轮仅只读录包、本机独立动态模型、J6隔离ROS插件测试，生产导航/Qt/相机/底盘/录制始终关闭。
录包21:33:30～35:40最终cmd中位−.1287m/s，90.75%轮式速度在±.0124内；IGO原20Hz/P95约28.36ms。
生产IGO新增drive_speed_floor=.22作为非零期望驱动候选下限，仍经原slew/物理预测/碰撞制动检查，
物理speed_deadband保持.12；单独增大物理死区至.20的失败候选未采用。修复换向点被最终.5m容差
跳过：cusp最多.2m/.15rad，位置再限段长25%，最终目标仍.5m/.3rad。新几何路径清停车状态与
warm start但保留已发执行器历史。全局缓存按当前档位段及位置/朝向匹配、复核剩余路线与连接扫掠，
允许.6m/.6rad偏差；新搜索更新seq，复用保持。原36次同目标变路冻结输入35可保留/1需重算，
不是实际重驶减少35次。IGO软膨胀全局/局部1.2→.8m，衰减均3；地图刷新1/10→5/20Hz，
规划仍全局2/局部20Hz、3线程，1.6/.8/1.4速度、完整1.94×1m padded车廓、雷达过滤保持。
最终J6录包栅格＋独立延迟车辆(.18合成死区)闭环36.851s到达，734次IGO全有效/P95 19.851ms，
全局74次中2搜索/72复用，搜索129.939/42.380ms、复核P95 11.949ms；独立8469细分位姿无碰撞，
停车后2s误差.4244m/.0282rad。三个旧停滞状态当前换向容差下6.75/5.45/14.85s到达，另1983细分
复核通过；10通用动态病例及J6四连续目标通过，后者13.35/13.25/12.50/34.60s、IGO P95 18.422ms。
这些均仿真非新实车，调整仍有多次，未宣称抽动全消。5组IGO/10缓存/8原Hybrid回归及实际8组合
launch展开通过。初期参数未生效、死区低估运动、短换向未修版本的失败均保留。最终证据
validation/navigation_corridor_20261112/j6_corridor_cusp、j6_integration_final及final_manifest.json，
报告docs/reports/IGO_CORRIDOR_20261112.md。IGO库SHA b81093535bc396fe1db383e3a369d32725514660f0aa48b7931fdcdc899d44bf；
global插件8fa7d5d40d70c2e83234602a4ebc7db63635c98ecccd1c3eba67001cd3c1bfff，Hybrid核心仍7b2ebb8606e3164a718469d4fd997538129d6f5e64b88d1a82027da6a341445a。
与两次J6最终测试副本及适用的实际启动payload一致，Navfn保留旧coverage配套库。下次正常启动加载；
无提交推送，原地图/模型/录包与其他工作保留。收尾六本机服务inactive/MainPID0、板端实验及生产
相关进程均无残留。本条替代此前相应参数/库状态，不改变11月12日全部关闭状态。

2026-11-12 21:21用户要求关闭完整导航所有硬件。已正常顺序停止conbine_live、bev_perception、
camera_bev、four_camera_view，四脚本退出0，session-20261112_112151-2板端guardian returncode0。
Qt/导航/雷达采集与FAST-LIO/底盘接口/BPU识别/BEV/ZED及三路ISX采集均退出；六本机相关
服务及旧sender/link均inactive/MainPID0，两录制服务原已停止。两端相关进程/监听无残留，
ZED与ISX独占锁实际可获取后释放，底盘串口无占用；Qt窗口已退出。仅停止软件采集和控制，
未关闭主机或板卡操作系统、未切断硬件电源。证据validation/full_shutdown_20261112/verified_shutdown.json。
原源码修改/地图/模型/录包全部保留，无提交推送；本条替代下方导航和相机继续运行状态。

2026-11-12 11:46用户询问ZED异常。本轮检查期间内核记录11:42:21～22 USB断开、11:42:31～32
重新枚举，采集线程报CAMERA MOTION SENSORS NOT DETECTED退出；不能据此认定相机硬件损坏，
也未取得此前黑屏原始帧以确定其原因。正常重启四路采集为1050420，ZED RGB图像实看正常、
四路live；随后原BPU连接Broken pipe，仅重启识别为1068757恢复live，2秒处理107→125帧，
约9.5fps、error=null。BEV1234255和导航881532/session-20261112_112151-2未重启；Qt截图
确认前视及BEV恢复显示，终端部分遮挡。模型/阈值/标定/深度NONE保持；未发目标/速度/清扫，
两录制服务inactive。证据validation/zed_image_check_20261112/含USB日志、原图、状态及截图。
未改代码或提交推送；本条替代上条旧相机/BPU PID，导航及视觉继续运行。

2026-11-12 11:21用户要求默认无图定位并立即启动。conbine_live.json新增localization_mode=mapless；
普通start/live-start按配置选择模式，--mapped显式有图、--mapping显式无图；旧命名地图JSON
无该字段时仍有图。navigation_mode有图显式传--mapped；普通两模式均自动启动后台视觉，
在线覆盖仍由原脚本选择视觉后端。5种入口mock命令检查、语法及diff检查通过，README同步。
已按无附加模式参数的默认start启动session-20261112_112151-2/live881532，Qt最大化置前，
实读无图camera_init、Hybrid全局2Hz/IGO20Hz、扫描源高度下限-50；雷达/scan/LIO约10Hz、
IMU约190Hz、odom10Hz，底盘接口正常启用。四路/BEV/BPU复用1234252/1234255/1234299，
前视BPU约9.79fps；两录制服务inactive，未发目标/初值/清扫start。桌面解锁、Qt标题无图。
导航/Qt/相机继续运行，证据validation/mapless_default_20261112/；未提交推送、原数据保留。
本条取代下方默认有图和导航关闭状态；旧桌面“一键启动完整导航”仍属旧工程，未改该入口。

2026-11-11 21:47用户要求关闭导航，已正常conbine_live stop，主Qt和导航/底盘接口退出，
autolabor-conbine-live inactive/MainPID0，session-20261111_212335-2板端guardian returncode0。
本轮未要求关闭相机，四路1234252/BEV1234255/前视BPU1234299继续active；两录制服务
保持inactive，已封存6.44GB混合A*+IGO实验包保留。Qt窗口已消失，未改配置/发目标/录包。
证据validation/hybrid_navigation_stop_20261111/shutdown.json；本条替代上方导航仍运行状态。

2026-11-11 21:38:59用户要求结束录制，已正常封存
rosbags/混合A星_IGO无图导航_20261111_213252 -> localization/20261111_213252。
ROS实录跨度361.439秒（21:32:57.930～21:38:59.369），总6,439,741,696字节约6.44GB，
7个ROS包+7个视觉包+6个Qt视频；全部bag索引/视频容器检查通过，无.active。
recording_state=stopped、experiment_result=not_evaluated；未替用户标成功，未全量解码视频。
两录制服务inactive/MainPID0，session-20261111_212335-2导航1336618及原相机/BEV/BPU
继续active，未发目标/速度/清扫或停止导航。finalization.json随包，另有
validation/hybrid_recording_20261111/finalization.log。本条取代下方持续录制状态。

2026-11-11 21:32:52用户要求现在录包，已启动完整录制
rosbags/混合A星_IGO无图导航_20261111_213252 -> rosbags/localization/20261111_213252。
ROS录制autolabor-conbine-localization-record PID1406872、视觉Qt录制PID1406918均active；
2秒检查ROS字节131951501→144037213，Qt119帧、BV02识别226帧、MV01四路240帧，错误均null。
桌面ScreenSaver=false；参数/当前Hybrid+IGO/高度修复配置及三库哈希已随包保存。
沿用session-20261111_212335-2、混合A*2Hz/IGO20Hz；未改导航、未发目标/速度/清扫start。
当前持续录制，等待用户要求结束，不重复开包或标成功；initial_recording_check.json随包。

2026-11-11 21:23用户报告局部无障碍，查明本次base在camera_init的Z约-1.83m，旧无图
ObstacleLayer扫描源min_obstacle_height=-1导致全删；采集时刻TF复算851点Z[-2.106,-1.580]，
原区间保留0点。原目标仍输出1.499m/s但轮速0，助手用现有pause暂停并确认cmd/odom均0。
新增robot_bringup/config/planar_scan_costmap.yaml并在navigation_j6m.launch原配置后加载，
全局/局部扫描源Z接受[-50,50]、层max50（stock动态配置上限），避免地图竖直偏移重复过滤；
物理base切片[.25,.8]即按安装高度离地[.5,1.05]保持，自车/距离/膨胀/速度保持。8组合实际
payload launch展开通过；同帧新界限保留851点，不是新的实车定位真值测试。
用户明确同意重启后，已启动session-20261111_212335-2，混合A*2Hz/IGO20Hz/无图/底盘启用；
新高度参数板端实读一致。近5m致命障碍格0→305，扫描3x3近似关联0/488→512/512；
重启也重置坐标原点，与同帧复算分开解释。原目标未续跑、采样目标空、cmd/odom均0。
Qt/导航及原四路1234252/BEV1234255/BPU1234299保持运行，两录制服务inactive；未发新目标。
首次截图黑屏，后实读ScreenSaver=false，新截图Qt健康/空闲但终端部分遮挡；栅格恢复据ROS。证据
validation/local_cloud_height_20261111/，说明docs/reports/LOCAL_SCAN_HEIGHT_20261111.md。
未提交推送；原模型/地图/录包及其他改动保留。本条取代上条旧会话和旧高度界限状态。

2026-11-11 21:10用户要求启动混合A*+IGO无图完整导航，已启动session-20261111_211005-2，
autolabor-conbine-live PID1233080，Qt最大化置前，正常底盘接口启用，不加载旧地图。
板端实读CoverageGlobalPlanner/ordinary_planner=hybrid_astar、IGO、全局2Hz/局部20Hz，
速度1.6/.8、全局/局部坐标camera_init；实际move_base加载三库SHA与此前验证一致。
雷达/scan/FAST-LIO约10Hz、IMU约190～200Hz、底盘odom约10Hz、TF及两级代价地图有新帧，
IGO initialized，急停四标志false；只读采样时无目标、cmd=0，但轮速非零，未宣称实车静止。
四路采集1234252、BEV1234255、前视FCOS-BPU1234299均active；四路live、前ZED深度NONE、
前视识别约9Hz，独立相机预览隐藏，Qt内显示BEV。两录制服务inactive/MainPID0。
启动切换脚本因旧unit已collect而stop返回5，改用相同配置conbine_live start --mapping
及bev_perception start完成；未修改脚本。桌面初期锁屏，后已正常解除，Qt截图确认显示。
本轮助手未发目标/初值/速度或清扫start，未录包；由用户在Qt操作。导航/Qt/相机保持运行，
本条替代之前全部关闭状态；证据validation/hybrid_mapless_live_20261111_2110/。
源码/模型/地图/已有录包保持，无提交推送。

2026-11-11 用户指定混合A*全局默认2Hz。已更新conbine_live、navigation_igo_hybrid、
navigation_teb_hybrid三个JSON、session缺省及两层launch条件默认；Navfn仍1Hz，IGO仍20Hz。
桌面5/6入口自动采用新值，README/报告/桌面说明同步。4个实际payload全部本地模拟远程打包，
有/无图8种launch展开确认全局与局部频率；证据validation/hybrid_global_2hz_20261111/。
本轮仅默认配置及传递检查，未新跑2Hz板端闭环；之前1/3Hz实测记录原样保留。
下一次正常启动生效，未启动实车/导航/Qt/相机或录制，未提交推送；本条替代下方默认1Hz状态。

2026-11-11 用户要求增加J6混合A*全局选项，已复用coverage的HybridAStar核心接入普通目标与
覆盖入口/跨区转场。新增global_planner=navfn|hybrid_astar；conbine_live默认hybrid，原4个
桌面入口仍Navfn，新增5/6混合A*+IGO有/无图。全局仍在J6 move_base CPU，配置1Hz、IGO20Hz。
按实际padded footprint整块多边形检查，车体1.74×.8m、余量后1.94×1m；IGO有效转弯半径
1.23/.75=1.64m，反向代价4、固定档位优先，保留既有碰撞/急停/容差与速度配置。
有效路径整段复核并缓存；IGO识别高位01的车身朝向路径，按换向段跟随，自动任务段末停稳
存在残差时允许双向修正，复用同路径不重置阶段。原Navfn及覆盖seq协议兼容。
J6隔离CPU基准10输入×5次，8可达/2预期拒绝均正确，独立几何复核通过；新搜索66～258ms，
这是用例耗时而非大地图上限。1Hz与3Hz真实ROS插件+独立延迟自行车模型各4目标均成功，
含12m前进、8m倒车、90deg和大角度调头。3Hz实读3.01～3.03Hz、IGO19.78～19.93Hz，
全局216调用中9新搜索/207复用，新搜索P95 165.50ms、复核9.30ms、局部18.02ms。
调头1Hz/3Hz分别47.65/33.10s仍有多次修正；无实车运动及传感器全负载验收，不推断频率收益。
8项原Hybrid回归、5组IGO回归、8种实际payload启动展开通过；早期失败试验保留。
库runtime/global_hybrid_devel/lib/libcoverage_global_planner.so SHA dcbdfb62385df9a12008574b832b0bdc40034991aadafa14aa8bf8bca73e9999，
同目录libcoverage_hybrid_astar.so SHA 7b2ebb8606e3164a718469d4fd997538129d6f5e64b88d1a82027da6a341445a；两库配套打包。
IGO库runtime/igo_devel/lib/libigo_local_planner.so SHA db2fe6efdeae5b968fadfc3e9ff5089251442d749325bd72e782b51c0e951b05，
均与J6验证副本一致，下次正常启动才应用。生产导航/Qt/相机/录包保持关闭，不启动实车要求继续。
证据validation/hybrid_global_20261111/，说明docs/reports/HYBRID_GLOBAL_20261111.md。
未提交推送，原地图/模型/录包及其他会话工作保持；本条替代下方之前库SHA和默认全局选择状态。

2026-11-11 用户授权比较增强IGO模型与BPU。已完成独立实验，未部署新预测模型、未启导航/
Qt/相机/底盘/录包，六本机服务inactive/MainPID0，板端独立推理已退出。冻结生产源码建立
物理基线、三成员8→32→32→2速度/轮角残差、仅速度消融；四次旧实车记录2732样本整段
留一验证，车速一步RMSE .035752→.023718m/s，但轮角.007884→.010003rad。最终只在
同向驱动且|请求v|≥.12、预测dt≤.2s应用补偿，停车/换向/长步长种子仍原物理模型。
48组独立plant闭环含3随机种子，60888细分位姿无碰撞/请求违规；追加2s停车后基线16/16、
完整补偿15/16、仅速度15/16。完整补偿一组最终位置差.504648m，速度消融一组50s未收敛；
原失败、初始长步长版本均保留，不扩大容差，不晋升生产。种子17名义90deg22.2→19.2s、
慢响应90deg31.5→22.0s，但其他种子/场景有退化；这些都是仿真，不是新实车效果。
HBDK4.11.11直接HBIR编译四档nash-m HBM，A16W8失败后改A16W16；112组数值检查通过，
残差率最大差.00052731m/s²/.00034322rad/s，模型一个BPU子图/官方CPU节点耗时0。
80k正式计时（每档/路径50预热+1000×5轮），768组独立预测C++BPU P50 .531921ms，
NumPy .645645、C++CPU .884293、PythonBPU .6491835；192组BPU仍慢，未测精确拐点。
3冻结输入×3次整轮BPU求解通过且首条指令同增强CPU，轨迹位置分量最大差.000187m；
但逐次接口每轮5908～12660次提交，整轮2.354～4.959s，而增强CPU17.9～29.5ms。
这不是完整时域融合HBM，不把独立批量吞吐宣称为整轮加速；当前继续CPU规划。
工具tools/igo_bpu/response_model/、证据validation/igo_response_bpu_20261111/、报告
docs/reports/IGO_RESPONSE_BPU_20261111.md；桌面IGO增强模型对照实验_20261111含BOM/CRLF
TXT、PNG、离线HTML轨迹对照，Firefox实际渲染已查。emulated_compile.py仅新增可选脚本与
--emulated-openmp；后者解决Box64原生libgomp回调槽耗尽，默认旧入口保持。
本轮未写生产core/header/YAML/导航库，前三项哈希和开工一致；收尾导航库哈希变为
902174f3162301ff4ee28687bb06183230a5d1c8065e8303801f2dddddc6ddca，mtime17:45，
与开工d56c不同，未覆盖/回滚该文件；本轮所有对照用冻结源码另编译，不依赖该库变化。
无提交推送，原数据/地图/模型/其他会话工作保留。

2026-11-11 用户要求提高IGO规划频率，随后明确“差不多就可以了”；本轮已完成并停止继续优化。
生产IGO改20Hz/3CPU线程，TEB仍10Hz；48样本/4轮/10结点/4s、1.6/.8/1.4高速值、
整车扫掠/制动尾段/执行器模型/终点容差保持。OpenMP仅并行候选评估与几何候选，RNG与
归并顺序保持；常用footprint栈分配，队列预留。IGO move_base设置OMP_WAIT_POLICY=PASSIVE。
板端6核，255组冻结输入原版P95 84.65ms→3线程25.08ms，指令/评分/整条轨迹完全一致；
20Hz冻结输入P95 24.86ms。隔离J6真实ROS插件3目标均成功，输出均约20Hz，888次诊断
P95 27.24ms/最大54.81ms，1次超50ms、最大输出间隔104.78ms；不是实车全负载实时保证。
5组CTest及25组独立动态闭环/31911位姿复核通过，原5组分别含128次并行一致性等子检查。
新库runtime/igo_devel/lib/libigo_local_planner.so SHA
d56c202ef8861624f2c674e7418b675fb842631c0843068a84ded09c934073c3；J6隔离环境加载通过，
依赖libgomp.so.1本机与板端已有。下次正常导航启动才应用；本轮未启动生产导航/Qt/相机，
未运动/录包/提交/推送，六本机服务inactive/MainPID0，板端隔离测试已结束无残留。
证据validation/igo_frequency_20261111/、说明docs/reports/IGO_FREQUENCY_20261111.md。
本条替代下方10Hz和旧IGO库SHA状态，不替代先前“当前不能启动实车”的要求。

2026-11-11 用户继续要求提高IGO高速/倒车效率、解除旧软件限速；沿用不能启动实车要求，全部离线。
生产igo.yaml更新前进1.6/倒车.8m/s、角速1.4、线/角加速度2/1、低速死区假设.12；
参考8m、局部窗口40x40m，IGO扫描截断20m、局部标记18m/清除20m。轴距/轮角/转角速率/
原容差/制动.18与1.2余量、碰撞/急停/超时保留，TEB默认.8/.3/.6及20m窗口不改。
启动脚本统一从IGO YAML读配置并传原网关角速1.4，网关可配置范围扩1.5；未加新中继或控制门。
新增scripts/conbine_live/motion_profile.py：下次IGO启动首次从原文件继承几何/清扫设置，
建立板端persistent/coverage_igo.yaml及本机runtime/conbine_live/qt-config-igo，初始化高速值，
以后保留操作者修改；TEB旧文件不改。本轮未SSH/未写真实板端文件，模板在下一次正常启动应用。
Qt角速输入上限1.5、已增量编译；QSettings实读新配置1.6/.8/1.4通过。原IGO核心未再改，
库SHA保持3f7b623675b4b16331ecd4bb226d29345053c038311242895386aad8dab9606c。
新配置21组独立动态闭环通过，含3停滞快照/名义/慢响应/死区/滚动长路线，另5旧配置对照；
20m前进27.6->18.2s，8m倒车26.8->12.6s，弯道24.2->16.4s，后4m前进转头17.9->13.6s。
模拟前进/倒车峰1.6/.8，大于等于26deg轮角时峰1.594m/s；均非实车，未确认真实高速侧滑/刹停。
26组保存请求独立重放一致，15338细分位姿无车廓碰撞/请求违规，追加2s停车仍在原容差内，
最大漂移.03539m。长路线本机核心P95约90.8/27.7/61.3ms，无完整链路/J6M新耗时数据。
真实打包函数本地mock远程生成两payload并展开有/无图4组合参数通过；7网关/2配置测试通过。
Qt旧静态契约50/52通过，2旧AI文案/旧车廓期望失败在撤回本次GUI两改动的内存副本上同样复现，
未改无关测试。实车/导航/Qt/相机/录制全未启动，终检本机6服务inactive/MainPID0。
报告docs/reports/IGO_HIGH_SPEED_20261111.md，证据validation/igo_highspeed_20261111/含前后参数、
逐步状态、独立复核和图。原包/地图/模型/旧修改均保留，未提交推送。本条替代下方当前低速配置。

2026-11-11 用户要求追查 NumPy 调用顺序差异并更新博客。已完成独立 J6 板端数值对照，
导航/相机/底盘/录制保持关闭，未更改下面IGO生产配置。10前置步骤×两亲和性×5轮，
400000次NumPy；另30000个线程PMU窗口、40000个代码/数据准备对照窗口。固定CPU2后
BPU后首轮46.874us，连续19.425us；关闭循环GC46.750us，连续四次恢复到19.250us。
PMU指令数仅+1%、周期2.03倍、L1I未命中1.72倍、分支预测失败5.96倍；零上下文切换
子集仍慢。预读输入无明显改善，同代码在独立数组先算一次可改善下一次但总成本更高；
紧凑C++数学循环内部4.949→5.025us。主因证据指向主机侧推理路径扰动Python/NumPy的
指令缓存/分支热态，未将周期精确归给单一硬件或驱动。初始三次测试调用顺序错误保留日志，
修正后正式系列均完成，先导/失败未混入统计。原30k基线与模型未改，规模拐点仍未测。
Word/PDF更新12页9图，桌面J6_BPU博客实验_20261111；原9页与ZIP有runtime备份。
证据validation/igo_order_cause_20261111/，汇总脚本order_summary.py及公开数据复算一致。
原文件/地图/录包/其他修改保留，未提交推送；此次研究未启动真实导航或实车测试。

2026-11-11 用户再次明确只优化IGO，当前不能启动实车。本轮完成生产IGO修改及本机构建，
config/conbine_live.json默认恢复igo；本条取代下方早期默认TEB/候选未合入的状态。
新增真实单调时间请求/在途队列、发令时间重评、速度/转角一阶响应、有效偏航和低速死区假设；
生产参数command_delay=.15、speed_tau=.5、steering_tau=.2、yaw_response=.75、deadband=.08。
前进Dubins/短倒车Reeds–Shepp参考加入IGO，保持原固定档位/显式终点朝向，短倒车正常可用；
修复距离限速低于死区导致短调姿停滞，使用原目标容差内停车位置，未扩大.5m/.3rad容差。
轮角、半径1.23、原完整外廓、制动.18/总余量1.2与共享.8/.3/.6速度参数保持；无新控制门。
满舵约.74m/s受既有角速.6及下游同样约束，不能宣称1.7m/s满舵或高速实车超调已解决。
本机最终CTest4组全部通过；独立模型9名义+10慢响应/死区+3默认.8停滞快照+3真实发令时间
闭环全部到达。原90deg停滞快照名义21.1s、后4m转头17.5s且全前进；均为模拟非实车。
19组轨迹独立复核8876细分位姿无碰撞/请求违规，追加2s停车最大位移.03585m仍在原容差内。
慢响应第二段仍42.3s/5次换向；部分大角度求解本机P95约118–120ms，无本轮板端性能数据。
最后等价几何预算预判5场景逐字节一致，减少单项计算耗时；无放宽碰撞/目标判定。
runtime/igo_devel/lib/libigo_local_planner.so最终SHA
3f7b623675b4b16331ecd4bb226d29345053c038311242895386aad8dab9606c；加载/生成cfg/有无图
XML展开确认IGO+/odom，正常下次启动会复制此库和参数；本轮未在真实会话中加载。
全程未启ROS master、实车、导航、Qt、相机、录制或SSH板端测试；末检六个本机服务均inactive/MainPID0。
BEV到旧深度视觉伺服的直接交接本次未改，仍是地图接近/重观测/清扫段，不称已完成视觉伺服接入。
报告docs/reports/IGO_ACTUATOR_UPDATE_20261111.md；证据validation/igo_vehicle_model_20261111/igo_revision/，
原实车交互回放保留在同父目录replay/index.html。旧候选/失败证据、原包/地图/模型均保留，未提交推送。

2026-11-11 用户要求为后续博客先复现48候选BPU代价计算，确认公开称“J6系列板卡，nash-m编译目标”；
设备树/UCP实读J6E MatrixB。仅独立数值实验，导航/Qt/相机/底盘保持关闭，默认TEB不变。
原HBM与原常驻执行器哈希一致；50预热×1000有效×5轮，主计时共30000次无失败/超时。
原顺序BPU后NumPy：P50 .468834/.055774ms；连续NumPy .018650、Python-BPU .462009、
C++-BPU .344723、C++CPU .004925ms；调用顺序影响CPU基线，不能当优化收益。
57组数值全通过，严格argmin56/57；唯一近并列差异的BPU选择与float64最小值一致。
HBDK4.11.11私有QEMU重编译成功70.123s，新产物未替换主计时模型；官方核心均值.222615ms。
只测固定[1,48,21,5]加权平方归约，未测规模拐点/整轮规划/实车，未改IGO生产实现。
9页Word/PDF及脱敏原始数据附件位于桌面J6_BPU博客实验_20261111；报告
docs/reports/IGO_COST_REPRODUCTION_20261111.md，证据validation/igo_cost_reproduction_20261111/。
未提交推送，所有旧数据/模型/其他修改保留；板端临时实验已退出，服务仍inactive/MainPID0。

2026-11-11 用户要求仅回放实车数据优化IGO，明确现在不能启动实车；本轮全程离线，未启ROS master、
Qt、导航、相机、底盘或板端测试。完成4次原始试验交互回放、实车指令/轮角/轮速/LIO/IMU辨识；
起步响应约.20–.25s、有效偏航增益约.70–.74，不能将源时钟约.8s偏移当机械延迟。
满轮角28deg配原角速.6约限.733m/s，无1.7m/s完整制动真值；未更改真实几何/速度/容差。
新延迟响应+完整前进/短倒车参考仅在validation/igo_vehicle_model_20261111/combined_candidate，
独立动态模型名义6/6、慢响应4/4到达，但原自动后2m保持yaw场景40s失败，135/180路线过长，
合成.08低速死区的90deg场景仍失败；不晋升生产。固定倒车2m测试最初中间bodyyaw输入错误，
已保留错误证据并排除；正确输入重跑6.8s到达。明确区分记录回放与模拟，不称实车已改善。
按用户允许回退，config/conbine_live.json默认恢复teb，实际有/无图参数展开与dry-run通过；
前进.8/倒车.3保持。显式navigation_igo.json仍加载11月10日原生产库SHA11b90c45...e64a3b03，
源码/库本轮未改。没有新增控制门或成功门，TEB也未做新实车性能验证。
BEV清扫当前是地图接近/重观测/刷轨段，旧深度伺服尚未与前视FCOS depth NONE直接接通。
报告docs/reports/IGO_VEHICLE_RESPONSE_20261111.md，原始交互回放与所有候选/失败结果随validation保存。
生产服务仍inactive/MainPID0；地图/原始录包/模型/其他修改保留，未提交推送。此条替代默认IGO描述，
不改变上一轮全部关闭状态；后续如用户要求启动，当前普通完整导航默认TEB。

2026-11-10 23:03 用户要求关闭完整导航和相机。已顺序正常停止conbine_live、bev_perception、
camera_bev及four_camera_view，四脚本退出0，session-20261110_224427-2板端guardian退出0。
主Qt、TEB无图导航、底盘接口、前视FCOS BPU、四路BEV、ZED与板端ISX采集均已退出；
相关systemd服务及旧sender/link/receiver为inactive/MainPID0，两录制服务继续inactive。
本机/板端相关端口无监听，ZED与ISX独占锁实际可取得后释放；仅保留原时钟服务。
软件已停止采集，不等于相机断电。已保存的两组IGO实验录包、地图、模型、源码修改全部保留，
未提交推送。证据validation/full_shutdown_20261110_2248/（实际终检时间23:03）。
当前完整导航、Qt和所有相机均关闭，本条取代下方TEB保持运行的状态。

2026-11-10 22:44 用户最终明确切回“之前的TEB无图导航”；已正常保存停止本次录制，随后
navigation_mode.sh teb mapless 启动 session-20261110_224427-2/live3559317。真实参数为
teb_local_planner/TebLocalPlannerROS + navfn/NavfnROS，motion/chassis=true，旧地图不加载，
scan/FAST-LIO约10Hz、IMU约200Hz、轮速/TF/局部代价地图实时；Qt标题实证TEB局部规划/无图定位。
TEB沿用原参数前进.8、倒车.3、半径1.35、容差.5m/.3rad；不是IGO实验动态1.7上限。
四路2969558/BEV2969560/前视FCOS-BPU2969598连续运行，用户当前已自行通过Qt发目标；助手
本轮切回后未发目标或清扫start。两录制服务inactive/MainPID0，未开新录制；Qt/导航/相机保持运行。
本条替代下方IGO运行/正在录制状态。证据validation/teb_mapless_20261110_2244/。

此前IGO修复保留在源码及runtime/igo_devel（当前TEB不加载）：指令history与实测物理预测分开、
末段8s前后混档种子/模pi切线评分、approach按真实yaw容差、防过期history、半径1.23m
（底盘实读最大转角28deg，几何半径1.22247）。原8场景、两个真实末状态闭环和启动迟滞回归、
J6M隔离3个ROS目标通过，库SHA11b90c45d23d70b94ddfe4e7861c7da8d65a97ebc78314de4213f649e64a3b03。
实车7m目标解除遥控急停后SUCCEEDED，约16.24s，终点差.424m/.136rad、轮速峰1.299m/s、
轮角峰27.59deg、IGO回调P95 61.86ms。用户随后要求稍放宽容差至.65/.45并测90deg朝向：
5m+90deg实车75s未收敛、精确取消状态2；不能称大角度已修好。新快照离线同样发现朝向局部
收敛问题；路径pose.seq恒0，18次微小负轮速可触发history reset，但无reset仿真也失败，
不能将reset当唯一根因。诊断validation/igo_repair_20261110/yaw90_stall/。用户之后要求容差
恢复.5/.3，动态与IGO YAML均已恢复。所提“回行路线”未发；用户转为手动测试，助手已停止
自动目标。22:32车辆实际外部控制倒回7.28m，轮式里程与TF连续，非FAST-LIO跳变。
雷达重影检查：Qt scan/body cloud/aligned scan decay均改0只显示最新帧；避障仍按原标记/射线
清除，没有删除历史障碍。实测TF/点云时刻对应、清除工作；原始避障scan逐点运动补偿仍待验证。

两组录制均完整封包、索引/视频可读、无.active，原始资料保留：
IGO无图远路线_1.7ms_20261110 -> localization/20261110_212609，54.03GB、52分12.5秒，
106bag/52视频，baseline_two_timeouts；IGO修复验证_倒车调姿_20261110 -> localization/20261110_222339，
20.42GB、19分37.4秒，40bag/20视频，mixed_results_not_user_evaluated，保留手动阶段标记。
Qt锁屏与解锁时段如实留在metadata，无隐去黑屏。无提交推送，原地图/模型/无关工作保留。

2026-11-10 21:24后用户要求无图IGO完整导航，随后明确授权助手录制并选择远路线目标启动车辆，
前进上限1.7m/s、障碍内目标跳过。已正常启动session-20261110_212354-2、最新Qt/完整底盘链路、
J6M FAST-LIO/MID360/IMU、四路BEV及仅前视六类FCOS BPU。初始navigation_mode.sh因旧瞬态unit
已被collect而stop返回5，改用同配置conbine_live.sh start --mapping --config config/navigation_igo.json
及bev_perception.sh start成功，无需改脚本。真实IGO初始化/odom/TF/scan正常；未用独立开源包
替换生产库。通过动态接口只改IGO max_vel_x .8->1.7，倒车.3、角速.6、acc2/.5、制动.18、延迟1.2、
轮角速率.6保持；watchdog原上限1.7未改，默认源码启动速度仍.8。
21:26:09开始完整录制rosbags/IGO无图远路线_1.7ms_20261110 -> localization/20261110_212609，
全ROS、Qt录像、四路/MV01及BV02均写入。Qt初期因桌面锁屏黑画面；用户解锁后21:38:13截图和
录像抽帧实证恢复，21:39:38再次锁屏，时间及证据写入包metadata，ROS/视觉始终正常。
已有限执行两目标：第一段相对前5左8.6，目标距离9.95m，实际TF轨迹12.555m/轮速峰1.2803m/s，
90s未收敛，精确取消终态PREEMPTED；终点位置差.8728m、朝向差1.0191rad。第二段先检查当前
前方9.5m目标，局部图/scan证实在障碍内（27致命格），已跳过，未发目标；改前8右3约8.544m，
实际TF轨迹11.227m/轮速峰1.3360m/s，90s同样取消，位置差1.5037m、朝向差-.00982rad。
两段均不计成功，没有独立定位真值。第一段末30s命令约.08m/s但轮速常0、TF仅移约1cm；
不是goal_braking锁死，原因尚待后续分析，未在实车测试中修改优化算法或绕过约束。
最终probe实读cmd/odom均0、无活动目标；两个有限测试进程均已退出，不继续自动下发。
Qt/无图导航/相机和完整录制仍运行，录制等待用户结束；当前速度上限仍1.7。本轮授权只对应
本轮测试，未开始垃圾清扫/覆盖任务。证据validation/igo_longroute_20261110/及包内igo_tests/。
原地图/模型/既有录包保留，未提交推送。本条取代下方全部关闭及雷达无数据状态。

2026-11-10 用户要求关闭完整导航并包括相机。已依次正常停止conbine_live、bev_perception、
camera_bev及four_camera_view，四脚本退出0；session-20261110_114055-2板端guardian退出0。
导航/Qt/底盘接口、BPU识别、BEV、前ZED及J6M三路ISX采集均停止，相关服务inactive/MainPID0；
旧sender/link仍inactive，两录制服务inactive。ZED与板端ISX相机锁均实际可获取并释放，
本机11583/11587/18882～18885、板端11583/11587/17441/17442/18882无监听，相关进程无残留。
软件停止采集不等于相机断电。帧率优化代码、原地图/模型/录包保留，未提交推送。
证据validation/full_shutdown_20261110/verified_shutdown.json。本条取代下方导航和相机运行状态。

2026-11-10 用户要求提高视觉帧率。已完成并部署：本机采集/BEV/检测上限10Hz、Qt轮询100ms；
J6M相机服务去掉0.18秒发布节流改为10Hz；四路采集18885/gdc/{0,1,2}缓存精确NV12，BEV复用，
不再两次跨机读取ISX。四线程JPEG编解码字节一致，最新完整帧单槽预取与BPU推理重叠；
single_source拼接使用归属掩码复制像素，投影/四层/有效区与原实现一致。未改模型/阈值/标定/
分辨率/JPEG质量/过滤隐藏行为，仍仅front六类FCOS BPU、四路地面过滤、ZED depth NONE。
新独立本机runtime/surround_performance_20261110及板端/userdata/conbine_camera/同名目录，
复制原manifest集合仅更新server.py和哈希，旧目录/库/标定保留；bev_perception.sh指向新资源。
Qt构建已更新，conbine_live_session有/无图均优先当前auto_pose_devel，避免无图选旧Qt。
实际12秒前测4.971fps，25秒末测9.707fps，243组结果/242不同前视帧，零接口错误；
BPU中位27.13→27.38ms，BEV处理37.29→27.29ms。观测估算至结果组装444→468ms，
未称端到端延迟改善，结果时间戳在Qt预览编码前，曝光同步未验证。42项实际Python环境检查和
11项Qt报文检查通过；用户目录OpenCV5的一项旧参考测试差异已在修改前复现，实际BEV OpenCV4.2全通过。
当前session-20261110_114055-2，live2431176、Qt2432354，四路2466377/BEV2466379/检测2482495，
均active；Qt已切视觉页并截图显示9.7fps。仍无图IGO、底盘正常接口保留，MID360按用户状态未上电；
两录制服务inactive/MainPID0，未发目标/速度/清扫/录包；未提交推送。证据validation/vision_performance_20261110/，
说明docs/reports/VISION_PERFORMANCE_20261110.md。本条取代下方5fps和旧PID运行描述。

2026-11-10 用户要求隐藏画面过滤叠加，并给暂不识别的左/右/后也保留地面过滤。
已删除ground_filter预览灰显/轮廓/文字代码，生产DetectionMasks.annotate使用
show_exclusions=false，后视红色车体遮罩也不绘制；内部遮罩排除仍保持。
GroundDetectionFilter.prepare独立于检测选择按四路各自K/T生成地面有效区域，和
既有四路BEV地面逆投影范围一致；后续选择侧后视识别时同样执行接点/尺寸筛选。
当前仍仅front送BPU，未新增侧后视推理或改变阈值。四路真实标定的地面点保留/高处点
拒绝验证通过，7项相关检查全通过；无框时四路预览与输入像素逐项相同。
只正常重启识别服务为2378843，实读四路区域元数据齐全、preview_overlay=false，
3个不同帧持续约5fps，实际前/后预览确认无遮罩；相机/BEV/导航PID均保持。
证据validation/ground_filter_hidden_20261110/；README/FCOS_SELFTEST同步更新。
本条替代下方灰显仍显示状态。未开始清扫/运动/录包，未提交推送。

2026-11-10 用户要求优化相机误报、阈值与地面识别画面。已保存修改前12组实际BV02帧，
确认墙脚/门上物体误判leaf、黄黑胶带误判cigarette，高处框虽定位拒绝仍原图显示。
新增surround/ground_filter.py与config/bev_ground_filter.json，按每帧K/T和既有观测范围
过滤不可投地接点、扁平物区域占比、接点宽度/表观高度，烟头平面投影对角线限.22m；
站立瓶子可跨地平线，原后视车体遮罩保留。原图框/BEV/清扫统一接受集合，额外定位拒绝
不再显示；预览灰显区域外像素，输入全幅/尺寸/内参不变，ZED深度NONE。
阈值烟头.567741→.62、leaf .318→.40；其余类别/Soft-NMS/HBM不变。离线.70烟头候选
会大幅漏检，未部署；最终缓存同类TP烟头247→233/250、叶199→188/247、叶FP22→12，
只是部分标注的阈值代价复算，不能当跨类别精度或新地面流程验收；旧白纸混淆/漏检未修复。
7新几何+12定位+3预览检查通过；正常只重启bev-yolo为2268311，现场30不同帧均0目标，
23候选被地面规则排除，平均5.00fps，显示框与地面members逐帧一致。现场仍有白纸，
不能把0误报说成0漏检。非地面筛选为平地标定/尺寸启发式，不是深度测量或地面语义分割。
导航2096441/session-20261110_102903-2、四路2106348、BEV2106355连续；Qt已有灰显区域。
MID360仍未上电；两录制服务inactive，无目标/清扫/运动/录包。证据及原配置
validation/ground_detection_20261110/，README/FCOS_SELFTEST已更新，未提交推送。

2026-11-10 用户要求准备原TEB/最新IGO和有图/无图两种定位，共四组合。新增
config/navigation_teb.json、navigation_igo.json及scripts/navigation_mode.sh：
teb|igo mapped|mapless，--dry-run仅显示命令；实际执行沿用正常stop/start主Qt导航，
底盘接口正常启用、后台相机启动，无目标/清扫/录包动作。桌面“导航切换”已生成四个
可信可执行.desktop及使用说明.txt。有图沿用8月29日室内地图，Qt按钮触发自动匹配；
无图沿用FAST-LIO本次camera_init与滚动地图。未改变默认conbine_live.json或全局规划。
Qt下次启动标题显示TEB/IGO和有图/无图，录屏窗口匹配同步兼容旧、新六种标题。
原TEB库4d618fe0...54a73和修复IGO库bf0b1f6c...05b9均在实际J6M环境ctypes加载通过；
四份真实launch展开、地图SHA、插件选择/坐标系/速度反馈及录屏标题检查通过。
同一定位模式下全局规划/车体参数不变，Qt通用调参继续共用，不将切换说成调参回滚。
当前未切换或重启真实会话，session-20261110_102903-2及相机PID保持；两录制服务inactive。
用户确认MID360未上电属正常等待，不开展实车运动测试。证据
validation/navigation_modes_20261110/，README新增四入口说明；未提交推送。

2026-11-10 用户要求打开相机，并说明MID360尚未上电。已用bev_perception.sh start正常
启动四路采集2106348、BEV2106355、识别2106377；前ZED及左/右/后ISX均live，3秒帧号
增量15/90/90/96，ZED深度NONE，独立预览隐藏。当前沿用配置fcos_selftest_bpu，
J6M BPU六类模型仅前视执行识别（detection_cameras=[front]），四路均参与BEV，识别约
4.78fps；未擅自改变模型或识别相机范围。Qt视觉页已显示实图和识别结果。
原无图IGO导航session-20261110_102903-2保持，MID360未上电导致无定位输入属用户确认，
没有继续排查雷达硬件。未发导航目标或开始录包，两录制服务inactive；未提交推送。
证据validation/camera_restart_20261110/。本条替代下方相机保持关闭的运行状态。

2026-11-10 用户要求重启完整导航。旧会话正常退出（guardian returncode=0），已用
conbine_live.sh start --mapping --config config/conbine_live.json启动新会话
session-20261110_102903-2，Qt最大化打开，无图模式、正常底盘接口启用。
修复IGO库已复制到本次板端overlay，SHA bf0b1f6c5082e96fd4856b4aa55994c29015da85b116fea4680f6113bae905b9；
规划器选择IGO、减速.18/延迟1.2参数已到ROS。当前MID360无数据，192.168.1.112 ping失败、
ARP FAILED且4秒抓包无回应；底盘CAN查询无回复，设备参数仍inf，未收到odom。
FAST-LIO/scan无消息，camera_init TF未建立，move_base等待代价地图初始化，IGO插件尚未
进入实际求解，不能称导航就绪。未以伪造TF/参数绕过；服务保持运行等待设备。
原pause状态随正常重启复位false、无保留目标，cmd为0；未发送目标/初始位姿/清扫start。
相机与视觉推理按上一轮要求保持关闭，两个录制服务inactive。证据
validation/igo_live_restart_20261110/含会话、ROS实读、日志及桌面截图；未提交推送。
本条替代下方旧会话仍运行、修复版尚未部署的状态。

2026-11-10 用户要求关闭相机并使用昨晚测试数据修复IGO：四路采集、BEV、视觉推理、
旧sender/link均正常停止，相关服务inactive/MainPID0；本机ZED与板端ISX锁实测可取得，
板端无相机/FCOS worker残留，18882～18885及17441/17442无监听。时钟服务保留。
真实完整导航/Qt维持session-20261109_232235-2，read-only实读paused=true、cmd为0；本轮
没有发布真实目标、速度、初始位姿或恢复运动，也没有新录包。
已用冻结旧源码重现.18/1.2配置下绕障回归失败。新增50%/25%速度的连贯参考和左右绕行
种子，另加保持轮角/左右曲线制动候选；同一优化器评估，全部沿用完整外廓/碰撞/半径/
转角速率与制动段检查。未改全局规划、速度上限、车体几何或新增控制门。
仅保持轮角停车候选不能修复该用例，合并低速绕行种子后通过；core/cfg默认减速参数同步
生产.18/1.2，起步acc2保持。本机8场景×随机种子17/31/101全通过；冻结旧版同场景仍失败。
新增tools/igo_replay/{extract.py,bridge.cpp,check.py}只读离线工具，实际提取232302包200组
输入/193张局部代价地图，前后均200有效，新版运动约束检查0失败；膨胀代价为百分比近似，
硬障碍/未知精确保留，快照不是反事实闭环实车验收。原始包未改。
J6M独立网络/PID空间igo-sim-20261110_091109加载新库，8运动学场景及3个真实ROS插件
模拟目标全通过；绕障P95 83.45ms/最大96.95ms，259次ROS求解P95 30.58ms/最大35.31ms。
这些是板端CPU仿真，无实车运动。validate_igo_j6m.py新增可选输出目录/板端临时根目录，
未覆盖既有验证证据，未改固定release/current。隔离测试已结束，无后台测试任务。
新库runtime/igo_devel/lib/libigo_local_planner.so SHA
bf0b1f6c5082e96fd4856b4aa55994c29015da85b116fea4680f6113bae905b9，供下次正常重启导航加载；
当前暂停的真实move_base仍旧库，不能说今天已实车生效/复测。昨晚终点改善结果独立保留，
实车更广范围仍待复测。本轮修复绕障回归的离线结果替代上一条未通过状态，但不自动恢复运动。
证据validation/igo_offline_20261110/含源码快照、提取工具输出、前后回归、三随机种子、
J6M结果、comparison.png和summary.json；docs/IGO_LOCAL_PLANNER.md含说明与复现命令。
未提交推送，其他FCOS/GUI改动保持，所有原始地图/录包保留。

2026-11-09 用户要求优化终点超调，随后明确“现在就结束”，已立即结束实车测试并封包。
调用原navigation_pause/set_paused(true)成功，最终cmd_vel实读0；Qt/完整无图导航和相机保留，
导航处于暂停，无后台测试循环，不再自行测试/发目标。本条替代下方允许继续自主测试的工作状态。
当前session-20261109_232235-2，IGO新库93fd9c83cc93a8b1dc2701d7dad8dd76c984ce0362efde3b5af047b606adc7bc。
新增物理减速预测、目标距离提前减速、速度指令与预测速度分开、终点停车过程完成后再决定修正；
起步acc2/前进.8/倒车.3及原容差.5m/.3rad、外廓/碰撞检查保持。最终热参数decel_lim_x=.18、
stopping_delay=1.2，项目igo.yaml和本次板端overlay已保存；通用cfg/core默认仍.35/.4。
最终参数直行2.5m约10.22s、无倒车指令，TF沿目标方向最大超越约.269m（无外部真值）；
倒车1.5m及缓转实测返回SUCCEEDED。不能称整体验收：最终.18/1.2的六场景回归在绕障报
“closed-loop solver has no feasible trajectory”，此前.35/.4八项全部通过；用户即时结束后未继续。
新终点模型/参数仍为待完善候选，当前暂停，不要隐藏该回归失败或自动恢复运动。
首次候选直行仍超调约1.17m，改.18/.7后直行9.73s/缓转12.93s且无倒车修正；最终1.2再降超越。
一次测试目标因双机时钟差触发future ROS timestamp未执行，脚本改用板端status时间，原接口规则不变。
录包：IGO终点优化_调整前_20261109->231005（201.606s/约2.378GB，实录cmd全零，不能当运动基线）；
调整后->231933（目标被时间校验拒绝，不是实车结果）；实测2->232302已按用户要求正常停止，
ROS/视觉Qt两服务inactive，无.active，附件和user_end_check.json随包，所有原始数据保留。
证据validation/igo_terminal_20261109/，包括实车各轮、失败回归、用户结束状态；未提交推送，其他改动保持。

2026-11-09 23:03无图IGO低速问题修复及用户监督实车测试：
用户结束IGO无图测试_20261109_2242并报告极慢抽搐；已正常封存325.917s、6ROS/6视觉/6Qt，
约3.956GB，bag索引和mkv容器检查通过、无.active，反馈保留且未记全功能成功。
查明navigation_j6m.launch的odom remap在无图时把IGO绝对/odom改成FAST-LIO /Odometry；
3277条该话题twist全零，实际move_base订阅/Odometry，每轮从静止限制到.2m/s。
现IGO有图/无图均明确remap至底盘/odom，TEB原行为不变；四组合真实launch展开验证通过，
check_launch.py加入回归。参数仍前进.8/倒车.3m/s、线加速度2、轮角速率.6，未虚称加到3。
原活动目标通过已有pause暂停后正常完整重启为session-20261109_225516-2/live1220331；
实读move_base已订阅/odom。无图模式/原地图/相机后台保持，未改固定release/current。
用户进一步明确“自己采集数据自己测试，我在旁边监督”，本轮允许助手发送实车测试目标；
按当前代价图检查空旷测试区域，走现有AI action_request/精确目标ID/心跳接口，未直接发速度。
首次实验脚本心跳误填非零时间戳被原租约约1s取消，修正脚本为零时间戳后继续，未改接口规则。
正式直行2.5m、倒车1.5m、前3m左.8m缓转.5rad三项均SUCCEEDED，耗时19.33/9.23/24.33s；
停稳TF距目标.256/.378/.186m，原容差.5m/.3rad，无外部真值。前进指令可达.8m/s、轮速峰值
.909m/s；CPU求解P95约26.04/21.64/31.61ms。直行/缓转终点倒车修正及执行速度超调仍存在，
只证明低速反馈根因已修复，不称所有振荡或停车响应已解决。
新录制IGO反馈修复实测_20261109 -> localization/20261109_225603已正常封存399.506s，
7ROS/7视觉/7Qt，约4.969GB（附件复制前），索引/视频容器检查通过、无.active；两服务inactive。
结果记three_navigation_goals_succeeded_with_terminal_corrections，原始包及首次取消证据保留。
最终状态只有测试目标SUCCEEDED、cmd_vel为0，导航/Qt/相机继续运行，没有后台测试循环。
证据validation/igo_response_20261109/与包内assets；docs/IGO_LOCAL_PLANNER.md更新。
未提交推送，其他会话FCOS/GUI改动保留。本条替代下方持续录制状态。

2026-11-09 22:45用户说明已不在旧地图场地，要求无图定位并继续录制测试：
已正常封存IGO实车测试2_20261109_2235，ROS跨度402.618s、7个ROS包/7视觉包/7Qt段，
约6.258GB，索引与视频容器检查通过、无.active；结果not_evaluated，分析按用户要求延后。
旧静态会话正常停止，使用--mapping启动session-20261109_224239-2/live1153764。
实读无map_server/旧PCD定位器，Qt static_map_mode=false，导航与滚动代价图坐标camera_init；
全局40x40m/局部20x20m，scan/Odometry/odom有新帧，TF可取得；IGO新库、acc_lim_x=2、
max_steering_rate=.6保持。相机后台复用，无初始位姿/目标/非零速度/清扫start命令。
22:44:55新建rosbags/IGO无图测试_20261109_2242 -> localization/20261109_224455，
ROS及视觉Qt两服务active，2秒实读字节/Qt/四路/识别帧递增且错误空；后续用户再次要求
开始录制时复用这一正在写入的包，不重复开包。当前持续录制，等待用户结束。
原地图/两个已封存IGO包保留，本次只切现有模式与录制，没有继续算法调整；未提交推送。
证据随包mapless_initial_check.json、recording_initial_check.json及上一包finalization_check.json。
本条替代下方有图会话与上一包持续录制状态。

2026-11-09 22:35用户要求先录制、后续分析：22:35:44启动
rosbags/IGO实车测试2_20261109_2235 -> localization/20261109_223544，ROS1112345及视觉Qt1112375
均active，2秒实读ROS字节/Qt帧/四路与识别帧递增、错误空。沿用session-20261109_222946-2，
IGO新库、加速度2、转角速率.6及原8月静态图不改；当前配置/部署标识随包保存。
未发目标/初值/速度或清扫start，车辆由用户操作；本次只录制，分析按用户要求留待后续。
当前持续录制，等待用户结束；上一包已封存且用户问题反馈保留。本条取代下方无录制状态。

2026-11-09 22:30 IGO实车问题处理：用户报告起步慢、左右摆头，明确要求增大加速度。
IGO实车测试_20261109_2208已按用户要求正常封包，ROS 98.858s/2包、视觉1包和Qt1段约58s，
约1.546GB，索引/视频容器可读，无.active；未自行标成功，用户问题原话随recording.json保存。
当前实际旧8月地图，不是车库图。暂停原普通目标使用现有/navigation_pause/set_paused(true)，
回执成功且cmd实读0；没有发新目标/速度。通过原coverage/set_planning_defaults把线加速度
1->2m/s²并同步板端persistent及Qt保存值；实际前进上限仍.8m/s，1.7仅watchdog上限。
底盘回读轴距.65m/最大转角28度/速度上限1.63284m/s；原1.35m转弯半径保留。
录包中前约8s主要指令.1m/s而轮速近零；转角指令变化率P95 1.33rad/s、最大2.72rad/s。
各级cmd对齐后相同，早先非同时读取.04/.1差异不算下游改写证据。
IGO新增实际/m2_driver/wheel_angle反馈，预测转角变化率.6rad/s及变化代价.5；零速保持轮角，
联合原线/角加速度、半径和过零换向约束，不新增控制门或中继。主机/J6M六场景及新增转角
交替约束通过，J6M绕障P95 57.65ms/最大68.23ms，仅运动学仿真；实车改善待下一轮。
新库SHA d94b555e690f7766a4407045d2eab269835c2e9ff231ec74f218bb4f0139fd84。
因move_base为required节点，正常完整导航重启为session-20261109_222946-2/live1082801，
新库实际板端SHA一致，地图/全局规划/标定保留，Qt新载入加速度2。最终实读LOCALIZED
(overlap .9873/rmse .1699)，助手未发布初值或自动匹配请求；无保留旧目标、cmd为0、无录制。
新IGO已初始化，/move_base实际订阅wheel_angle，acc_lim_x=2、max_steering_rate=.6；
不要把加载完成当实车摆头改善验收。相机复用原后台。证据validation/igo_vehicle_issue_20261109/，
文档IGO_LOCAL_PLANNER更新。
未提交推送，其他会话的FCOS/GUI改动保留；本条替代下方录制进行与旧导航会话状态。

2026-11-09 22:09录制更新（用户要求快速录包测试IGO）：
22:08:13已启动rosbags/IGO实车测试_20261109_2208 -> localization/20261109_220813，
ROS录制持续不中断。Qt新窗口标题有IGO后缀导致首轮视觉录制找不到窗口；已仅修复
record_cleaning_visuals.py标题匹配，兼容旧标题和IGO标题，实读窗口与语法检查通过。
22:09:01视觉/Qt开始，两个录制服务active，ROS字节及Qt/四路/BEV识别帧实读递增且错误空。
当前session-20261109_210011-2、8月29日室内静态图保持，实读局部插件IGO；未切车库图、
重启导航/相机或发布目标、初值、速度、清扫start。车辆由用户操作，录制等待用户结束。
包内保留初次失败及重试检查、脚本原版、当前模型/IGO配置；结果in_progress/user_manual_only。
本条取代上方无录制状态，未提交推送，其他会话源码与原始数据保持。

2026-11-09 用户同意补采后，21:30:04～21:32:04已采集240张前视图，120.13秒、JPEG约62.52MB，
零错误，全部SHA/解码通过；实际2个稳定摆放组（代表51/199），原图保留且尚未标注、未随机
拆分近重复帧。用户随后质疑原标注，已暂停进入微调并完成审计：原始五包662图2169框、
导入1509训练框转换一致；纸108图124框及108张训练缓存逐项一致。目视122纸框可确认、
2边缘碎片uncertain，无系统错类；公开纸116框抽查12不确定，非paper264框抽查未找到明确
白纸错标实例。全训练2045图3965框无像素重复/异类高重叠GT/监督mask冲突。重要验收缺项：
当前生产协议原纸test44GT虽42有paper框，但跨6类同GT最高分paper13/stone29/bottle2，
val12为paper2/stone9/bottle1。独立复算/坐标核验通过；这是已知纸目标上的最高分诊断，
不是6类AP，也不能把单类paper AP99.68当现场类别正确率。已向用户明确指出此前验收遗漏。
报告docs/reports/FCOS_PAPER_CONFUSION_AUDIT_20261109.md；所有原图/标注和生产模型阈值
保持，无新训练/编译/运动或录包，Qt导航相机仍运行；未提交推送。本条替代下方等待补采状态。

2026-11-09 用户报告近纸巾成stone、远纸巾成leaf。已保存10帧前视/结果、输入像素SHA完全
匹配；近处10/10为stone(.601～.663)，远处10/10为leaf(.358～.380)。独立同HBM诊断
复现3帧完整生产JPEG94后处理框，数值差0；原paper候选存在但低于.608阈值。官方epoch02
浮点和同NV12 BPU都有相同混淆，6类映射探针通过；统一2x2/下半图/检测框上下文裁剪也
未稳定纠正，未把提高paper分数当作分类已修复。实物paper完整短边<16px训练仅2框，现场
远纸约15px；近纸61px已有尺度覆盖。当前未改模型/阈值或训练，导航/相机保持运行，临时
诊断推理已结束。已询问用户是否现在配合移动纸巾补采，等待回复；不要声称已修复或恢复旧
训练队列。证据runtime/fcos_tissue_fix_20261109/及validation/fcos_tissue_confusion_20261109/。
无运动/清扫/录包命令，原始标注、文章交付均未改变，未提交推送。

2026-11-09 21:00用户要求再次启动完整导航。已按当前默认配置启动session-20261109_210011-2，
live640297、四路640210、BEV640212、前视六类BPU640802均active；Qt最大化置前，8月29日
静态地图READY、IGO选择保持。四路及BEV帧递增，识别约4.85fps，当前Soft-NMS单次HBM保持。
本轮MID360/IMU/Odometry/scan/odom监控计数仍0，底盘CAN查询无匹配回复，定位等待初值，
coverage IDLE/map_ready=true/chassis_ready=false/avoidance_ready=false；IGO参数服务同步等待，
不能称为可行驶就绪。未发送初值/目标/速度/清扫start或启动录包；清扫仍由用户手动开启。
当前Qt/完整导航/四路相机及BPU保持运行，本条替代下方关闭状态。证据
validation/full_navigation_restart_20261109_2100/，未修改模型/参数/标定/地图，未提交推送。

2026-11-09 用户随后要求删除文章实机照片、暂不补图。已从当前Word/PDF/文章ZIP及其figures附件移除实拍落叶对比图与Qt截图，图注删除、图号重排，保留5张统计/流程图。正文和统计保持，12页/127个文本单元核对通过、DOCX内仅5张嵌入图，证据validation/fcos_article_update_20261109/photos_removed.json。原始数据/验证素材保留，导航/相机继续关闭。

2026-11-09 用户要求关闭导航并用目前最佳效果更新原Word文章。已正常live-stop并停止
视觉预览/BPU/BEV/四路采集及旧sender/link；7项服务inactive/MainPID0，板端guardian、
FCOS worker与ISX采集无残留，相关端口无监听，本机ZED锁可取得后释放。证据
validation/fcos_article_update_20261109/shutdown.json。当前Qt/完整导航/相机采集关闭，
模型与后处理配置保持；未发新目标、初值、清扫start或录包，未重训编译/改地图标定。
原FCOS桌面文章更新为12页7图，含当前主集450TP/30FP/60FN、落叶Soft-NMS AP87.10%，
另列五次BPU实验212TP/26FP/35FN、AP87.64%/召回85.83%及对应耗时；未将多裁剪称已接入。
正文保留源码改动、实物训练、PTQ/编译和常驻BPU细节，补新Qt截图、实物恢复例及统计附件。
来源与原版备份在runtime/fcos_article_update_20261109，旧Demo基线包未改变；未提交推送。
本条替代下方Qt/导航/相机仍运行状态，其他用户改动保留。

2026-11-09 用户要求启动完整导航测试瓶/纸，后明确只修改视觉界面、撤回识别调整。
已启动session-20261109_163249-2；随后仅改GUI bev_integration.cpp的buildVisionBevPanel，
视觉页只创建front+BEV两窗，左右2:1，ZED最小480x270并沿用等比缩放，隐藏左/右/后预览。
scripts/build_auto_initial_pose.sh增量构建通过；正常重开Qt/导航为session-20261109_164108-2，
live68427，当前Qt已置前并实际切“视觉”，截图确认双窗实时。四路26406/BEV26414/BPU26436
从首次启动连续保持，约4.9fps；所有相机继续采集拼接，FCOS/Soft-NMS配置SHA与接入快照
完全相同，未按已撤回的识别问题调模型/阈值。无目标/初值/清扫start/录制；清扫仍由用户手动。
默认8月地图/IGO保持，地图READY，但本轮雷达/IMU/里程计无数据、底盘CAN query无回复，
定位等待初值、导航硬件未就绪；仅启动正常完整链路，未降级禁动或改变原运行门控。
当前Qt/导航/四路相机/BPU保持运行。构建证据validation/qt_front_bev_layout_20261109，
真实界面及最终检查validation/vision_layout_20261109；之前少量识别截图保留但诊断已停止。
未更改标定/地图、用户其他GUI改动或原始数据，未提交推送。本条替代下方全部关闭状态。

2026-11-09 用户明确接入推荐Soft-NMS：当前正式profile已改leaf Gaussian sigma.5/floor.05，
衰减后阈值.318，移除leaf二次hard.4；stone hard.3/阈值.58及其他类别保持。仍仅前视单次
1280 HBM、原worker cap100/classgate.05；class_postprocess新增apply_class_soft_nms，adapter
读取配置/metadata，阈值作用于衰减分数，保留原分数字段。17专项测试通过；256原JPEG真实
板端原框/最终框/非leaf逐帧全部一致、最大数值差0，实际profile快照与生产字节相同。
叶24val247GT 192TP24FP55FN→199TP22FP48FN，P90.045/R80.567%；充分候选AP87.0985%，
主集450TP30FP60FN。非leaf标注图片中的leaf预测83→221，缺完整leaf标注单列待核验，
不把该部分算作已验证检出或将24图FP下降推广到混合场景。BPU任务P95 27.100ms，host
Soft-NMS P95 .182ms，保存JPEG到框P95 129.840ms（不含采集/地图）。无后续.4门槛拦截。
报告docs/reports/FCOS_SOFT_NMS_20261109.md，证据runtime/fcos_soft_integration_20261109及
validation/fcos_soft_integration_20261109；旧profile保留可回退，无重训编译，多裁剪未接入。
临时BPU worker已退出，Qt/导航/相机继续关闭，下次完整启动生效；没有实车目标/录包/提交推送。
本条取代下条Soft-NMS尚未接入的状态，地图/标定及其他清扫参数改动保持。

2026-11-09 用户询问还能否提升识别：新增两组同HBM离线候选，未改正式配置。
叶24图247GT当前192TP24FP/AP84.57；Soft-NMS sigma.5/阈值.318在保存真实BPU输出上
为199TP22FP/AP87.10，原100框上限模拟工作点保持，尚未接入真实生产协议。
整图+四块65%裁剪已真实J6M跑完，合并IoU.3/阈值.4为212TP26FP/AP87.64，恢复21丢1；
五次BPU任务和P95 134.94ms，板端保存JPEG预处理/推理/解码P95 401.23ms，host合并另计。
报告docs/reports/FCOS_NEXT_CANDIDATES_20261109.md，缓存/评分runtime/fcos_next_20261109。
仅实验脚本与记录，原图标注保持；无训练/编译，正式profile与快照字节相同；临时worker已退出，
Qt/导航/相机继续关闭，未发控制/录制或提交推送。下条仍是当前正式后处理设置。

2026-11-09 用户要求碎石/落叶低成本识别优化：同六类HBM，仅前视，新增host逐类二次NMS，
config/selftest_fcos.json改stone阈值.58/NMS.30、leaf阈值.40/NMS.40，其余类别/人非垃圾保持。
真实256张原JPEG经生产worker/adapter复验，raw及最终框256/256完全一致；8项专项测试通过。
碎石16test/46GT：37TP5FP9FN→39TP5FP7FN，AP87.7292→88.8278%；叶24val/247GT：
186TP27FP61FN→192TP24FP55FN。叶原79.2044%受离线跨类100框截断；同BPU真实张量充分
候选的公平AP为81.6953→84.5734%，pycocotools复核通过。生产floor下最多74框，原worker
cap100/gate.05不改。BPU任务P95 27.049ms，新增二次NMS P95 .190ms；保存JPEG至框P95
131.192ms，不含采集/TF/地图。叶余55FN=35低分+14无近邻候选+4框不准+2被二次NMS抑制。
原数据/标注/划分保留，已打开test按已知场景调参解释；没有重训、编译或修改HBM。报告
docs/reports/FCOS_LOWCOST_20261109.md，证据runtime/fcos_lowcost_20261109及validation/fcos_lowcost_20261109。
当前Qt/导航/相机/录包继续关闭，临时BPU验证worker已退出，下次正常识别启动使用新后处理。
未发实车目标或速度；未改地图、标定或本轮其他清扫参数改动，未提交推送。

2026-11-09 自测参数更新（用户仅要求障碍高度和清扫效率/有效宽度，建图不改）：
实时三种scan入口min_height=.25/max_height=.80，target_frame=base_link；按实测base离地.25m，
对应离地.50～1.05m。有效清扫宽度统一.65m（默认、恢复默认、Qt缓存、AI回退及J6M当前
/userdata/conbine_navigation/persistent/coverage.yaml），重叠.15保持、扫线间距.5525m；车体轮廓不改。
coverage_manager沿用轨迹栅格并集去重面积，新增面积/单区域任务耗时×3600的m²/h统计，
通过现有status.detail在Qt显示，转场/暂停计时，结束冻结结果，新区域重置；不是垃圾拾取率。
Qt私有overlay构建通过；3项统计、26项几何、15项覆盖契约及172项状态机通过；实际launch
参数展开核实高度/宽度。另5项旧静态图/GUI契约失败已与修改前对照相同，未改无关逻辑。
证据validation/selftest_parameters_20261109/；README更新，历史1.2m固定路线和旧地图保留。
未启动导航/Qt/相机或发送目标、速度、清扫/录包命令；下次完整启动生效，未提交推送。

2026-11-09 11:28关闭更新（用户要求关闭完整导航和相机）：
已正常live-stop，session-20261109_105655-2板端guardian退出码0；主Qt/导航/底盘/清扫节点退出。
独立BPU识别/BEV/四路采集/预览Qt及旧camera sender/link实查inactive/MainPID0，两录制也inactive。
本机ZED及J6M ISX相机锁实际可取得并释放；相关Qt/相机进程无残留，本机11583/11587/18882~18885、
板端11583/18882/17441/17442无监听，旧receiver inactive。软件停止采集，不代表相机断电。
六类HBM和仅前视选择、碎石60%阈值均保留，旧地图/标定/录包及userdata运行文件保留。
当前完整导航、Qt、识别、BEV及四路采集均关闭，本条取代下方仍运行状态；无新录包或运动命令。
证据validation/full_shutdown_20261109/shutdown_check.json；未提交推送。

2026-11-09 11:08阈值调整（用户反馈雨伞误报，要求适当增大阈值）：
实读前视将雨伞/周围物体预测stone，约.47~.52；config/selftest_fcos.json仅stone阈值.315880924->.60，
其余类别阈值及HBM不变。原profile/现场框保存在validation/bpu6_threshold_20261109_110802/。
正常仅重载bev-yolo识别服务，四路采集/BEV/主Qt及完整导航会话连续保留；未发送运动、清扫或录包命令。
配置runtime_threshold_adjustments记录现场人工阈值来源，原验证操作点只作为历史，不冒充新阈值的精度复验。

2026-11-09 11:03启动更新（用户要求加载新BPU六类模型的完整导航看效果）：
已启动session-20261109_105655-2/live2959973，地图仍原8月29日1311x670/0.1m，IGO及完整底盘接口开启。
主Qt最大化并切到视觉页，四路2969017/BEV2969020/识别2969056实际active，四源序列递增、ZED深度NONE。
live确认HBM fefcced06d575f0a9539b2632e47e8519c4b616a41175c9420c92e0ec67b626a、六类和BPU_CORE_0，
detection_cameras=[front]、camera_timing仅front，其余三路检测列表为空，约4.9~5fps。
未把画面中的预测类别当作独立准确率验收，当前只展示效果，不继续训练优化。
首次/map会话mkdir真实ENOSPC；现config/conbine_live.json增加board_session_root=/userdata/conbine_navigation，
同原地图/库只读挂载；旧persistent原样复制到userdata并核对coverage.yaml字节一致，旧内容保留。
namespace/guardian兼容两个私有会话根，session.json显式记录persistent目录，原默认配置仍兼容。
ISX首次server.pid写/map同样ENOSPC；10项manifest哈希一致的运行包原样复制到userdata/conbine_camera，
bev_perception默认指向该位置、three_camera_bev允许该私有根；原标定/源码包不改、未清理任何用户数据。
完整启动内部bwrap无systemd用户bus，已把可选bev_perception启动移到宿主start分支；导航先独立启动，视觉不作依赖。
本次已在宿主实际启动服务并看到四路Qt实时图。后续正常start自动沿用此入口，无需额外相机窗口。
目前雷达/IMU/scan/Odometry及底盘反馈仍无消息，定位WAITING_INITIAL_POSE、chassis/avoidance_ready=false，
地图READY但不是可行驶就绪；未发初值/目标/非零速度/clean-start，两录制inactive/PID0。
Qt/导航/相机和识别保持运行，本条取代下方全部关闭状态。证据validation/bpu6_navigation_start_20261109/，
含实际Qt视觉截图、模型/前视选择/四源递增/板端和服务状态。未提交推送，旧地图/标定/release/current保留。

2026-11-09更新（用户“效果足够了,足够好了”，随后指定只在前视部署识别）：
停止额外896浮点尝试及后续优化，不继续训练、O1或精度搜索。正式采用已实测的v22 epoch02 1280六类FCOS。
新HBM fefcced06d575f0a9539b2632e47e8519c4b616a41175c9420c92e0ec67b626a、20775656字节，
一个BPU子网，实际持久目录/userdata/conbine_navigation/models/fcos_vehicle/<SHA>/model.hbm。
原始NV12本批104val烟/纸/叶/石/瓶AP50为1/.993145/.794007/.978398/.806844，均值.914479；
实际JPEG协议为1/.993145/.792044/.977228/.840859，原公开行人.997140。最终test仍未评分。
按用户接受当前版本完成accepted-deploy-v2：真实166+104JPEG验证、类别阈值及32组四路基准通过，
config/selftest_fcos.json已切trained_selftest6；旧profile备份在vehicle_user_accepted_deployment_v2/selftest_fcos.before.json。
最初accepted-deploy在密集框时32KiB JSON上限失败；已扩tensor_wire MAX_HEADER至128KiB，
不减框、不重训，同HBM重跑通过；原失败证据保留。
config/bev_detector.json现在backend=fcos_selftest_bpu、detection_cameras=[front]。
bev_yolo_server在mask/推理前选择前视，BPU不接收另外三路；camera_detections为其他相机保留空列表，
四路BEV/Qt预览保持，观测时间仅取实际识别的前视来源，person仍非垃圾。
实际32组保存室外图像前视协议、原地面投影、非垃圾过滤及四路BV02预览结构通过；
除前三组预热后前视调用15.8537次/s、host P95 67.6911ms、BPU任务P95 26.9933ms。
这些不是实时采集/BEV/地图延迟或独立米制验收，服务原刷新周期保持。
证据validation/fcos_focus_20261108/front_only_20261109/verification.json；固定HBM/权重/ONNX/配置在selected_vehicle_best/。
用户当前接受取代之前指标优化队列；旧公开AP70/15ms/米制目标不伪称完成，也不自行恢复后续优化。
完整启动沿用bev_perception.sh读取新配置；本次Qt/相机/BEV/识别/导航/两录制均inactive/PID0，
无目标/初值/速度/start/录包，不自动重开。地图/标定/release/current及旧模型不改，未提交推送。

2026-11-08 23:58更新（用户“很好哦 按你建议进行”，继续实物模型BPU部署）：
新v22已正常完成12/12轮8480.363558秒，训练unit inactive/PID0；冻结选择器最终选epoch02，
本批五类AP50均值.923525536，烟1/纸.987270/叶.817167/石.978398/瓶.834793；原公开烟.227248/纸.350824，
因此仅称本批实物定向候选，原公开70%和独立实车米制验收仍未达到，不标goal complete。
选中权重06c44d665c8af4a59d15116fe41530ad63f98b8d1833be36e16056485cdd68d8，
ONNX254652b55ac098a108f4a6cdf1bf4334df293cebdf6ab758bb94acdd84e6e579，
完整权重/ONNX硬链接和modelcard在runtime/fcos_goal_20261108/selected_vehicle_best，旧generic best不覆盖。
真实64train校准含20本批(前5各4)+44旧图，15路三train浮点等价及88参数存储复制均实际完成。
原O0 controller2604515→runner2713011→Box64 child2713013仍live(约200%CPU)，多轮default/modelwise校准。
每次0/8..8/8仅当前轮，不能当总进度；23:58实际第3轮4/8。没有新目标HBM或新目标板验结果；不重启慢作业。
新增continue_vehicle_speed.py：真实O0双数据集标准COCO量化损失<=.02后，若任务P95>15ms，仅复用保存PTQ做O1，
再同NV12双板验及保存四视图协议基准；unit autolabor-fcos-vehicle-speed-followup.service实际2728978等待2604515。
prepare_unshared_o1可选source-job/board-report，实际旧已验证9e模型准备命令通过；不重校准、不改权重。
SelftestFcosViewsDetector新增可选class_confidence_thresholds，缺失/null默认不变；请求floor仅按需要降低，返回按类别阈值过滤。
阈值合法(0,1]，person仍非清扫类。旧9e实际32组四视图验证934输出、保留766低于旧全局.4的框，全部满足各自测试阈值。
这只是接口测试，probe手填阈值不是新模型部署阈值；证据class_threshold_protocol_probe/verification.json。
新增evaluate_detector_protocol.py：实际JPEG94/SSH/BPU，104/166验证分别评分，超大诊断图片推理时缩至长边1920以满足原2MiB协议，bbox映回原GT。
实际旧9e在本批104图完整协议已跑通，烟.999902/纸1/叶.158996/石.445545/瓶.759866；非新目标模型精度。
只读确认/map f_bfree16781312/bavail0；/userdata为独立rw ext4、available1736396800B，可持久存模型；未删任何文件或改挂载。
新增continue_vehicle_activation.py，unit autolabor-fcos-vehicle-activation.service实际2735392等待2728978：
只有新候选实测量化/15ms/5Hz通过后，持久复制userdata并验SHA，真实JPEG双验证选P85/R75每类阈值，
再calibrated32组协议基准；满足后按本轮推荐部署授权原子更新config/selftest_fcos.json，备份原配置。
若用户期间改profile则保留可审查候选不覆盖，不新增导航门控。该更新仅识别配置，不启动/重启Qt/相机/导航/清扫/录包，不发目标速度。
截至本条尚未新HBM、未复制userdata或切换active profile；后续结果看3个真实controller，不依赖这份静态记录。
原18路中心HBM2499b02b...已编译，但旧/map job上传ENOSPC失败，原失败证据保留；本批不依赖该18路模型。
198脚本及runtime source语法通过；文档/目标配置更新，validation/fcos_focus_20261108/vehicle_deployment_progress_2355.json。
4原留出JSON/源标注元数据SHA不变，新152test和原finaltest未评分；地图/标定/release/current未改，未提交推送。
Qt/相机/BEV/YOLO/导航/两录制实查inactive/PID0。若用户要求暂停整个模型工作，先停activation、speed再O0整unit，防止后续接力；不要只停已结束的train。

2026-11-08 20:25更新（用户提供桌面已标注待测实物，明确要求针对性训练）：
新请求授权本轮新数据训练，旧v14/v21及v15/v18/v20仍inactive/PID0，不恢复旧队列。
source=/home/slam/Desktop/地平线挑战杯/待测实际数据文件，5单类包按提供场景split导入data_v22_vehicle_targets。
新增406train/1509框(烟370纸124叶883石24瓶108)，104val/397框；152test保持留出，不评分/训练。
原1639train2456框回放，共2045图3965框，4原留出JSON字节不变。图像SHA/头尺寸/方向/bbox/COCO-YOLO/精确重复核对通过。
数据来自用户提供的AI视觉标注包，原标签/排除项不改；按包单类partial监督，不补造未标行人负标签。场景组为按类分组，不称全新实物/全地点独立验收。
原直接FCOS在104本批val初值烟1/纸.993145/叶.155311/石.445545/瓶.785257，五类均值.6758515；
旧公开最优six_box1280本批烟.988417/纸1/叶.029703/石.118812/瓶.677495，故本轮从直接FCOS3ef68...继续。
train_vehicle_targets.py复用4原核心源码不改；实际四CUDA步12.372s通过，7新图+1原人图，六类梯度有限、未知背景梯度严格0。
新autolabor-fcos-vehicle-target-train.service实际PID2557849在训，12ep1200samples/1280/B2/LR5e-5，.65新/.35旧回放。
第1轮已完成：本批烟1/纸.947764/叶.824553/石.952475/瓶.859741，均值.9169066；
公开烟.197164/纸.318476、其余四类保持容差。纸本批降4.538点/公开烟降13.968点，原epoch01保留但当前保留规则不选，不能冒充最终最佳。
已开始第2轮，不因旧run.json或静态锁误判。traininglog validation/fcos_focus_20261108/vehicle_target_train.log。
在第1轮完成前冻结vehicle_target_selection_policy.json：本批5类macro为主，保留本批重点和原公开4类，另记录public-focus-balanced。
select_vehicle_checkpoint.py外部选择与训练器内focus优先候选分开。模型原始epoch/checkpoint和原最佳不覆盖。
后续autolabor-fcos-vehicle-target-bpu-v2.service实际2604515等待同一真实trainer及正常completed状态，
按已冻结target候选做64train(前5各4新4旧+8人+16负)校准、共享存储复制、default/nash-mO0、原公开及本批单独实际板验，绝不自动生产切换。
旧balanced等待器在无child/steps、尚未推理时正常停止并标superseded；source/log保留，未重启trainer/编译。
prepare_resolution_ptq新增可选target quota、prepare_unshared_fcos_ptq可选source-job，旧默认保留；私有saved evaluator支持/tmp。
暂停前6类cascade改动仍未实际运行。本轮只扩展compare_focus_images可选配方/no-render并实际跑104本批sixbox对照。
195私有脚本AST通过。docs/FCOS_VEHICLE_TARGET_TRAINING_20261108.md及目标配置更新，snapshot validation/fcos_focus_20261108/vehicle_target_progress_2025.json。
导航/Qt/相机/BEV/YOLO/录包实际仍inactive/PID0，无运动/初值/start/录包；地图/标定/release/current未改，未提交推送。
原公开最终test及本批test未评分，缺独立实车米制GT的状态保持，不能把本批AP50当成自测总评分/独立定位验收。

2026-11-08 19:48更新（用户明确“先暂停训练,告诉我目前最好模型”）：
已停止v14/v21真实训练及v15/v18/v20续训队列，共5个unit实查inactive/MainPID0，实际trainer进程无残留。
v14/v21各完成4轮，last.pt/epoch_04等保留，分别写paused_by_user.json记录last权重SHA；原run.json保留其运行时快照，不作live依据。
目标按用户要求暂停，不自动重启训练/续训。原O1编译及已排队私有板验保留，未要求停止编译；导航/Qt/相机/录包仍关闭。
按当前六类互斥与双重点类保留规则，推荐浮点six_box1280，固定166val烟纸.392444/.386469，叶石1，瓶.682605/人.998363。
完整四权重绝对路径/SHA/实际COCO报告固定到runtime/fcos_goal_20261108/selected_best/manifest.json；不是单个完整BPU HBM。
暂停前新增six_cascade_ops.py及私有worker/validator的可选6类路径，只有AST检查，尚未运行/部署；不得写成整链路已通过。
证据validation/fcos_focus_20261108/training_paused_1948.json；目标配置paused，最终test/原标注/地图/标定/release/current不变，未提交推送。

2026-11-08 19:40更新（用户问进度，goal active，本轮真实进展）：
完整unshared主模型O0已真正编译和166图J6M验证，HBM9e1775b3855578b5890cef68e295c4e108b4912d91ab26c01e2d64338cc59939。
烟/纸/瓶AP50 .323256/.354992/.671392，浮点.336840/.348497/.695149；标准COCO与内部逐类exact。
瓶子drop .02375794及任务P95 26.98934125ms未达标，decision/NOT_ACCEPTED保留，生产不选。
同一PTQ ef46cff6788662214db8ae170af52d812aa8744458e286830cd9d6b137642882仅O0->O1真实PID2397304继续；
原/map板验等待器已在staging前正常停止，新autolabor-fcos-unshared-o1-tmp-validation等待同编译，输出/tmp，不重启编译。
六类ROI尾3骨干16位HBM194b625f...实际11111ROI完成，纸.314405/石.910891仍差，不采用。
初验证缺export元数据、随后/map写结果ENOSPC；失败日志/partial保留，同HBM复用完成recovered板验，无重编译。
只删SHA核实且host完整保存的本次job/results/partial scratch共17820564B；未删地图/用户录包。
私有ROI worker新增compact job/gzip结果及/tmp staging，同步验证器可复用匹配failed deployment；主检测stager也支持/tmp。
官方default校准在相同64train/浮点权重上实际生成HBM3a657d62d90b8e9342c7cf6e4d9ec5ca6b36d77c291aac0c50211e33c76df8e8，
actual1Bpu/11111ROI烟纸.398089/.372682、石1、瓶.650912，纸drop.012411、瓶drop.031803，单ROI P95 1.021993ms。
新64train实测固定均值/仿射修正，在保存11111输出CPU诊断均使6类drop<=.02，原166图control exact。
均值诊断烟纸.399136/.368177、瓶.671714；只是固定float proposals条件下的CPU诊断，不冒充BPU或全链路。
prepare_six_bias_fold仅改savedPTQ末层classifier.delta.bias六数，其他graph字节/weights/calibration exact；
新O0编译及实际11111板验已正常结束，HBMe7edb04c0eed7f56763beab422e30440237a832730f8cd942ff0385efb1de67f。
actual1Bpu，烟纸.399136/.368177、瓶.671714，全部6类drop<=.02，单ROI P95 1.0133805ms。
实际input job逐ROI SHA相同，全部COCO与冻结均值诊断exact，logit平移最大误差3.052e-5；
阶段decision已写：仅classifier quantization target met，完整pipeline/70%目标/生产选择仍未通过。
目录compile_six_default_bias_corrected/six_default_bias_fold_postcompile，板端/tmp/fcos-six-roi-*原始HBM保留。
量化后只复制20个直接共享bias的实际塔对照与原输出exact，无效，不称确认了HBDK bias根因。
从1546个train缓存筛出1310原GT目标的1897匹配候选裁剪(烟897/纸547等)，总9751train=9265正+486已知非任务；
新1897实际float/BPU GAP提取，旧7854train及11111val按SHA复用。配对1200步300.196秒，best_step0，所有新头拒绝，非新HBM。
v14/v21各完成4轮，实际第5轮继续，尚未超过原best；v15/v18/v20原队列及18路中心O1保持，不编辑其固定源。
当前选中六类框浮点仍.392444/.386469，70%未达。4留出标注SHA不变，最终test未评分、用户新图未收到。
190脚本AST通过。README/目标配置/量化报告同步，validation/fcos_focus_20261108/progress_1943.json。
导航/Qt/四路/BEV/YOLO/录包实查inactive/PID0；无运动/初值/start或生产切换，地图/标定/release/current未改，未提交推送。
本次真实进展，不complete不blocked；不要将原/map写失败当神经网络失败，也不要重启仍live慢编译。

2026-11-08 18:35更新（goal active，进展，取代仅待ROI诊断状态）：
本轮六类ROI误差已真实分解，原浮点图无共享initializer，不能套用主检测共享存储修复。
fit_output_bias新增calibration_file源及train成员/图像SHA/HBM/ONNX核对，原64train实际拟合25.931秒。
11111既有BPU输出、166图原对照exact；均值修正烟纸.394731/.322107、仿射.392260/.304424，
纸/石仍损6.3/8.9点，均不采用；新参数只在64train配对输出拟合，val只评估。
在原PTQ加384维GAP输出，所有原节点/initializer/原输出字节不变；实际O0 HBM
60bdaed0c15173a60cce0547b572f63d611d3e5d4698958179be355a0afc67f1，1Bpu。
64原train裁剪六logit exact；总RMSE.789256、骨干引起的.786789、头自身.052085，相关分量不相加。
证据six_feature_tap_measure；板端/map/conbine_navigation/fcos-six-tap-ragkLbgR/model.hbm。
cache_six_quant_features实际重算latest data_v19的7368正+486已知非任务train裁剪浮点GAP，
并实际J6M提取7854train+11111val GAP；原11111六logit全部exact，float validation原头COCO也exact。
featuresSHA2444c1a099b805c2844d484c936bd985b8e66d8abde16243a2d187d507cd2105，角色边界/像素SHA/GT保留。
输入stream，板端0tLHRnRp/features.npz下载SHA验证后仅删该临时副本，host完整保留。
train_six_quant_aware_head先各域4次CUDA真梯度，再1200步配对306.279秒完成。
原CNN冻结、原6线性+96残差均可训，同初始化同draw；float_only对照及50%BPU特征混合。
混合900步浮点头/float GAP烟纸.374500/.396335，浮点头/BPU GAP .382098/.372729，
纸对后者初值.305066升6.766点，但烟头略降、石.930693不满足原保留，所有候选未采用，best_step0。
这是CUDA浮点头读取实际BPU特征，不是新完整HBM成绩，不导出被拒权重。未知非任务用uniform6目标非第7类。
新增尾3骨干块23/24/25的16位对照，权重/原64calib不改，17尾算子+6池化/头算子请求16位，O0。
初prep误猜>=20尾算子失败且错误启动了缺config作业；实际报告确认终态后留failed源码/log/controller，
按真实每块3Conv核对，正确ptq_six_tail16_v2启动2375385，2375387等待真实HBM再11111ROI板验。
初ptq_six_tail16目录无有效模型，不复用；v2不可因生成node info缺输入的辅助ERROR行而判失败，
该行后实际已Start compile；要等同一真实PID及process.json/非空HBM，不重启。
主检测unshared已完成64train校准/量化，O0编译日志100%但当前PID2331411仍live，2332101继续等最终产物；
不能只凭100%或BC文件说HBM完成。原中心18 O1继续，v14/v21各2轮完成、当前第3轮；v15/v18/v20保持。
量化报告/README/目标配置同步，最新validation/fcos_focus_20261108/progress_1835.json。
现选六类框精修仍.392444/.386469，独立70%目标未达，最终test未评分，用户新图仍无。
导航/Qt/四路/BEV/YOLO/两录制实查inactive/PID0，未发运动/初值/start/录包或生产模型切换。
地图/标定/release/current未改，未提交推送，不complete不blocked；板端free块实读61648896B/available0，继续stream。

2026-11-08 18:00更新（goal active，真实进展，替代共享问题仍无完整证据状态）：
完整五尺度分类塔以原64train真实FPN特征量化，保留4级DW/PW和各尺度折叠BN。
共享/复制40参数两ONNX的零+3train CUDA/ORT最大2.29e-5，两实际O0 HBM编译均完成310.95/309.82秒。
共享原train00粗四级RMSE3.519/3.110/3.483/3.587，复制后.176/.254/.143/.298；
另外2train及零输入也全部粗级降>=87%，P3保持。说明完整塔确有共享存储相关转换差异，
孤立末层conv阴性不覆盖此机制；具体initializer/pass未细分，勿把该局部结果当完整COCO通过。
证据classification_tower_probe/diagnosis.json，HBM共享63f4386c.../复制12de62dc...，raw已下载。
第二组scp报/map满，真实终态后保留failed_upload源码/controller，复用两已完成编译、首组实际输出。
核对本机完整43.8MB输入SHA，仅删本次板端两输入61303733B，stream逐张量SHA后第二组板验成功。
目录bucJwnhE/fzZhIb3U输入已删但host完整保留；新成功板端tbqi56aB。/map available0/free块实读74022912B，
不清理用户或旧实验目录；后续优先stream，板端实际上传仍需检查空间。
完整FCOS复制88参数使用并prune660输出无关节点，3原train的15路ORT逐项exact，
新ONNXb8e87d7fe228d2064b47bc6f86bee3bee1354263b844d9c313fce3ba3ccfc3a9。
ptq_v4_1280_unshared原64calib硬链接、checkpoint不改；服务2331411真实O0量化中，先验证全模型精度。
2332101通用板验等待该同一PID报告；validate_compiled_candidate仅新增可选--transform-report，
原生产/训练4核心源码不改。等HBM后以计算等价报告stage原export并复用原166浮点/NV12，量化未验收。
fcos_center_tensor私有18路绑定/无Torch解码新增；166实际raw权重与选中best等同，
原TorchvsNumPy坐标差0/最大score差5.96e-8/全评估exact，22.495秒；反序+NHWC元数据模拟exact。
全部166保存NV12重算输入SHA也与原中心缓存相同，证据center_board_decoder_probe。
中心18真实O1仍约21%，2315418自动板验等待2099514真实编译，未重启/改原中心编译。
v14/v21各首轮完成，烟纸.249069/.318168与.327147/.332795，未胜现选，现第2轮；v15/v18/v20队列保持。
现选六类框头仍.392444/.386469，70%目标未达。最终test未评分，用户新图尚无。
docs/reports/FCOS_CENTER_BPU_VALIDATION_20261108.md及量化报告/README/目标配置更新，
最新validation/fcos_focus_20261108/progress_1800.json。导航/Qt/四路/BEV/YOLO/两录制保持关闭，
无运动/初值/start/录包或生产选择变化；地图/标定/release/current未改，未提交推送，不complete不blocked。

2026-11-08 17:35更新（用户询问进度，FCOS目标继续active）：
v13已完成8轮2746.233秒，未超过原选择.4897907404；v14/新增v21均实际训练首轮，
v15/v18/v20原队列保持。v21仅对已知匹配正目标加0.5六类CE，原三损失不改、未知背景梯度0；
positive_competition_smoke四次CUDA对照22.681秒及完整训练器四步14.772秒通过，
源码proof/1639图2456框manifest固定，不编辑被现有队列锁定的核心训练源。
直接argmax与概率竞争两种解码166图实测损纸/人，均拒绝；生产fcos_decode未改。
共享/复制bias/复制weight+bias三小模型零及非零真板验输出相同，未复现孤立共享bug，完整原因未定。
six_head16实际编译/11111ROI板验均完成，HBM8e0ae643dea0922b18b75f4b702758b848b8079bfaab76c160902918974e6f37；
烟/纸.391408/.306955、纸/石drop.078138/.069307、单ROI任务P95.792358ms，未采用。
64原train校准真CUDA/BPU拟合固定输出均值修正完成，166同NV12板验原对照全部exact；
修正烟/纸.323490/.231222、叶/石/人更差，未采用且不折入/重编译；不能用decode变快作精度通过。
工具fit_output_bias/evaluate_fcos_output_bias和raw/calibration/results均保留；最终test未拟合/评分。
选中六类框精修仍烟/纸.392444/.386469，70%目标未达；用户新照片尚无。
训练后18路中心模型O1目前17%继续，不重启慢编译；无其HBM板验结论。
最新validation/fcos_focus_20261108/progress_1735.json；README/目标配置/量化报告同步。
导航/Qt/四路/BEV/YOLO/两录制实读inactive/PID0，无实车控制或生产模型切换；
地图/标定/release/current未动，未提交推送。本条取代上轮在训/待板验描述，目标不complete不blocked。

2026-11-08 16:55更新（FCOS目标active，取代下方新HBM仍待板验状态）：
本轮是真实进展：完成两组新HBM的实际J6M全val、排除两项简单原因、追加作者GT及新队列，目标仍未达到。
用户中途询问进度，已回答当前六类＋框精修固定val烟/纸39.244%/38.647%，70%目标未达；未收到用户新图。
fresh30/v12均已正常结束，v12 8轮3008.373697s未超原选择.4897907404。
v13 trainer2165378/父1688472实际在训（刚读第4/8轮）；v14/v15/v18/v20依次等待，不重启慢作业。
1280pruned主模型O1完成18077.192050s，15912392B，SHA
 dc63d04d032644af541468c1d9a3c97345108b219a77f37b4c194ab835675933，板端/map/conbine_navigation/fcos-six-sHlYe2et/model.hbm。
166同NV12真板验完成，标准COCO与内部统计同：浮点烟/纸.336840/.348497 -> BPU.314467/.232370；
瓶.695149->.343241/人.998236->.807044，叶/石均1。任务P95 8.0826805ms，decode104.377057ms，
savedinfer+decode114.545980ms，不是capture/map。量化超标，NOT_ACCEPTED已写，不能选生产。
六类residual O1完成3748.100385s，9580040B，SHA428ef3cb3f0760683cff80889e52d9b636ddc8597d84e29c235447b90a5e16df。
实际1Bpu、2NV12->[1,6]F32，DNN3.15.8/HBRT4.11.11，/map/conbine_navigation/fcos-six-roi-5nRYxO0l。
11111ROI真正上板，166固定浮点主/aux候选条件下：烟.383704->.391310，纸.385093->.304337，
石1->.910891，瓶.682716->.686722，叶1/人.998363。argmax83.584%，prob差median.1084/P95.4323。
单ROI P95.7751945ms；全部ROI逐帧累计P95 95.563279ms，非整链路验收。纸/石量化损失8.076/8.911点，未采用。
据校准GAPcos.985359/HeadAdd.942063，保留权重/64train校准/O1，只池化和分类三Conv/Relu/Add申请16bit，
ptq_six_head16/服务2111909目前实际43%，2111918等真实HBM再板验；位宽/收益尚待实际证明。
1280两图真实raw15重新取出、解码与原全val对应帧完全同；五种输入假设不支持重复归一化。
P3 cls cos.999417/.999338，而P4..P7分类均值偏正约1..5，原回归/中心没同样偏移；原因未确定。
新路径22浮点共享初始化、PTQ11共享bias而旧优化无共享；只是假设线索，不能直接当原因。
probe_shared_bias用真实FCOS末层权重/两量级合成校准/实际J6M零输入对照：共享及复制bias结果完全同，
最大误差2.14e-4/4.77e-6，没复现该偏置机制，勿说已修复或已确认共享bias bug；不代表完整分类塔已排除问题。
证据v4_1280_input_diagnosis、shared_bias_probe；两小HBM和输出保留，toy不作精度数据。
已选GIoUep5完整18路ONNX df08d3bf25d8efb7cb6a16ec87d907e0818cf721d3ce387393cf501df680d7db，
三train CUDA/ORT+batch2<=.000209，原15CUDA exact，24线性Resize改写exact/1nearest保留；非旧两帧记忆权重。
ptq_trained_center1280真量化完成，初次HBDK因无输出依赖Shape无HBM；已只prune无关分支并保留所有依赖/校准/权重字节，
compile_trained_center1280_pruned正式O1实际12%，父2099514/runner2197169；无该18路HBM板验结果。
ROI stride4缓存4278train+11111val 383.419288s全高层/GAP差0；paired1200步162.495413s完成。
高层四次COCO与原300/600/900/1200完全同；local300 .401132/.384796、900 .408673/.372178，损纸均排除。
原高层SmoothL1 ep300保留.392444/.386469；新低层头没有采用/量化。
追加原Eyad包C/ch/cigbutt156capture/250variant，原图+去黑边双向D4对2077身份筛查，49进复核，943.880956s。
仅作者train，源heldout只ZIP名字角色；全现有/预留图仅做身份描述，不看最终test图/GT/预测。
已实际查看4整图页+4原作者框native裁剪页，拒15棕卷不清、24..43非地面/产品/插图、44多目标失焦、46/47带水印素材；
保留0..23除15，加45/48，共25地面图28原作者框。Codex筛查非独立人工GT；JPEG/坐标和原训练GT前缀不改。
data_v19_eyad_extra=1639图2456框，manifestSHAa1fe4dc60a6614ba2bf9b76d36e2c1fb1ea77ef99f74ffbc75f381774cbe75e3。
verify_eyad_extra_training实际8张新C图4CUDA1280更新14.178042s、613有限梯度、未知背景0。
专用行筛适配器保留原v17验证器SHA；v20服务2204775等待v18后训train_v20_eyadextra1280(8/1600/1280/.00002)，
当前eyad_extra_training_queue实际waiting_for_prerequisite；v13/v14/v15/v18数据源和源码校验不受影响。
compare_focus_images加--include-six-box，五套可选，原四套和新300框头两val图十次真实CUDA数值全部exact。
证据user_image_compare_box_probe/equivalence.json；用户新图仍先独立测试、training_eligible=false，不自动训练。
README/目标配置及docs/reports/FCOS_QUANTIZATION_DIAGNOSIS_20261108.md、六类报告已同步。
最新validation/fcos_focus_20261108/progress_1655.json，165Python AST过。四留出JSON SHA保持，finish_focus/finish服务继续不可运行。
导航/Qt/四路/BEV/YOLO/两录制实查inactive/PID0，无运动/初值/start/新录包/生产切换；地图/标定/release/current不改，未提交推送。
独立本车人工标签/米制GT仍缺；现有主训练和编译确实运行，仍可进展，不complete、不blocked。

2026-11-08 15:53更新（FCOS目标active，取代下方fresh30仍在训/纯线性头状态）：
用户最新要求仅六类互斥，已完成六类非线性残差头与小目标框精修的实际CUDA对照。
类序烟/纸/叶/石/瓶/人，每候选唯一类别，人始终is_trash=false；未收到用户新照片。
收到图片先独立测试，training_eligible=false；最终test未预览/评分/训练，禁止finish_focus及finish服务。
fresh30完成30轮14768.061758秒，选择分.418498低于v4 .489791，未采用；
v12实际trainer2016153/父1680310在训，v13/v14/v15/v18顺序等待，不重启慢作业。
清理v17新增源四步1280 CUDA/8新图/21.251944s已过，613有限梯度、未知背景0；
新增continue_eyad_resolution_training.py/服务1972158等待v15后训v18(8/1600/1280/.00002)，不使用撤销v16。
six_validation_cache166图11111ROI、114.922330s，原六类预测完全同。train_six_residual
1200步103.695377s完成，7284正裁剪+486已知非任务裁剪，双分支同初始同抽样；六输出不增类。
按较弱重点类选uniform_outlier600，烟/纸.383704/.385093；1200为.379136/.406409；
均未胜所有既有联合方案。三类/六类专家概率组合碎石.779415/.760396，均排除。
ptq_six_residual模型SHA72b107340f0a826b7fa1ddad5b5b9b74ccf1b2970579c89ca9df4c1194b4a19c，
ONNX7bddc439787c89652d4128e03be7e70ec1732d04a6e3130785dc2f19a55fb948。
全部11111向量折标准化CUDA误差5.73e-6，六类+一已知非任务对象完整CUDA/ONNX最大8.59e-6；
64train校准，实际量化/export/convert成功，O1服务1964248仍编译69%，无HBM结论。
1280pruned O1服务1704534/worker1704543仍实际90%，无HBM结论；两者不重启。
新六类板验服务1971486等待真实HBM后检查1Bpu/2NV12/6logit、私有J6M推理和COCO。
已备836258304字节11111ROI流SHA0f217a432874de1257b659e1d791d182b5b7d4223d9cf0997ebbb17398cf67de，
全ROI与浮点预处理逐像素同。此为固定浮点主/中心候选上的ROI段量化，不是整链路验收。
实际166图原始15主+3辅助输出审计157.096571s完成；默认输入/预测与原参考全部完全同。
烟头93个：全回归几何oracle70、scoregate66、默认NMS62、当前并集65、离线.8/300并集69；
纸当前14/16。是IoU.5几何覆盖非AP/召回，原生产解码没改；只分类65准确候选达不到AP70。
train_six_box_giou已完成4278训练裁剪/1200步166.902869s，冻结六类分类，
空间MLP64+显式原候选几何，零初始残差，HEAL GIoU/SmoothL1配对。原空间头坐标本来正确，没据此归咎编码。
首轮对照浮点0坐标还原导致排序误配失败，已零修正直接保留原框；保留失败源码/日志，
复用完整空间缓存前核对sha/源图/logit，五个train CUDA空间特征重算同，零对照分数差1.32e-7。
v2服务2038950现inactive/PID0/exit0；选SmoothL1 step300烟/纸.392444/.386469，
烟任意类几何65->68/正确类62->65，14个短边<4模型像素烟0->2；纸14/13不变。
1200烟.402688但纸.384529低于原对照，排除。新框头无HBM/实车结论，不切生产模型。
原图对比入口加--include-six-residual，四套/两val图八次实际推理已核对，旧三套exact，
残差框/类同、分数差4.61e-8；新图尚无。报告/README/目标配置已更新，最新validation/fcos_focus_20261108/progress_1553.json，156语法通过。
导航/Qt/四路/BEV/YOLO/两录制实查inactive/PID0，无运动/初值/start/录包或生产模型切换；
地图/标定/release/current未动，未提交推送。本车独立标签/米制GT仍缺；继续数据、候选和BPU验证，目标不complete不blocked。

2026-11-08 14:41更新（FCOS goal active，取代下方小头仍在训状态）：
用户将提供测试原图，尚未收到；随后明确只做六类、要求互斥分类。已据此实际完成六类ROI分类头，
不自动把用户待测图加入训练。六类为烟/纸/叶/石/瓶/人，class5始终is_trash=false。
主fresh30仍1709633/父1680308，第23轮；v12/v13/v14/v15队列不动。1280pruned O1真实51%，
1704534/1704543继续CPU编译，无HBM；1704640等待真实板验，不重启慢作业。
center_aux_giou完成12轮1324.638410秒，最佳ep5并集.346980/.349688；＋材质原复核
标准COCO.375177/.420909。同ep5配对GT格点烟框IoU.5覆盖41->63、实际41->58，
纸小目标实际7->9；oracle不作检测结果。图fcos_center_giou_geometry_20261108已生成并查看。
双尺度GIoU完成12轮1211.485135秒，最佳ep9并集.337798/.348651，未胜出，两个服务均inactive/PID0。
新Eyad Kagglev1包150582289字节SHAdb54a5d5cb8f4cecd90d392bcf9127b9bbd8ea572530977bee0a029bcf4871e9。
只解train/原说明（1628train含吸烟/插图/地面，混YOLO框/多边形），选IMG地面capture一彩色变体，
排除源valid/test同编号，与2009引用身份筛选后79图83框；已查看5页整图6页原框裁剪。
37/42/64/70/76类别不清整图排除，先得74/74/data_v16。额外发现黑边，补去黑边D4：
43图159弱单指纹候选，无双指纹同时<=12；仅无标签ORB对应/单应复核，6图(4/33/35/54/60/61)
仍未能排除相似性，整图排除。没看最终test图或识别评分；不把弱指纹相似称已证实同图。
data_v16_eyad_ground/REVOCATION.json及six_class_refiner/NOT_ACCEPTED.json已撤销候选，原文件/权重保留。
不可再拿v16训练或作为采用模型；拟合器/源检查脚本显式识别撤销记录，不改原manifestSHA。
最终data_v17_eyad_identity=1614图2428框，新增68图68作者烟框；manifest SHA
38c5452ef37bbff76af3e5fe0977536d2d4d80292f8ad7270ee77f22e9fb0ef5，四留出JSON/旧GT前缀同。
该源只train，作者原JPEG/坐标不改。之前eyad_training_smoke四步613有限梯度/未知背景0针对v16，
不是v17的独立smoke，不排基于v16的主训练。v17现只用于六类分类试验，主队列仍到v15。
fit_six_class_refiner首版v16完成425.005秒，已标未采用；其冻结V4骨干特征可按精确源图/框/类
过滤保留对象复用，不得复用其拟合权重。six_objectness在v17从零拟合新分类/存在头，
3正+3负各3真实上下文CUDA重算与缓存差全0。162已知作者非六类物体且context1.8不交GT仅训练存在概率，
绝不把原other里的叶/石/瓶/人整类作为负例。六分类输出纯6路，额外存在标量不是新类。
完整166val标准COCO：纯六类烟/纸.372092/.381739，叶1/石1/瓶.701266/人.998363；
乘存在概率.388645/.326610，瓶.661723，损纸未采用。两组其他4类容差过，目标未达。
6way8861实际有效预测概率和1/唯一argmax/人非垃圾全过。内部快捷瓶指标与COCO有差，报告用COCO。
clean_six_class_export提取纯六路权重SHA32a65833142ce83d06b6c6a6a5dabd59a4a1c69210697c66cd902b055509a7ee；
ONNX SHAa0896277c6ec91a7c784d837092a0b98eba4e4b19db74d040319e16bf54b7c07，输入[1,3,224,224]输出[1,6]。
六类各一真实训练ROI CUDA/ONNX最大差1.15e-5以内，提取分支差0；没有新六类复核HBM/板验。
compare_focus_images.py --images ... --include-six-class --output ... 支持EXIF、三配方JPG/JSON，
输入结果training_eligiblefalse，用户尚无新图。两val图×3配方真实框/类/分数与参考完全同。
源检查增撤销处理仅CLI main，unique_objects等推理函数未改，不影响已测输出。
docs/reports/FCOS_SIX_CLASS_REFINER_20261108.md含源、结果、命令；目标配置/README及原小头报告已更新。
最新validation/fcos_focus_20261108/progress_1441.json，143Python语法通过，最终tests仅SHA不评分。
finish_focus/finish.service不可启。当前只有主训练/编译及等待器运行；导航/Qt/相机/录包继续关闭，
无目标/速度/初值/start/录包/生产模型切换，无地图/标定/release/current改动，未提交推送。
本车独立标签/米制GT仍缺，先继续分类混淆优化与编译，目标不complete也不blocked。

2026-11-08 13:55更新（FCOS goal active，取代下方旧第8轮/编译22%进度）：
用户询问目前进度，实读fresh30主1709633仍训练第18轮，父1680308，前17轮完成；
v12/v13/v14/v15等待队列不改。1280实际pruned O1编译40%，1704534/1704543，
导出/convert已成功，无HBM；1704640等待板验，不重启慢编译。
新空间ROI回归3048区域/9144真实CUDA裁剪462.649秒完成；同训练GAP烟/纸.358739/.392842、
空间分类.340876/.407159、框回归.301016/.275972，三者COCO复核，拒绝且不编HBM。
极小目标诊断：93烟中14个模型短边<4px，原1280候选IoU.5覆盖0/14；
图docs/reports/assets/fcos_small_target_coverage_20261108.png实际生成及查看。
native_center_aux.py SHA9e28c15af030b0d3f84fd90cb4cf485e8829548e3e988d3f01d5a14d28998c9a，
10570参数stride4中心/偏移/宽高头，原FCOS全冻，15原输出相同；200步两训练帧记忆probe，
完整18输出ONNX对真实CUDA最大差.0001812，解码训练框IoU约.9974-.9997，仅接口检查。
center_aux_feature_cache完成1546train+166val，941.188秒；trainFP16/valFP32，
166实际输入/原框逐项相同。train_center_aux首12轮1091.786602秒完成，服务inactive/PID0，
最终union烟/纸.320922/.346013，未胜出，best.pt仍epoch0原FCOS，不能当新权重部署。
第7轮GT格点oracle框93烟仅38个IoU.5，actual候选39；14个<4px两者均0，仅诊断。
新center_aux_geometry调用实际HEAL GIoULoss，四CUDA更新/18有限梯度通过，
相对与像素坐标GIoU最大差3.58e-7。配对同初始化新12轮GIou训练MainPID1760908，
13:55第5轮，输出train_center_aux_giou/log center_aux_giou_training.log；未到完整结论。
在该作业启动后给train_center_aux新增可选--cache-small，旧已加载作业及其source快照不变。
640train-only1546特征缓存完成389.544秒，val0/proof null；与1280原图SHA/监督相同，
原坐标框最大差9.59e-5px，三图实际输入SHA/NV12同。center_aux_multiscale.py准备交替batch，
probe_center_multiscale实际四更新1280/640/1280/640通过、各18有限梯度、初始化逐项同；
双尺度未完整训练/未排新长作业。不能声称辅助头上板或原始BEV特征融合已实现。
133个tools/fcos_selftest Python语法通过；四留出JSON仅核验SHA、最终test封存不评分。
finish_focus.py/finish.service不可运行。最新证据validation/fcos_focus_20261108/progress_1355.json，
docs/reports/FCOS_SMALL_CENTER_AUX_20261108.md及目标配置/README已更新。
导航/Qt/相机/录包保持关闭，无实车命令，未改生产选择/地图/标定/release/current或提交推送。
独立本车物料确认/标签及米制GT仍缺，目标未完成；已有公开数据和编译继续推进，不标blocked。

2026-11-08 12:30更新（FCOS goal active，取代下方旧复核20轮在训状态）：
refiner20已完成20轮/1303.722493秒，best在ep1，烟/纸.239202/.375022；五快照COCO均复核，
无明显收益。fresh30实际在第8轮，主1709633、服务父1680308；后续v12/v13/v14顺序不变。
1280 pruned实际O1编译1704534/1704543继续，导出/convert已过，约22%，无新HBM；
等待板验1704640保持，不重启慢编译。SDK/旧失败证据不改，最终test封存，finish服务不可启。
新实际完整BPU双模型：cascade_v1_bpu_full_v2=166图4353ROI，主输入/原框与原板验逐项同，
两网络各1Bpu，烟/纸AP50 .203305/.400659；全ROI任务和P95 59.484ms。
cap8另配方为.184735/.370837、任务和10.665ms。真实保存四路32组128图、JPEG94、
两模型同驻留控制组11.219组/s，cap8组7.273组/s/组P95 147.103ms/单图BPU10.806ms；
128编码输入/主输出相同，不含采集/TF/map，无实景识别精度验收。所有COCO/模型SHA在对应目录。
浮点全链路烟/纸.221781/.450684 -> 全BPU .203305/.400659；纸量化损失.050025，
主路径.026812+ROI条件.023213，瓶仍损失.041137，不能拿旧条件ROI量化改善替代完整验收。
生产fcos_image.prepare_rgb可选尺寸、bev_fcos_worker取真实binding尺寸，默认896保持；
166旧输入字节/比例全同，332个1280/1536输入与已有CUDA参考同；旧896原协议32组
128图真实板端框/类别/分数完全同，10.558组/s。默认仍COCO80，未激活高分辨率或级联。
roi_center_pooling首次实际特征提完后缺refiner_logits字段失败；复用缓存有输入/模型/源
SHA、GAP对照及3次真实CUDA抽检，v2四窗口已完/均COCO，缩窗损纸，未采用。
新增107个已审训练误报区域（202候选/13页放大图，76原图，95模糊排除）仅other分类区域，
refiner_background_on1280烟/纸.360888/.410746，未胜出；原GT/留出SHA不变。
新Hasegawa原作者照片未提供框；32原图对1986身份D4/SHA均过，整次步行统一train-only。
Codex看32整图+50原图局部，排除9模糊整图及1石块候选，新增23图35个明确Codex训练框。
data_v15_hasegawa_manual=1546图2360框，SHA74202d71d84a01a5f75a6cb69e891a17b60df3074ee83236b61acd99c790712b，
原JPEG不改，PNG解码RGB逐项同，旧GT严格前缀/四留出不变；非作者标注或独立人工实车GT。
首次准备Python3.8 removeprefix失败在写新图/框前，已保留failed_py38并改兼容后完成。
8张新图1280四次实际CUDA更新通过，613有限梯度，未知背景类梯度全0；主训练器源码未改。
autolabor-fcos-hasegawa-train服务1727154等待v14，v15=8轮1600/LR2e-5，继承v14best。
新35框的冻结头试验烟/纸.360615/.412084，未胜出；现有最佳不替换。
关键诊断roi_alignment_diagnosis：93烟GT裁剪分对84，但同类候选IoU.3覆盖73、.5仅62，
纸16分对13/候选.5覆盖13。后续优先候选召回与空间框回归，不再盲做相同GAP线性头变体。
docs/reports/FCOS_BPU_CASCADE_20261108.md及FCOS_DATA_AND_LOCALIZATION_20261108.md记录命令/证据。
导航/Qt/相机/录包关闭，无运动命令，地图/标定/release/current不改，未提交推送。
本车独立标签及米制GT仍缺，公开数据与编译继续推进，目标未完成且未blocked。

2026-11-08 11:14更新（FCOS goal active，取代下方v10仍在训状态）：
v10实际正常完成12轮/4075.315990秒，best仍原v4 .4897907403644，未胜出。
refiner20已真实开训，父1680305/trainer1704830；前2轮已完成，DataLoader子1705399/1705400
不是额外GPU优化器。数据仍2779原对象，两个head-only warmup后开放骨干LR1e-6。
后续fresh30/v12/v13/v14等待顺序不变；没有重排当前任务或把新127材质区域混入旧20轮。
1280 pruned模型11:09成功HBIR导出、11:10成功convert、已进入实际O1编译（1704534）。
可选node-info提示quant_info.json未复制，空诊断不当作通过；原quant_info仍在skipopt/build，
主编译继续，以真实HBM元数据/同NV12板验判断。新pruned续接等待1704640（以实际service为准）。
不要用仍在更新的refiner best.pt做长评估后再取文件SHA；先复制不可变快照，或用已保存epoch权重。
111个工具Python语法检查通过，prune_graph已真实通过官方导出与转换。原测试继续封存，
当前导航/Qt/相机/录包关闭，无运动命令、生产模型选择、提交或推送。目标仍未达到，继续优化。

2026-11-08 11:10更新（FCOS goal active，取代下方1280 skipopt仍在编译状态）：
ptq_v4_1280_skipopt实际1551.9507秒后runner返回0，但HBDK export报Operator Shape should
be optimized，无HBM；旧controller在读取实际文件时识别失败，不能把return0称编完。
64train校准/量化已完成并保存，日志/退出码/failure_note原样保留。依15输出闭包分析，
70Shape全都无输出依赖。新compile_v4_1280_pruned删除968无关节点，保留1199节点、
权重和I/O序列化逐字节相同，PTQ SHA bb4ca5b81ff5dee75c59cdbba0e004825f97bb227f10e3367093bd25e4141e24。
复用已完成PTQ直接调用官方HBMBuilder，不再量化；11:09:39实测Successfully export model，
正在插入NV12预处理/转换与后续编译，runner1704534。DEBUG保留真实中间BC供后续复用。
新autolabor-fcos-resolution1280-pruned-validation等待，路径v4_1280_pruned_postcompile；
离线验收器新增产物检查，进程0但缺HBM直接记录失败，不再把缺文件送Rust读取。
主v10已实际第12轮（trainer1688593），refiner20随后；其他等待队列、生产模型/导航/相机不变。
新材质区域独立检查报告material_region_finalization.json通过：原2779记录前缀、
FCOStrain/4heldout JSON、127接受图及144全部作者原图SHA保持，109Python文件语法通过。
本条后新增prune/compile两个工具的语法及实际导出另以运行证据为准。未提交推送或实车动作。

2026-11-08 10:59更新（FCOS goal active，本条取代下方本轮新增数据待审核状态）：
主v10 trainer1688593实际第11/12轮、best仍v4 .4897907404；refiner20/fresh30/v12/v13/v14等待。
1280 skipopt实际10:59完成校准/量化，保存fcos_selftest6_ptq_model.onnx，正在后续编译；
1697728 runner/1697731 emulatedworker、1698052等待板验仍活跃。未生成/验收新1280 HBM。
源RealWaste作者Git commit156e8e9154eeb163df30fcfd767f55b19633bb06，实际4752图/9材质。
先冻结类别+连续20号角色（train/val/test）；只取144train-role图（64Paper+5类各16）。
图像/源Git blob全部校验，524x524；原始是整图材质标签，不是检测框。作者CC BY-NC-SA4.0
与UCI页面CC BY4.0均原样记录，实际下载源为固定作者Git；归属及原始页面/README保存。
UCI整包无Range且慢，下载到45088768字节后正常停止本任务下载并保留.part，未声称整包CRC/SHA。
新照片SHA+D4与1986参考无重复；实际查看9页全图，接受51纸/76其他，17袋状/混合/模糊区域排除。
realwaste_region_review/task_review.json逐图SHA/理由，Codex视觉审核不是独立人工实车GT。
新refiner_regions_realwaste=2906训练区域：原2779对象严格前缀，127显式whole_image_classification/
gt_object_box=false；内部烟746/纸696/other1464。原FCOStrain/4heldout JSON字节不变。
manifestSHA ed15e3208909045d120662a1c6aaba9dfdfd7a2ab23e60ce959e54cebf5e013e。
复用原2779已校验冻结v4骨干特征、仅提取新127三上下文；CPU小线性头拟合并折回Conv。
实际1280/166val COCO烟.358224/纸.420159，原1280+head为.357382/.418543；仅微升，
P85/R75均未过，其他4原预测逐项相同。refiner_realwaste_on1280/coco.json，104.735秒实际作业。
当前排队20轮仍旧2779对象；主检测器新区域没有伪造GT，data_v10..v14不变。
同轮CigWasteNet归档已核对与旧cigaux完全同SHA/同commit，非新增数据；不重新加入。
导航/Qt/相机/录包关闭，无实车命令或生产模型切换，目标未完成也未blocked；未提交推送。

2026-11-08 10:38更新（FCOS goal active，取代下方当前训练/待编译/待审核状态）：
v9已正常完成12轮4168.8237秒，best仍初始化v4；v10真实在训，主等待器1645843，
约第6轮，梯度/损失有限。后续依次refiner20(1680305)、fresh30(1680308)、v12(1680310)、
v13(1688472)、v14高分辨率；原真实优化器不中断，等待器只等自身前序正常完成。
TACO新自然场景128张全到，SHA/D4对1873参考无重复，8页全图实际查看；113接受/15排除。
data_v13_natural_negatives=1523图2325框，SHA529509951e101aa65af4df1cf8387c64e4d5819efc8dd59f4dc22263406decca，
原GT及四留出JSON字节不变；只监督0/1/4缺席，实际CUDA未知2/3/5梯度为零。
固定v4三尺度整图166val已全完成：896烟/纸.186177/.373012，1280 .336840/.348497，
1536 .364485/.308622。896所有预测与原full参考完全相同。可选decode(input_size)默认896，
actual HEAL18cases/实际4CUDA图12设置及全166控制通过；未选择生产新分辨率。
同v4骨干复核，1280 .357382/.418543，1536 .390539/.418237；均有COCO和原图/张量SHA。
单独v3native＋v4复核.47350/.33343，不拼接跨配方单项成绩，最终test未评分/预览。
ROI HBM已实际3448.017秒编完，9534984字节SHA4623926f2ae17076db2d8ae9f786d0dbc4d78edb790a4f50dc17276bc4d3b355。
1Bpu/2NV12/1F32[1,3]，实际5404ROI/166val完成，refiner_postcompile_v2/controller.json。
首次板端缺numpy在推理前退出，补同既有vendor后完成，私有/map/conbine_navigation/fcos-refiner-ckKfH4pR。
单ROI P95 .7564225ms、逐图任务和P95 68.0842ms；float .238460/.375346->BPU .224332/.410265，
其他4类仍float FCOS原预测，逐项不变；argmax一致80.64%，量化概率差异仍明显。
新预算20组都COCO：gate.05 cap8烟/纸.21121/.38051、选中实际任务和P95 5.808ms；
cap16 .21833/.40513/11.526ms。这是已测任务时间的选中和，不是完整帧/全BPU级联/实车验收。
新prepare_resolution_ptq.py从v4重导1280，64train原始全图（六类各8＋16已审负图），
normalized ONNX SHA b35a8d311bb4aa7c04cc0c73989b3b877a9dfb03fd4a01196c9d2e0f3d985f39。
3真实train CUDA/ONNX最大差<=.000209，24Resize改写差0，实际batch2差.00002980。
第一次准备因中间符号尺寸拒绝后保留，改成ORT实际观察几何再核对；未凭空填中间shape。
ptq_v4_1280_v2默认HMCT optimizer120.9395秒/134，corrupted size vs. prev_size，无HBM。
ptq_v4_1280_skipopt已另起，仅skip_optimizer，同图/校准，保留真实量化/HBDK O1，
实际runner1697728；新autolabor-fcos-resolution1280-skipopt-validation等待并将读真实元数据、
流式做166val完整浮点/BPU比较；旧失败controller不重启。SDK不改，故障是主机模拟段。
离线stage/evaluate/worker新增从真实绑定记录input_size，默认896兼容；九真实图/尺度NV12
展开与新训练张量/XY比例完全相同。原FcosBinding和生产相机预处理不改。
新train_resolution.py隔离1280训练，896下48次8来源有/无增强的图/框/掩码/RNG完全相同，
1280四次真实CUDA反传通过、峰值8.888GB。v14排v13后，12轮1600/B2/LR.00005/data_v13，
从固定v4权重启动，非单变量消融；其他四类下降>.03不升级best。queue状态在resolution_training_queue.json。
新CigWasteNet作者仓库commit7e633c9b8a1d174b1606518524c37e88945a8220，实际树4005文件，
1508train/392valid/100test各含图/标注；data.yaml为cig_butt/non_cig_butt，MIT声明随包。
只准备train隔离；下载/标签/像素/跨集去重未验收前training_eligible=false，不能称已加入训练。
Git按blob慢取的局部checkout已停止并保留，改固定codeload归档后只解train；原树与LICENSE保存。
随后核对旧runtime/fcos_focus_20261108/cigwastenet_download.json，确认新归档SHA94f6ea31...
与早期cigaux来源完全相同，并非新独立数据；1508train均512x512、每图1框、全class0无class1。
24实际train图已看，背景重复、剪贴状外观；不重新混入real-only队列，也不声称新增1508训练图。
existing_source_identity.json记录复核和原清单SHA；新下载隔离保留，所有现有训练数据不改。
导航/Qt/相机/录包保持关闭，无实车命令，地图/标定/release/current不改、未提交推送。
详见docs/reports/FCOS_RESOLUTION_20261108.md及ROI报告；独立本车/米制GT仍缺，继续可做公开数据工作。

2026-11-08 09:42更新（FCOS goal active，取代下方bias仍运行/复核未完成状态）：
原v1 bias8_isolated实际4191.2819秒返回1；37次层调用完成，第38次index37子进程-6，
free(): invalid next size (normal)，block12/project Conv147节点前缀，子进程18.83秒退出。
无HBM，1662357/1662359不再是活跃编译；bias8_isolated_postcompile也failed。
原失败临时prefix/当时已校正qmodel未保留，不能声称能从第38层精确续跑。
process/isolated/logs0037/failure_note.json保留，不再盲目重跑同作业；根因未定，非J6M实测故障。
归一化O1六类4.82ms及受控四视图10.98Hz实际结果保持，生产仍COCO80且未选择六类候选。
新增复核结果均标准COCO固定166val：v4full .186177/.373012（烟/纸）基线，
首版官方冻结骨干head .223992/.336652；新增387混淆物后 .23444/.34812；
换为v4已训练骨干后 .23846/.37535（两个重点略升），其他4类原结果逐项相同。
refiner_linear_full、refiner_linear_confusers、refiner_linear_v4_backbone保存实际源/预测/COCO。
v3native+首版官方head为 .49211/.26557，原v3native .473153/.149054；
refiner_linear_v3_tiles=92.7996秒。P85/R75仍未过，不能把native烟与full纸单项拼成同一成绩。
内部复核3类为cig/paper/other，other不是导航第7类，也不是导航class2的leaf。
refiner_objects共2392物体=746烟/645纸/1001其他；后从既有TACOtrain作者60类+Road原VOC
加入387非重点框（48类，每类别16/父图3cap），排除已重复对象、Unlabeled litter及与烟纸框相交。
refiner_objects_confusers共2779=746烟/645纸/1388其他。48类最大框样图已实际查看，
仅抽查不等于387全人工真值确认；原图/固定留出/标签不改。初版CPU线性头只训train特征，
学习特征来自GPU，最终头折回Conv，非导航CPU学习推理。source+manifest完整保存。
新train_refiner.py：20轮/1500样本/B16，头1e-4/骨干1e-6，前2轮头warmup，BN统计冻结、
DropConnect关闭、TF32关闭；原生context1.3..1.8、中心抖动、旋转/翻转、整数YUV颜色增强。
新smoke_v2实际4步：同一批更新前后loss .40390->.40129/.22849->.22703（头），
.27127->.15084/.22270->.11830（骨干）；只是实际数值检查，非精度结论。原两步日志保留。
排队为v9->v10->refiner20->fresh30->v12。只替换无子进程等待器，未中断真实v9；
queue_change_refiner_0918.json记录前后。当前service1638415/v9真实trainer1675000，
其DataLoader子进程不是额外优化器；v10等待1645843，refiner等待1680305，
fresh等待1680308，local-review等待1680310；旧1666061/1674093已正常停等待器。
fresh30的数据/参数仍原data_v10、30/1600/.0002；v12仍1410图2325框、8/1200/.00005。
新增ptq_refiner_v4真实运行：normalized224 ONNX SHA f4b5542f3364c9863d80baad616fe1edaf240ffae91d78118c17084112cb2299，
源是refiner_linear_v4_backbone/fitted.pt，非v1整图权重。48train ROI（每类16/父图2/组4），
3实际ROI CUDA/ONNX最大差3.22e-6；校准/量化完成，正在nash-m O1/jobs1编译，尚无HBM。
runner1680153、unified session27752、timeout28800，日志ptq_refiner_compile.log。
可选node-info缺临时输入诊断报错后主编译仍继续，不宣称该诊断通过；以真实process/HBM为准。
新refiner_bpu_validation已准备166val/5404真实float-v4候选的NV12，406726656字节，SHA
8e319f0858c3ba3a238d86e3664821e65d1441da89293d77e0711532696d8f46；逐ROI身份/原浮点概率。
refiner_postcompile/controller.json等待（session9543），完成后新私有fcos-refiner-*目录，
通用TensorEngine真实2NV12/1logit输出，流式上板不存400MB；严验权重/输入/源码/库/COCO身份。
验证仅隔离复核量化：FCOS框及其他4类仍floatv4，不是全BPU级联或采集到地图验收。
原native_tensor.py/底盘导航接口不改，无新运行门。docs/reports/FCOS_ROI_REFINER_20261108.md完整命令/结果。
另已找到本机完整TACO1500图原作者元数据；existing train批次604个无已标重点/塑料瓶/Unlabeled
的自然反例场景，固定选128（每批16）。所有4评估批次与train不交，未取新holdout训练图。
原始annotation ID309/4040重复，按原作者内容多重集合核对（不是dict覆盖）；原包装images/前缀、
clamp/唯一ID差异记录，首次预检失败日志保留。全原元数据SHA812c2e3f...，镜像固定bfac5b10...，
只用原作者ID，镜像类别ID重排不能用。下载116/128初次成功，TLS失败12正在3线程重试（session67954），
taco_natural_negative_review仍training_eligible=false，未经D4去重/视觉审核不得混入现有训练。
其source_comparison.json记录来源文件SHA；原作者地址403后镜像取图，非成功原站下载声称。
本车独立图像/米制GT仍缺；最终test不预览/模型评分，仅身份哈希；目标不标complete/blocked。
导航/Qt/相机/录包保持关闭，无目标/速度/初值/清扫，未改标定/地图/release/current，未提交推送。

2026-11-08 08:56更新（FCOS goal仍active，取代下方O1待编译/v8在训状态）：
归一化O1已实际8195.5489秒退出0，HBM13779048字节，SHA
c417ac0a5b4d38307610b6bdb65a15c81f6d796303e7528eedb86cd95b8b52c7。
实际nash-m/1Bpu/2U8 NV12/15F32，私有板端fcos-six-KEo8QPEI；仍是v1原权重。
166val任务P95 4.82002225ms，全部解码框/类别/分数/顺序与normO0严格相同；
不是中间张量逐位证明。烟/纸/瓶量化损失仍.021305/.022665/.041137，不采用为生产模型。
six_normalized_o1_validation/o0_decoded_comparison.json记录实际166输出比较。
新同版本OpenCV4.10/NumPy1.26.4/Python3.11.2/4线程保存四视图配对：O0 8.22113Hz、
调用P95 129.7884ms；O1 10.98329Hz/P95 97.5906ms。32组128JPEG身份及结果全同，
o1_pipeline_benchmark/comparison.json，含JPEG编码/SSH、无采集/TF/map，非实车端到端。
旧7.93Hz记录保留，采用新控制组评判O1收益。生产仍COCO80，release/current不改。
v8已正常完成12轮4212.1269秒，best仍初始化/v4 .4897907404；末轮烟.14897/纸.07510/
瓶.65553。v9服务1638415已实际由v4epoch8启动，数据仍v8，中心监督.5；无TF/test变更。
v10 hard-crop服务1645843继续等待v9；v11 fresh服务1666061等待v10，官方COCO初始化
重新30轮/1600/.0002，实际CUDA四批正反向fresh_training_smoke.json通过。
v12 local-review服务1674093等待v11，8轮/1200/.00005，继承当时胜出结构/裁剪/中心监督。
新data_v12_local_review=1410图2325框，SHA f2a428c53bd0e0c9f50ea8a664ce02c27aed2da037ad5addc4829590625b3f59。
只读本机yolo11/all6旧材料纸数据，四真实source train族，SHA+D4去重并尊重旧split族。
116图124框8页审查，拟接受图再看完整画面；最终13纸/8明确烟图，95排除。原材料类别2
显式转任务0/1，不改框或原标签；模糊/容器/重复框不当负例。Codex视觉审核非独立人工GT。
local_material_review_v10/audit.json+task_review.json；所有116源像素/标签SHA保持，
四评估JSON字节不变、新GT框精确继承、原数据为严格前缀，local_dataset_finalization.json。
新类别两批实际FCOS增强/匹配/损失/CUDA反传通过，local_training_smoke.json，613梯度有限。
v3真实epoch12同原生896分块COCO完成：烟.139353->.473153，纸.218733->.149054，
其他四类整图不变；烟达到75.27%召回时P24.82%，P85/R75仍未过，不部署。
v3_native_tiles/coco_full+tiled.json；不是用v3的fallback best(v1)。最终test不预览/评分。
固定高置信其他类抑制烟纸虽不改其他类，却使纸匹配候选覆盖12/16->9/16、分块16/16->13/16，
高分stone误压真纸；v4_asymmetric_duplicates/coverage_loss.json，规则不采用。
v4_v5_weight_stats实际v5epoch7/8/9参数平均、512train图BN缓冲混合.25/.5/1，
全部综合分数低于原v4；仅缓冲时学习参数严格不变，COCO5候选已复核，不改训练BN冻结策略。
crop_visibility_audit_v2观察1200实际取样、6输入/RNG逐项同：裁剪保留烟348中11、纸225中28
可见面积<50%，不证明误报因果，本轮没有删标签或改增强。
新增独立ROI复核实验：refiner_objects 2392已知train物体=烟746/纸645/其他1001，
含132作者非重点反例；不使用未知区域假负例，10个与重点框相交反例排除。
原型官方FCOS COCO骨干EfficientNet-B3+GAP+3类Conv，224输入/8224763参数，
真实三类CUDA正反向233梯度有限、ONNX3输入最大差<=1.05e-7；refiner_prototype/probe.json。
fit_refiner_linear.py当前提取固定骨干训练特征，CPU只拟合小线性头后折回Conv，
实际固定val候选框评分原confidence*class概率；其他4类原结果不变。非GT裁剪检测验收，
尚无拟合效果/HBM/级联上板；不把新增学习网络放导航CPU运行。
refiner_linear_full/log在validation/fcos_focus_20261108，unified session36086。
bias8_isolated仍原1662357/1662359进程，已超过旧134失败20层，实际30+层继续，
尚无其HBM/精度，不能称完整稳定性已验收；源码活跃期间不改，不重启旧prefix/finish服务。
原O1编译/续接已完成，不再等待或重启；旧O2仍124失败。导航/Qt/相机/录包保持关闭，
无实车命令、无提交推送；本车独立图像/米制GT仍缺，但公开数据和优化可继续，不标blocked。

2026-11-08 07:51更新（FCOS goal active，下面06:51部分状态已被取代）：
v7已正常完成12轮4179.6279秒，best仍初始化/v4分数.4897907404，未胜出；末轮
烟.14099/纸.12707/瓶.67428。v7服务inactive/MainPID0；v8纸屑已真实开训，服务1635156，
训练父1660787（其DataLoader子进程不是其他优化器），数据data_v8_swim3=1247图2239框。
v8_command.json实际选v4 epoch8源SHA3ef68bec...，初始化SHA d4e38a7936396eeb1c09ac9bccbefe9
358e348f281b8756b54f816b3154bb50b；原结构/legacy40%裁剪/中心监督0，12轮/1200/.0001。
07:50已在第2轮有真实有限梯度，第1轮固定val烟.13711/纸.10496，尚未改善原best；
外部小域分数不能当总体结果。v9服务1638415等v8、v10服务1645843等v9，保持单优化器。
新增score-fusion消融：同v4/166图五个中心度指数，COCO复核默认烟.186177/纸.373012，
最好分别只有.187354/.381815，无P85/R75阈值；不改生产评分。证据v4_score_fusion_v2。
新增真实网格几何诊断assignment_geometry_fp32：full896下训练50/738烟、val15/93烟框内
没有严格FCOS网格点，P2为3/738及3/93；纸训练632/val16均有。网格已与HEAL get_points
逐值核对，float32源框/缩放匹配Samples；不是实际增强匹配、模型召回或准确率上限。
1280/1536只有几何分析，尚无导出/编译；candidate_grid_examples.png已实际查看。
大图原生896块/overlap.2/full_scale<.75消融完成：v4烟AP .186177->.392724，
纸.373012->.201219，其他4类整图结果逐项相同；COCO P85/R75仍未过，联合方案不部署。
166图2063调用/440.77秒为主机并行训练时的GPU数据，不是BPU吞吐；v4_native_tiles含逐图
块/原图SHA/预测/COCO/decision，evaluate_native_tiles.py未接生产。最终test未预览/评分。
后视mask校准ptq_masked32_cv410已1253.5814秒退出0并上板166图：HBM14123280字节，
SHA bfdf8f59865b036e5ed463b57259ad34f38e10d8b325e8f15578ffb80f3fb028；实际nash-m/1Bpu/
2U8 NV12/15F32，私有fcos-six-TR7DvGRc。任务P95 12.3288ms，AP50损失
烟.0209823/纸.0226534/叶-.00847585/石.00103135/瓶.0388788/人.00620426，仍不采用。
原32输入重建在venv OpenCV4.10全部逐值一致，再只改4个rear各27248像素；系统CV5
重建有1/128差异已拒绝（ptq_masked32/failure.json），生产/J6M亦CV4.10；原遮罩不改。
quant_info549项中仅2项阈值变化。新worker/离线报告增加预处理库版本，无像素行为改动。
首次自动评测用base702图manifest，与参考data_v5b_real_stratified不同，严格拒绝且未
执行板推理；已用正确v5b恢复完成，没有放宽身份校验，masked32_postcompile/recovery.json。
旧controller失败和空目录six_masked32_validation_failed_data_identity保留。
新validate_compiled_candidate.py显式--data，等现有编译完成后inspect/stage/val，
只做私有目录，离线板测串行锁与导航无关。O1续接normalized_o1_postcompile_v2等待；
参考必须six_hardware_preprocess_validation+data_v5b_real_stratified（SHA a21c90fe...），
虽然base目录val JSON相同，也不能拿不同manifest复用。不再开旧finish_focus/test服务。
偏置作业原ptq_bias8_norm32因全图逐层243秒/约18h超过原12h限制，验证后按来源PID
TERM替换，1830.20秒退出143，replacement_reason.json。SDK磁盘源码未改。
ORT fetch-only实际4层逐值相同但无提速，不采用。依赖prefix4代表层逐值同，前3层2输入
实际校正全部参数同，但ptq_bias8_prefix长跑到20/274报corrupted size vs. prev_size，
1846.5274秒退出134、无HBM/worker已退出；不是上板故障、超时或已证实SDK缺陷。
旧bias8_postcompile_v2已因134退出failed；不能把它当仍等待或有模型。
新IsolatedBiasExecutor每层启动全新Box64 Python/原ORT会话，保留同prefix/参数/输入及
SDK偏置公式/选择，父进程仍保存原float参考。前三Conv/两实际输入再次校正：3偏置非零
改变且全部参数严格同（isolated_correction/comparison.json，原13.04/隔离67.11秒），
只是有限数值检查，不是完整274层稳定性验收。输入只缓存一次，临时每层模型/输出在其
独有scratch回收，退出码/日志保留。bias_isolated_executor.py/source SHA f2a675f9...。
ptq_bias8_isolated现已真实校准，父1662357/worker1662359，unified session1465，
timeout172800，日志ptq_bias8_isolated.log；相同norm32/bias8/max/per-channel/O0，原
v1权重SHA5b9a990...，不是当前训练v8。新续接bias8_isolated_postcompile（session8759）
等待，完成后私有six_bias8_candidate/six_bias8_validation，尚无其HBM/精度结果。
O1编译原1639596/worker1639598/session49992继续，07:50约62%，不要重复启动；
后续同样只按真实process.json检查。原O2仍124失败无HBM，不恢复旧job。
07:44实读本机只有v8/v9等待/v10等待和时钟服务、板端仅工程时钟；导航/Qt/相机/录包
保持关闭、无速度/目标/初值，生产仍COCO80，未改release/current、标定、地图或录包，
无提交推送。用户自测/独立米制GT仍缺，但公开数据/训练/量化可继续，不标blocked/complete。
报告docs/reports两份FCOS文档、goal配置和进度图已更新，完整原始失败日志保留。

2026-11-08 06:51更新（FCOS目标active，本轮有真实数据/板端/训练进展）：
v6 P2已float_training_complete/12轮/5440.6438秒，服务inactive/MainPID0，最佳分数
.48154394低于v4 .48979074，不采用P2。末轮烟.22347/纸.20853/瓶.68272。
v7已由原队列实际启动：训练1646215/服务1624645，数据data_v7_salsa，原结构/legacy裁剪/
中心监督0；v7_command.json选v4 epoch8源SHA3ef68bec...，初始化SHA
 d4e38a7936396eeb1c09ac9bccbefe9358e348f281b8756b54f816b3154bb50b。
06:40第1轮固定val烟.1263/纸.2032，外部域烟1.0不能当总体达标；后续真实轮次看run/epochs。
v8/v9等待服务1635156/1638415保持，新增v10等待服务1645843，未并发开第二个优化器。
ptq_balanced128已完成2304.423秒/退出0，HBM14123536字节，SHA
52285d8af8917a3271dbc2b1198dc596f71a6bc9f15d1c78172e5c17aa37959e，实读1Bpu/2U8 NV12/
15F32，私有板端fcos-six-A6mn2MZF，stage显式preprocess_workers4。相同166val实测
任务P95 12.3228ms，AP50损失烟.01169/纸.03223/叶-.00848/石.05466/瓶.02949/人.00367，
仍不采用；six_balanced128_validation/comparison.json有证据。原norm32亦未全类达标。
旧compile_int8_o2已7200.0028秒真实退出124，1620412/14/15均消失，无HBM；timeout_note
保留说明，不是SDK正确性失败/板端加载结果。未重启同作业。normalized O1仍活跃，
worker1639598/父1639596，session49992/timeout28800；日志compile_normalized_o1.log。
新ptq_bias8_norm32已实际校准：worker1647931/父1647916、session78590、timeout43200，
日志ptq_bias8_norm32.log。保留norm32原图/权重/32输入顺序/max/per-channel/O0，仅legacy
bias_sample8/bias_metric=mse；实际SDK日志确认weight.bias_correction(num_sample8,mse)。
首8输入为outdoor_leaf四路各2份，原图不变；PTQ偏置校正不是QAT，尚无HBM/精度结论。
06:51已实际进入bias correction 0/274节点阶段，worker RSS约19.5GB；这是主机编译阶段内存，
不是板端推理内存。后续继续先看该PID/进度/真实process.json，不因观察超时重启。
后续完成后inspect/stage用ptq_hardware_preprocess/export，再严格reuse其166图参考。
新数据data_v10_taco_hard_crops已审核并可训：1389图2304框，manifest SHA
28b3caa50d87676345e3dbc2cb7719d327bb4d30f67930cac8a2714459649b2e。
从原TACO训练117张图派生142裁剪（不是新独立场景），含91无已知任务正目标的反例，另
65继承框=15烟/13纸/37瓶。原作者非目标16类定额/每父图最多2，排除与Unlabeled litter框
相交候选；163提案11页全视觉审查，20材质/边界/非饮料瓶/模糊排除+1新重复排除。
SHA及D4双哈希对全部原图比较，无命中旧图；不能证明物理场景独立。固定4个评估JSON字节不变。
proposal_train/duplicate_audit/training_review及生成/定稿源码快照随数据；实际CUDA正反向
hard_crops_training_smoke.json通过。另新目录独立重新生成：8元数据SHA+163JPEG一致，
hard_crop_reproduction.json，Pillow10.4/NumPy1.24.4/JPEG6.2环境随包，不是模型精度验收。
prepare_taco_hard_crops.py包含准备/去重/审核定稿；docs/reports/FCOS_DATA_REVIEW_20261108.md
有经过核对的复现命令。原瓶类映射含Other plastic bottle比矿泉水瓶宽，新裁剪未强化非饮料瓶；
原基线/评估标签未改。v10等v9正常完成后仅换数据，继承胜出权重的结构/裁剪/中心监督，
12轮/1200样本/LR.0001，选择写v10_command.json。continue_salsa_training新支持显式epoch/
samples/lr及中心监督缺省继承，并在新作业初始化存实际载入launcher源字节；旧等待作业配方不变。
另检验输出100->300容量：v4同前向原100框为严格前缀；COCOeval per-class maxDet100复核
烟AP .1861766->.1861723、纸.3730119不变，重点P85/R75均未过，无收益，不改运行默认100。
v4_decode_capacity/comparison和coco_100/300证据；其CPU时间是主机数据，不是J6M。
新增evaluate_decode_capacity.py仅离线val；最终test未预览、评分或入训，重复检查只用身份。
导航/Qt/相机/录包保持关闭、无运动/目标/初值，生产仍COCO80，六类仅私有候选；标定/地图/
release/current不改，无提交推送。本条取代下方P2仍运行/O2仍运行/128校准未测等旧状态。

2026-11-08 06:14补充：compile_normalized_o1已从ptq_hardware_preprocess量化BC实际启动，
输出同名目录，unified session49992，timeout28800，日志compile_normalized_o1.log；
recompile_bc.py新增可配置--timeout，旧O2在运行的7200秒限制未被更改，待其真实结果。
CPU预处理并行已实现：scripts/bev_fcos_worker.py读取deployment.preprocess_workers，默认1；
仅JPEG解码/resize/NV12可并行，BPU会话/缓冲始终主线程串行且原相机顺序。新增prepared_wait_ms，
image_pipeline_ms包含准备后等待，不可相加当整组时间。生产COCO默认保持1，没有切换。
同归一化HBM32组保存四视图1/4线程实测6.498->7.933组/s，整组P95 166.603->142.317ms；
128张的类别/框/置信度全相等，pipeline_preprocess4/comparison.json逐组证据及两份benchmark
保存真实检测框。私有4线程配置pipeline_preprocess4/candidate_profile.json；后续stage工具
--preprocess-workers 4显式指定，缺省1。此性能为保存图/独立板端JPEG协议，不是实车采集到地图。
center负例监督另完成P2结构实际CUDA反传，center_negative_p2_smoke.json，五层strides4..64，
66836网格点/360中心点，损失梯度有限。默认0与旧源码实际梯度完全一致的证据继续有效。
06:12实读P2完成9轮仍在训，v7/v8/v9等待服务分别1624645/1635156/1638415；没有其他优化器。
主机仅4个fcos训练/等待服务及j6m-b-clock；板端除系统服务外仅工程时钟，导航/相机/Qt/录包未开。
其余06:03状态保持，最终test仍未消费、目标active、未提交推送。

2026-11-08 06:03更新（FCOS goal仍active，取代下方旧编译/数据状态）：
ptq_sensitive16已完成1189.02秒/退出0，1Bpu，HBM SHA e12180d9...；166固定val实际
任务P95 16.158ms，AP50损失烟.01750/纸.04084/石.07873/瓶.03253，未改善且超时，不采用。
其日志可选BC逐层余弦诊断因缺固定名optimized_float参考图提前返回，已记录diagnostic_note，
没有隐藏或宣称诊断通过；实际HBM编译与独立板端166图对照均完成。
ptq_hardware_preprocess已1063.76秒/退出0；同v1权重/32校准，仅将开头归一化交编译器。
normalized ONNX SHA a0fd7e18...，3输入45输出证明new(normalize(raw))==old(raw)，max0，
两图输入值域不同。HBM SHA98eb90487e68389a5b5a52a0b4b75e9eabcd7157d2a8e7aa24f90673a8c9218c，
实际1Bpu/2U8 NV12/15F32；私有板端fcos-six-dtK39foz，six_hardware_preprocess_candidate。
新图独立166图浮点/BPU验证完成：任务P95 12.3573ms，损失烟.02130/纸.02267/叶-.00848/
石.00103/瓶.04114/人.00620；仍未全类<=.02，不选生产。profile记录normalized浮点输入，
实际HBM仍原NV12，禁止重复归一化。首次生成input_source旧键由SDK NV12默认pyramid解析，
实际HBM语义已确认；原作业配置保留，未来生成器已修正新键，input_source_note有证据。
ptq_balanced128正在校准/编译：worker1637973/父1637970，unified session55919，
timeout28800，日志validation/fcos_focus_20261108/ptq_balanced128.log；128图=96训练正例
(含20 SWiM3纸图)+16 SALSA反例+原16室外视图，仅换校准输入，图/权重/max/per-channel/O0不变。
后续inspect/stage用ptq_hardware_preprocess/export；对同图可严格reuse其166图浮点参考。
O2旧作业1620415/父1620412仍在运行，7200秒超时约06:26；05:59约17%，勿因观察超时重复启动。
P2训练1627130/服务1609338仍运行，05:59已7轮，尚未改善最佳；v7原队列1624645继续等待。
SWiM3作者源commit1573cfe54241e6ee68590c68d9a26ba5d085f47d，当前3类与根10类不一致，
仅使用Old_version class5。253训练导出，全部D4去重对1624参考，13旧近重复+4新重复排除。
权威审计swim3_review_exact/audit.json；全部15页236图已视觉审查，22网络素材/水印等排除，
按重复场景族限额后选86图276作者纸屑框。日期族/文件名/感知哈希不证明物理场景独立，
不以SWiM3预留视图作独立验收。数据data_v8_swim3=1247图2239框，manifest
672495b91a6c5160f9834dcf0834b76ddb120f43d2e5e0a3716b791b329d56be，四份评估JSON逐字节不变，
真实CUDA正反向通过swim3_training_smoke.json。新paper服务1635156等v7正常结束后12轮v8。
continue_salsa_training.py新增显式队列参数，默认v7配方不变；实际v8选择会写v8_command.json。
重新检索CigWasteNet与旧runtime/fcos_focus_20261108/cigwastenet完全同源/同commit，12预览SHA
全部相同，不再重复追加，review_decision.json已记录；此来源v2曾试过未改善。
v1验证错误分解：93烟头60个短边<8px，纸仅16GT，37FP@.4；v1_validation_errors有逐图证据。
新v4整图/四裁剪验证完成，烟AP .1861->.3784、纸.3730->.3601；仍未达标。v1和v4跨类别NMS
离线比较均损伤其他类，不采用。新可选known-center-negative-fraction .5仅补已标中心区域
未知竞争类负例，默认0损失/梯度与旧源逐值相同；实际CUDA中心mask/负梯度方向/空图/回归/
中心度/反传通过center_negative_training_smoke.json。是训练假设，不是新真值或实测精度。
center服务1638415等v8正常完成，再以同v8数据做v9单独监督实验；v6/v7/v8仍默认0。
四个训练服务中仅P2有优化器，其余等前置作业；勿并发开新训练或恢复旧finish/test任务。
独立本车米制GT/类别实物确认仍缺，最终test封存。导航/Qt/相机/录包继续关闭，无动作。
生产仍原COCO80，所有六类为私有候选，未改release/current、标定、地图，未提交推送。
最新数字见docs/reports两份FCOS报告、progress_latest及各comparison.json；旧pending表述已过时。

2026-11-08 05:02更新（FCOS goal仍active，优先于以下旧训练/编译状态）：
v5已正常完成12轮3971.512秒，未超过v4 best，服务inactive/MainPID0；固定test仍未开。
P2已实际开始：父服务1609338、训练1627130，train_v6_p2_real，第1轮有真实梯度，
CUDA峰值约5.74GB。v6_command.json选v4 epoch8/SHA3ef68bec...，P2初始化SHA
af1cc5da214dd3b045f8c3c779cad23d24b7963b6547d5a90ca588018c8ade1a；同v5数据/裁剪/
采样/损失/优化器，仅改结构。不要重复启动或恢复旧finish_focus（会过早消费test）。
新SALSA原始作者标注固定commit b1ca74431fe7c7db8b71378f2deac14773648f58，排除
TACO派生文件，取得95烟头图325框，固定63train/15val/17test；仅审查训练图，7张
电子烟/包装或模糊存疑排除，保留56图209原框。另100候选纸类训练图134框，视觉审查
后9图10纸屑框、63图纸盒/杯等反例，28存疑排除。5反例图同时有烟头正框，合并新增
123图219框、58张纯负图；data_v7_salsa总1161图1963框，manifest SHA
454dbf132dccb1a39060ca175ef633546166c21f97408be94191f343b7afd418。
原4份val/test JSON逐字节不变，2批新增正/负样本实际target/loss/CUDA反传通过
salsa_training_smoke.json。训练框来自作者，筛选是Codex视觉类别审查，不能冒充独立
人工实车真值；新SALSA留出宽泛类别未另审，不用于任务精度宣称。审查记录分别在
salsa_review、salsa_paper_review；docs/reports/FCOS_DATA_REVIEW_20261108.md有详情。
autolabor-fcos-salsa-train.service父1624645等待P2正常完成，再按固定val/其他四类floor
选结构/权重，用同配方训练v7；不要并发再开训练。新采集188实车图仍无标签/米制GT，
不能从公开数据或投影值补真值；ISX曝光时钟尚未验证，不能称47组曝光同步。
ptq_head16已编译成功，私有HBM SHA5ce95fc4...，实际1Bpu节点；166val任务P95
20.776ms、纸/石/瓶AP损失.04909/.05118/.03076，不采用；原INT8基线13.126ms保留。
ptq_search8也完成1871.005秒退出0，1Bpu，HBM SHA
d4480408ed858fe2d46b281b27eb01c69a999ef7d636f0163170082707e5f795，私有板端
/map/conbine_navigation/fcos-six-r4DNzIHO；工具选max-percentile .99995/per-channel。
同166val精度损失烟.02791/纸.06870/叶.03360/石0/瓶.01789/人.00121，任务P95
13.208ms；改善石瓶但重点类更差，仍不选生产。三组COCOeval复核基线AP一致。
下一组ptq_sensitive16正在实际校准：父1626484/worker1626487、unified session8642、
timeout28800，仅原报告cos<.8的4个backbone project Conv(block5/8/10/12)输入/权重/
输出16位，其余原max/per-channel/O0；待实际编译/分工/166val，不能假定成功或改善。
compile_int8_o2仍运行，父1620412/worker1620415、session61981、timeout7200；05:00约14%，
日志validation/fcos_focus_20261108/compile_int8_o2.log，必须先查PID/process再操作。
CPU fcos_decode改为精确稳定topK局部分区排序，120边界/等分案例及6 HEAL参考通过；
J6M原INT8实际166张输出旧/新严格相等、AP完全相同，同轮交替CPU解码中位5.733→4.476ms、
P95 9.229→7.798ms。证据decoder_optimization含旧源码SHA及board_comparison。
32保存四视图连续协议实测6.277Hz/整组调用P95 165.953ms，只支持保存输入吞吐结论；
不是曝光同步或采集至地图延迟。原六类ground_objects白名单实际供bev_cleaner读取，
scene_ground_objects保留行人显示，person不进入清扫列表。原后视车体像素mask保留。
板端/map曾上传满，核对主机对应字节后仅删除两次评测临时NV12共278MB，主机源保留；
新evaluate_bpu_saved通过SSH stdin逐帧传输/校验，支持严格同身份reuse-reference，
不再板端存整套输入。statvfs根用户剩约275MB而非特权可用0，后续避免大文件缓存，
不清理无关数据。board_scratch_cleanup_0424.json有证据，失败首轮亦有failure.json。
最新报告docs/reports/FCOS_BPU_VALIDATION_20261108.md，进度图可由summarize_experiments.py
重建。导航/Qt/相机仍关闭，本机活跃仅训练，板端仅时钟服务；无动作/录包/初值/目标。
生产selftest配置仍原COCO80，所有六类只在私有候选验证，未改release/current或标定，
没有提交推送。旧的无HBM/头16仍编译/v5仍训练表述均已过时。

2026-11-08 04:07更新（取代下方“无六类HBM/QEMU仍活跃”）：首个六类nash-m HBM已
成功生成且上J6M实测；goal仍active未达标。compile_bc_box64/process.json=0、499.755秒。
HBM为build/fcos_selftest6.hbm，14175760字节，SHA
1823d6d0d82079c982769c7493c23734d35e085a36191e6c86c644dfa5790502。
model_info.json实读1Bpu节点/2U8 NV12输入/15F32输出，分类通道6、名fcos_selftest6。
权重仍v1最佳epoch17，不是新v4/v5。源export_final及完整变换链SHA已核对。
stage_fcos_candidate.py已实际成功，候选板端/map/conbine_navigation/fcos-six-Csn2kqJi，
本机six_candidate/candidate_profile.json；仍用binding_optimized2的DNN3.15.8私有库。
六类实际导航视觉协议已跑4保存JPEG，navigation_six_interface/interface.json通过，
类顺序正确/person不清扫，单组主机往返153.49ms（非采集至地图、非持续帧率）。
166固定val相同NV12的ORT浮点/BPU对照已完成：six_bpu_validation/comparison.json。
BPU任务中位12.833/P95 13.126ms；CPU解码P95 9.615ms，输入后推理+解码P95 23.916ms。
AP50浮点->BPU：烟.1468->.1384，纸.3789->.3389，叶.9915->1，石1->.9489，
瓶.6213->.5915，人.9981->.9969。纸/石/瓶量化损失.04003/.05112/.02980超过.02，
不能称量化精度已达标；识别AP也仍远低于目标。数据是val，最终test仍未开。
新检测头16位实验ptq_head16：从同一已验证float图、同32校准图，仅135个head Conv/Relu
节点设InputType int16（Conv权重默认8），其余和O0均不变。实际worker1614690（父
oe391_run1614688/bwrap1614689），unified session82067，timeout28800；已校准/量化/
转换，04:06编译13%，日志validation/fcos_focus_20261108/ptq_head16.log。先查PID/
process.json，不要重复启动。新HBM完成后必须inspect分工并用相同166val实测精度/延迟，
不能从16位配置推定效果。staging工具仍可复用ptq_box64_resume/float_lineage.json。
QEMU原工作1584368已按核实身份TERM停止，实际process.json=143且PID消失；原因是
Box64六类路线已实际编译并板端验证，结束较慢重复任务，保存全部QEMU产物/日志；
cancellation.json记录原因，不当作SDK失败，勿恢复旧QEMU浪费重复工作。
v4已完成12轮best分数.48979074，v5实拍训练已正式运行，真worker1614303/父服务1601172，
04:06已2轮；数据1038图/1744框、初始化选择文件v5_command.json。P2父1609338仍等v5。
新增recompile_bc.py能在新目录直接重编译现有BC，支持O0/O1/O2、7200秒，不重做校准。
README/FCOS_SELFTEST已更新当前状态及测试封存，真实板端报告和可复制命令见
docs/reports/FCOS_BPU_VALIDATION_20261108.md。导航/Qt/相机仍全关，生产selftest配置
仍原COCO80；只私有候选上板，无current/release切换、无动作/录包/提交推送。

2026-11-08 03:34 goal仍active，有实质进展，导航/Qt/相机保持关闭，无动作/录包/推送。
本轮完整交接见docs/reports/FCOS_PROGRESS_20261108_0334.md，优先于下方旧状态。
v4父1584189已8轮，best选择分数.48979074>v1 .47611754；v4_snapshot_0325保留第7轮
候选(烟.1472/纸.3908/瓶.6636，其他四类floor通过)。v5服务1601172仍等v4。
新P2结构native_p2.py保留原BiFPN及P3..P6，实际12保留张量差0、224网格、新分支
真实梯度与四步训练/ONNX通过，MAC+40.12%，不是精度提高或BPU延迟结论。
P2服务现PID1609338等v5，之后用相同数据/采样/裁剪/优化器跑12轮。将从v5所有
epoch候选筛选其他四类下降<=.03的初始化；以后focus训练保存仅权重的epoch_##.pt。
六类导航视觉接口已写，可选trained_selftest6 profile；实际原COCO80四JPEG协议
通过，当前config/selftest_fcos.json仍原COCO80，未切生产/板端current。
Box64复用已优化且Resize等价修正图，官方skip_optimizer仅跳过已完成优化，32图校准/
量化/HBIR转换已完成，ptq_box64_resume/build产生quantized_model.bc(12955436B)。
首次试跑1200秒上限偏短，实际执行超时code124、原PID1606473消失，进度100%但无HBM。
不是观察超时，不能说原进程仍运行。已从BC继续、不重复校准：autolabor-fcos-bc-resume
服务1610306，真正worker1610313/父1610310，目录compile_bc_box64、timeout7200、
日志validation/fcos_focus_20261108/bc_resume.log；03:34到16%，先查实际PID/新process.json。
原QEMU1584368仍活跃，正式校准第二段27/32，timeout28800，不要重启活跃任务。
仍无六类HBM/量化精度。inspect_hbm.py已在匹配环境检查官方80类HBM，1Bpu节点。
HBM产出后用inspect_hbm、stage_fcos_candidate、evaluate_bpu_saved及verify_navigation_fcos_interface
做实际六类验证；工具/具体输入/库/来源链见上述报告，别自动改生产配置。
47组188本车图原BG01明确未曝光同步；timing_calibration_v2.json恢复了原时间与T/K，
ISX计数无验证epoch，ZED有SDK时间但未独立验证。前视到BEV快照差中位367.719ms/
P95 416.015ms，非到地图延迟；300ms目标未达证据不足。空标注/米制表已备在
vehicle_annotation_kit；物料身份/独立标签/真实XY仍缺。室内留出，室外叶/水用过PTQ。

2026-11-08 02:46 数据分组补正：第一次data_v5_real的43张新增外部val没有烟头正例，
在v1_road_validation.json验证后发现；该版保留但不用于后续v5训练。修改prepare_road_focus.py
保留原全部验证块，再额外留出一个cigarette连续块，不把已看过的val移回train。
新data_v5b_real_stratified为1038训练图1744框，新增156图/烟头50纸42瓶38框；补充val
69图（CLICK19+Road50），共23烟头/36纸/12瓶框；原val166/test122及外部test74字节
不变，旧62外部val图全保留，split_check.json通过。continue_road_training.py已改选b版，
仅重启尚在等待的autolabor-fcos-road-train.service，当前PID1601172；没有打断v4训练。
v4实际第1轮继续，v3已完成状态保持；v5尚未开始训练。新v1_road_b_validation对69图
跑full/tiles（仅val），正在/即将完成，输出validation/fcos_focus_20261108/。
QEMU校准正式batch8于02:42再次Resize失败后自动退batch1，已实际1/32、每图约42秒；
主进程1584368仍活跃，无HBM。下次先查实际PID/process.json/日志，不要重启该活跃任务。
resize_scales2候选已实际batch2通过，可供后续新权重导出避免此错误；当前任务原图不动。
其余板端60输出差0、反量化性能改善、32未标注原始照片、生产和车辆全部关闭状态保持。

2026-11-08 02:42 goal仍active且未达标，本续轮有实际数据/板端/量化进展。v3纯实拍
12轮已正常完成（3891.802秒），所有轮均未超v1，best仍初始化候选；原服务inactive。
v4裁剪对照已由autolabor-fcos-crop-ablation.service实际启动，父PID1584189，子train_native
命令含--legacy-crops，输出runtime/fcos_goal_20261108/train_v4_legacy_crops。不要重复启动。
新autolabor-fcos-road-train.service/PID1599100等待v4成功后跑v5，脚本continue_road_training.py。
从v1/v3best/v4best中按验证分数及其他四类降<=.03选初始化，记录v5_command.json，12轮/
1200图/lr.0001，输出train_v5_road_real；不会开最终测试或部署模型。原固定测试继续保留。
已下载Road Garbage原完整324图/VOC，包SHA044bfadc6620936b03ca3883d04e41dcf52c1f1435358382816d6b0e052e9140。
新prepare_road_focus.py产生data_v5_real：排除cigaux+原重复/近似留出后1042训练图1760框，
新增160图，烟头66/纸屑42/瓶38框；原166val/122test JSON逐字节不变，外部val62/test74，
含CLICK原19+19。原Road test未用于训练，原train按连续命名块分20%补充val；像素去重
不等于物理场景/实物独立。新四种正负样本实际target/loss/反传通过，road_data_smoke.json。
另从HF作者CC0路面照片仓库固定commit c8f70e305dfaaafcdb338df109d3487f57921ece抽32图，
real_cigarette_photos/manifest.json、contact.jpg完整；归档397图，Range约213MB，逐成员
CRC/SHA核查，未验证完整2.6GB归档SHA。没有标注，保持unlabeled/training_eligible=false。
新surround/fcos_tensor.py用真实metadata映射2NV12输入/15输出、6或80类、NCHW/NHWC。
四项打乱张量/输入的数值测试通过。J6M私有fcos-binding目录离线跑官方80类HBM，旧接口
与新DNN3.15.8 generic接口四原图60输出完全相同；未测6类HBM。共享tensor_executor.cpp
新增S32连续行快路径与dequantize_row.h，保留原stride/量化/有限检查及默认3.14.5版本；
bundle.py和board_reference_check.py补上传头文件依赖。200060标量边界/溢出比较通过，
优化版实际60输出再次差0。binding_baseline2与binding_optimized2各12次：generic输出处理
中位10.538->2.744ms/P95 10.975->3.188ms；后者设备提交等待P95 4.531ms。小样本、官方
80类基线，不能称6类性能验收。baseline2的source_sha字段曾因变量重用误记JPEG，原证据
不改，source_hash_correction.json给出HEAD C++更正；后续脚本已修正。首次baseline缺板端
cv2、首次optimized记录变量错误均终止，日志保留；改为主机转换保存JPEG到NV12再送板端。
QEMU原PTQ主进程1584368仍在运行（timeout28800s），02:37已完成第一段数据forward，
02:38开始正式max/per_channel校准，日志在ptq_qemu_headless_compile.log，不要因日志慢重启。
还没有6类HBM。新rewrite_resize_scales.py另存候选resize_scales2，把24个已核对的2倍
空间Resize的固定sizes改为scales[1,1,2,2]，避免后续校准改batch导致ORT双线性错误；
三图45输出差0、实际batch2比逐图最大差.000032425。原图/活跃转换/SDK源码未改。
v1额外外部62图验证（非test）正在evaluate_focus，输出v1_road_validation.json；该脚本
新报告标签/manifest SHA和分来源指标，不能把CLICK和同一蓝地板Road混成独立实车验收。
导航/Qt/相机仍关闭，无运动/目标/初值/清扫/录包；仅私有BPU离线测试，没有生产release/
current切换、无提交推送。当前目标缺真实物料确认/本车标注/米制真值，独立开发仍有进展。

2026-11-08 02:12 goal续轮有实质进展，目标仍active未达标。v3纯实拍训练仍在运行
（autolabor-fcos-real-train，原PID1578719），已到第6轮，尚未超v1。新增--legacy-crops，
4次反传检查通过；autolabor-fcos-crop-ablation.service（PID1584189）已等待v3成功后从同一
v1权重跑v4，仅裁剪回原40%方式，输出runtime/fcos_goal_20261108/train_v4_legacy_crops。
该队列不打开测试集、不导出/部署生产模型。以后新训练存源码快照、主要版本/TF32配置。
官方pycocotools COCOeval复核v1，重点AP50与原.14684468/.37902346一致；阈值曲线无同时
P>=.85且R>=.75的点。工具audit_operating_points.py及v1_coco_operating.json为证据，
只允许val选阈值，测试仍保留。实际6类效果还差，不称优化已成功。
已准备私有ONNX PTQ环境 tools/fcos_selftest/oe391_run.py/oe391_entry.py，实际import版本
hmct2.8.4/tcui3.5.16/hbdk4.11.11/onnx1.15/ORT1.19/numpy1.23/torch2.6CPU；原SDK不改，
PyTorch插件/QAT未运行。32校准输入含16原公开train+16本车室外叶/水记录，室内整组保留；
路径runtime/fcos_goal_20261108/ptq_baseline/job.json，原值YUV float32 NCHW npy。
Box64 ptq_baseline在optimize时报heap错误134，固定实测15输出尺寸ptq_static仍134，
减少CAPI预载的ptq_box64_minimal亦134；均终止并保留日志，原因未定，无HBM。
QEMU首试ptq_qemu在import cv2缺libGL退出，已仅在私有ptq/site安装4.6.0.66-headless。
当前QEMU实际任务ptq_qemu_headless已通过float图优化并进入32图校准，启动主工作PID
1584368（qemu-x86_64，父Python launcher在同目录配置命令），unified exec session81175。
对应命令含oe391_entry.py -m horizon_tc_ui.hb_compile与ptq_qemu_headless/compile.yaml，
截止记录仍活跃；process.json仅结束后生成，须先查实际/proc或ps，不能因日志暂不动就重启。
此进程可能较慢，timeout28800秒。日志validation/fcos_focus_20261108/ptq_qemu_headless_compile.log。
固定尺寸修改数学不变，三输入45输出差0；优化后float图再与原图比三输入45输出亦差0，
证据optimized_float_equivalence.json。还没有量化模型精度、六类HBM或J6M上板结果。
J6M SSH实读在线/hobot6.1.158/aarch64，未启相机/导航/动作；旧COCO80配置保持，代码未推送。
真实物料问题的异步答复仍未收到；188本车图继续unlabeled，不当独立GT。后续可在校准任务
运行期间继续数据/裁剪/小目标尺度研究；HBM产生后须按真实IO绑定并验证BPU/CPU分工。

2026-11-08 01:26 用户明确“时间多额度多、慢慢训练优化、定目标进行”，已创建Codex长期
active goal，不设token预算（用户未给数值）。目标/config/fcos_optimization_goal.json和
docs/FCOS_OPTIMIZATION_GOAL.md：独立公开测试重点两类各AP50>=.70、val选阈值后P>=.85/
R>=.75，其他类降<=.03；BPU精度降<=.02及板端/端到端性能；独立本车识别/米制定位验收。
均为未达到的验收目标，不能写作已实测。保持导航/Qt/相机关闭、不实车控制，目标未完成。
v2已完成12轮(3879.94s)，全轮未超v1，best仍初始化候选；记录完整、不称优化成功。
已停原focus-finish等待服务，长期优化阶段先封存测试集，方案确定后再做最终测试；未开启
测试集新旧比较或新HBM部署。v2第11轮last的额外验证分块仍弱于v1；该次读取当时可变last，
没有捕获权重SHA，故只作诊断，不当作最终可复现验收。现checkpoint读取已单次读入并记录
SHA/epoch，后续evaluate_focus报告包含该证据。
小目标896全层网格覆盖：原训练479烟头有48无内部采样点，验证93中15无点；stride4理论
减到3/3，不代表新结构已经训练/提精度。暂无架构切换，先做来源消融。
01:36已启动autolabor-fcos-real-train.service，输出runtime/fcos_goal_20261108/
train_v3_real_only；从v1best，沿用v2的12轮/1200样本/batch2/lr.0001/focus，仅排除cigaux，
有效882图。新增--exclude-sources，4次新来源/六类/负例反传检查通过。不要重复启动。
原录包离线抽47组同步四路188张JPEG，路径runtime/fcos_goal_20261108/vehicle_review，
SHA校验且metadata标unlabeled/training_eligible=false。已异步问用户：室内包白碎片实物是
纸还是塑料、是否有黄烟头；未获答前不将模型结果当实景GT。未开相机/录包或任何运动。
后续并行推进数据审计、纯实拍对照、真实样本标注和J6M编译环境；实景米制GT仍待补。
v1/v2/数据/地图/标定/其他改动保留，无提交推送。本条取代下方finish自动测试/导出安排。

2026-11-08 用户要求网上找数据继续优化白纸屑/黄色烟头。v1已实际完成20轮，3846.18秒，
best为第17轮，原验证mAP50=.689301（烟头.146845/纸.379023）；export_final的96张校准图
和ONNX已完成，三图15输出最大差.00013924，但六类HBM仍未编译/上板。新下载CigWasteNet
固定commit7e633c9b...，2000图/2000个class0 OBB，未见class1且与README统计不符，按辅助
素材只选原train800图，不当作独立实景验收。CLICK Trash v2用HTTP Range取218图，成员CRC/
SHA检查通过，新增train180图（200纸团框/33同图瓶框/51无本任务正目标图），外部val/test
各19图。合并训练1682图2414框；原166验证/122测试JSON字节不变，新增SHA/pHash/dHash
留出重复检查无命中。数据runtime/fcos_focus_20261108/data，许可/来源/清单随任务保存。
修改native_float.py及train_native.py增加仅--focus启用的已知正点全类互斥监督，未知背景
仍屏蔽缺标类别；真实target/FocalLoss梯度检查及新数据/六类/负样本4次反传通过。烟头/纸
优先重采样、按目标16～48像素裁剪，Cig辅助来源图系数.2，保持896/15输出FCOS图不改。
00:28已启动独立autolabor-fcos-focus-train.service（PID1560130），从v1best续训12轮、
每轮1200图、batch2/lr.0001，输出train_v2；选择分数=.5六类mAP50+.5烟头/纸平均AP50，
保存初始候选且不使用测试集选权重。baseline.json复现原分数。autolabor-fcos-focus-finish
service（PID1560467）等待成功后自动在原测试集对比v1/v2整图及分块，写test_comparison，
再导出export_final；原focus-export等待服务已停止，勿重复启动。用systemctl/run.json/
epochs.jsonl判断实际进度，不把本记录启动状态当最终成绩。
离线v1分块对照：166验证图，烟头AP50 .1468->.3145，但conf.4精确率.2377->.1746，纸AP
.3790->.3631；其他四类原检测不变。未启用生产分块或降低阈值，等待新训练固定测试对比。
误报切图确认瓶子会被当烟头、白塑料袋会被当纸；证据validation/fcos_focus_20261108/。
导航/Qt/相机继续用户关闭状态；未发运动/目标/清扫/录包，不改地图/标定/IGO或提交推送。
生产仍原COCO80 person/bottle配置，行人始终不作垃圾。docs/FCOS_SELFTEST.md已补来源、
统计、训练/后处理命令和实测范围。本条替代下方v1仍训练状态，新一轮正在离线推进。

2026-11-07 22:52 用户提供 Downloads/dpx 的五个 COCO 包，恢复六类 FCOS 任务。
已校验原包并在 runtime/fcos_selftest_20261107/data/selftest6 私有副本合并：990 图、
2012 框，训练702/验证166/测试122；TACO合并109次重复引用、64图EXIF转正，按来源分组
及文件SHA无跨集合重复。瓶类只取塑料瓶，包内104玻璃瓶框不作正样本；行人仍非垃圾。
落叶仅30原图，FODA碎石场景集中，不能将其验证结果当实车泛化。新增prepare_dpx.py、
native_float.py、train_native.py、export_native.py；采用实际HEAL FCOS浮点模块，CPU只做
数据准备，本机GPU训练。首次FP16反传非有限，已改正式FP32；六类代表样本6次反传通过，
未知来源类别梯度掩膜检查通过。官方权重迁移只换6类分类层，原系统Python/插件未改。
独立systemd用户服务autolabor-fcos-selftest-train.service（启动PID1527194）正在20轮训练，
输出runtime/fcos_selftest_20261107/train_v1，已完成第1轮、best.pt/last.pt可读；日志和逐轮
实测在validation/fcos_selftest_dpx_20261107/training.log及train_v1/epochs.jsonl。
第一轮仍烟头/纸屑较差，不做精度达标结论；后续先查看run.json与服务状态判断是否完成，
勿重复启动。ONNX导出/校准样本工具已写，量化编译与六类HBM上板尚未完成；默认后端仍是
原官方COCO80、仅person/bottle，不能称六类BPU已经部署。导航/Qt/相机保持22:35关闭状态，
未因训练重启，未发任何运动、清扫、录包命令。原包/地图/标定/其他任务改动保留，无提交推送。
docs/FCOS_SELFTEST.md含数据表、训练/导出命令。本条取代下方六类任务暂缓和无后台训练状态。

22:59 补充：第1轮权重已导出ONNX到export_verified，三张不同来源图的15输出与CUDA
严格FP32对照通过，最大绝对差0.000457；24个仅训练集校准输入及候选compile.yaml已生成。
ARM Torch CPU前向同权重出现NaN，CUDA有限；默认TF32回归差最大.176，关闭TF32后上述
对照通过。失败和通过日志保留，未修改系统环境。autolabor-fcos-selftest-export.service
已启动等待当前训练正常完成后导出最终best.pt和96张校准输入至export_final；此为本任务
后处理，不会自动开启导航或部署。训练/后处理实际状态以systemctl与run.json为准。
六类HBM的量化编译/真实张量绑定/上板验证仍未完成，原80类BPU配置不改。

2026-11-07 22:35 用户要求关闭完整导航和相机。已正常停止 session-20261107_203315-2，
板端 guardian returncode=0；Qt/导航及识别服务、BEV、四路采集均 inactive/MainPID0。
四路退出时恢复的旧 j6m-b-camera-sender 已再停止，camera-link 保持停止；两端无相关
导航/采集进程，11583/11587/17441/17442/18882～18885 无监听。本机 ZED 与 J6M ISX
相机锁均实测取得后释放。两项录包和独立建图均停止；手机语音与时钟服务未操作。
当前完整导航、Qt 和四路相机采集关闭，软件停止不代表相机断电；不自动重启。
证据 validation/full_shutdown_20261107/。地图、原录包、模型和配置保留，未提交推送。
本条替代下方导航/Qt/相机仍运行的状态；默认 CPU IGO 和底盘暂不控制偏好保持。

2026-11-07 用户要求用Downloads/Heal-main (1).zip的FCOS+BPU接入完整导航，随后限定
烟头/纸屑/落叶/碎石/瓶子/行人六类，行人不作为垃圾。已按源码修复FCOS解码为位置top-K、
ReLU距离及sqrt(cls*centerness)，4组原HEAL Torch对照通过；原官方COCO80 HBM SHA
1daacc7d...在J6M BPU常驻，config/bev_detector.json默认fcos_selftest_bpu，实际服务1355522，
四路约3.4fps，单图vendor推理4.2～4.6ms。当前只输出person/bottle，清扫候选只含bottle；
这不是六类已训练模型。原YOLO保留，识别服务单独切换，live985794/Qt/相机未重启。
源码0.14.0私有副本runtime/fcos_selftest_20261107，已生成fcos_selftest6训练配置但未训练。
用户明确“你告诉我需要什么数据集，我下载标注好的数据然后发给你，现在可以先不做”，
已停止本轮TACO/岩石下载进程1360529/1375239，保留部分文件；PennFudan完整包及官方浮点
权重已下载校验。无后台训练/量化/编译。落叶Roboflow下载需登录401；石块挖掘数据视觉尺度
偏大，不当作小碎石已适配。TACO部分JPEG需EXIF转正，尺寸不符项目前记失败，后续转换处理。
docs/FCOS_SELFTEST.md列数据需求、当前接口和实际限制；validation/fcos_selftest_20261107/
含原包哈希、Torch对照、BPU实采探测、下载日志及user_pause.json。用户暂缓要求保持，
等待其提供标注数据再继续。六类完整模型、量化精度和垃圾定位误差均未验收。
本轮未发初值/目标/速度/清扫start/录包，底盘禁用保持，未改地图/标定/其他IGO实验或提交推送。



2026-11-07 21:40 用户决定“保留实验版本，还是使用j6的cpu吧”。已确认板端move_base350976
实读igo_local_planner/IGOLocalPlannerROS，加载原libigo_local_planner.so，无DNN/HBRT/UCP推理库；
默认config/conbine_live.json保持igo，生产core.cpp哈希未变，全局CoverageGlobalPlanner保持。
不需要重启/切换实际导航。停止本轮剩余opt2编译（原910351，SIGTERM/退出143）及自动对照
compare_remaining（原1241237）；本机相关实验进程已无，板端两个独立实验目录无experiment进程。
两个HBM、全部源码/编译中间产物/日志/结果保留，清单
validation/igo_bpu_fused_20261107/cpu_selection_and_retention.json，live/停止证据同目录。
时间批量版主结果仍CPU24.924/BPU100.756ms；停止前展开版也已完成原始测试及profiling，
仅补做已有数据的汇总，CPU24.619/BPU129.102ms，独立目录igo_bpu_fused_unrolled_20261107。
严格零速换向oracle第18组差异仍保留，不据最终控制相同声称完全数值等价。opt2没产出HBM，
退出143系用户CPU选择后主动停止，不是编译失败根因。README/docs已记录选择，BPU不自动续跑。
实际Qt/导航/相机及并行Qwen/手机功能未重启、未修改；本轮未发目标/初值/速度/清扫/录包，
速度发布者实读为空，底盘暂不控制要求保持。未提交推送；本条替代本线程“等待剩余编译/自动对照”。

2026-11-07 21:35 IGO 21步融合已有实测，不再是仅编译等待：时间批量化batch_time在
21:28:42生成HBM、进程返回0（3914.08秒），21:29 J6M自动流程completed。模型9070496字节，
SHA256 0bf397114382a4eebe142451dfbeec9f03816259f0aa7f049509e70489ac6b17，单BPU子图、
模型CPU节点耗时0；核心均8.988ms、工具模型均9.286ms；87对实际优化完整求解中位
CPU24.924ms/BPU100.756ms，P95 34.518/110.613ms。比旧分步302.746ms改善，但仍慢于CPU，
未接入生产。33录包快照+8合成×3种子123对可行性/最终控制/复核轨迹全一致；24组随机审计
运动学约束通过，严格原始oracle第18组近零速换向位置差.035723m仍失败，诊断同零规范通过，
不放宽阈值或称实车验收。原CPU车体/未知/扫掠/制动及最终double复核保持，core.cpp未改。
主证据validation/igo_bpu_fused_20261107/，summary、profile、completion_verified及PNG已保存；
docs/IGO_BPU_FUSED.md已更新。另两个已运行的编译compiled_box64和compiled_box64_opt2保留；
compare_remaining.py等待它们成功后在独立sibling目录igo_bpu_fused_unrolled_20261107及
igo_bpu_fused_opt2_20261107跑同样测试，绝不覆盖主报告，状态remaining_comparison_state.json。
用户询问网络类似情况，已查官方论坛13254（100%后无HBM被杀，作者扩大swap解决）及13596
（12小时未输出）；不认定同根因、不修改swap/SDK。此次完成判据是HBM+退出码0+J6M加载/推理。
本轮未启动/重启导航、Qt/相机或发送目标/速度/初值/清扫/录包，未提交推送；其他会话运行状态
以其最新记录为准，不能覆盖并行手机语音/Qwen开发。用户底盘暂不控制的要求继续。

2026-11-07 用户反馈同Wi-Fi手机网页超时。发现wlan0 .1.117/24与eth1 .1.50/24同网段，
主表优先eth1导致向同网手机回复走错网口。已通过nmcli device modify在线添加table117的
192.168.1.0/24->wlan0路由、priority11117 from192.168.1.117 to192.168.1.0/24规则，并保存至
SR800D-64DDAC-5G连接配置；无网络重连。J6M .10.100经.1.100/wlan0和雷达.1.112/eth1路由
前后逐项一致，原J6M临时路由仍保留。该规则绑定当前Wi-Fi源IP，DHCP改变后需同步调整。
本机HTTP18889/可信HTTPS18888均200，板端HTTP访问200；用户先反馈仍超时，随后21:26实读
192.168.1.235 GET /及两次/phone-ca.crt均200，已告知继续手机安装CA及扫码。手机IP尚未由
用户确认，不能据此声称安卓HTTPS/麦克风通过。证据validation/mobile_voice_connectivity_20261107/。
mobile服务1121275和live985794连续，Qt/相机/导航未重启；未发目标、速度、清扫或开启录包，
未改算法/地图/标定/其他IGO实验，未提交推送。说明docs/MOBILE_VOICE_NAVIGATION.md已更新。

2026-11-07 21:10 用户要求安卓手机发送语音到导航，并选择同局域网免APK网页App。
已新增手机PWA（src/sweeper_mcp/mobile）、HTTPS网关scripts/mobile_voice_server.py、
独立上传Whisper worker及启停/证书脚本。手机WebM/Opus/MP4音频在本机解码为16k单声道，
Whisper medium文字经原/sweeper_ai/submit_text MANUAL入口交给Qwen；不使用云语音，不需要本机麦克风。
语义解析/AI控制沿用Qt，没有新运动门；手机只可开启原parse开关、发送指令、取消自身AI请求。
局域网接口用专用连接码（仅此新网络入口），Qt令牌不发手机；HTTPS18888，HTTP18889只发说明/证书。
证书/私钥/连接码在runtime/mobile_voice（忽略Git），桌面“手机语音导航”有连接说明、CA和二维码；
当前Wi-Fi入口http://192.168.1.117:18889，先安装CA再扫专用二维码；Android实机待用户同网验证。
手机只录音后发送，最多30秒；放弃/离开页面丢弃录音，音频临时文件解码后删除，不自动录包；
离线不缓存重发，重复请求ID不重复提交，转录中取消不提交迟到文本。录音权限由手机浏览器提示。
已无导航重启地启动autolabor-mobile-voice.service（PartOf现有live），新完整导航也会带起可选子进程；
python3 scripts/mobile_voice.py start/stop/restart/status用于单独管理，换Wi-Fi后restart更新IP证书和桌面二维码。
当前原session-20261107_203315-2继续，Qt/四路/雷达/CPU IGO保持，motion/chassis=false、parse=true、
control=false，未发目标/初值/速度/清扫start，未录包。ASR预热READY、AI查询SUCCEEDED，速度发布者为空。
6项传输/调度测试通过；Firefox136窄窗口450px无横向溢出，模拟麦克风开始/放弃不上传、SW注册通过。
已有中文合成录音转WebM经真实LAN HTTPS（CA校验）上传，识别“检查机器人状态和定位状态”，
Qwen真实查询成功；预热后ASR3.08s、完整18.28s。未预热首段空转录已留证，新增现有方式的静音预热后通过。
真实手机麦克风/安卓证书安装/桌面入口尚未实测；证据validation/mobile_voice_20261107/，说明
docs/MOBILE_VOICE_NAVIGATION.md。未改地图、标定、BPU实验或固定current，未提交推送。

2026-11-07 20:37 用户要求本机Qwen 8B替换完整导航语义理解，随后明确固定分类输出供导航使用。
已复用/home/slam/huawei-mrag-runtime-20261007/models/Qwen3-VL-8B-original-single-r5-local-retry1
及该目录env（Python3.12/Torch2.3.1/Transformers4.57.6），独立文字推理服务监听127.0.0.1:18886；
FP16 CUDA，权重未改、不下载、不调用云端、不是J6M BPU推理。Qwen仅输出15个已有工具的
JSON有序计划，6类任务；原参数验证/区域目录/返回点/授权机制复用，口语移动动词及厘米换算已补齐，
未指定朝向不填0。结果直接用ROS回执，不再二次LLM自由总结；未知动作/缺信息返回待补充。
BEV工具改接当前/bev_cleaner/start、cancel、status，按真实round_id监督，PARTIAL/FAILED不续下一步；
保留轨迹经过与拾取验证的区别。local_qwen为新完整导航默认，原云端客户端仍兼容其他入口。
新增独立runtime/qwen_devel并接入PYTHONPATH避免导入旧工作区，Qt auto_pose_devel已重新构建，
按钮改“解析导航指令”。docs/LOCAL_QWEN_NAVIGATION.md、README及配置/验证脚本已更新。
8条真实Qwen测试全部通过，9.12～16.37s/平均12.07s；真实模型+模拟工具顺序执行成功。
原回归126项、新接口5项及最终针对性57项通过（部分重叠不累加）。证据validation/qwen_navigation_20261107/；
初版错误补零朝向及测试仅接受区域名不接受UUID的问题保留原始证据，v2为最终通过结果。
已重启完整导航session-20261107_203315-2，继续--no-chassis与原8月29日图/IGO。
Qwen及sweeper_ai随会话运行，当前model ready、Qt会话心跳正常、parse=true/control=false/voice=false，
文字查询实际SUCCEEDED，连续任务实际PREVIEW且无STEP/无新导航goal；两次14.45/14.56s。
当前实读定位LOCALIZED（Qt自动匹配入口在会话中被触发），底盘接口仍false，无cmd_vel/cmd_vel_safe发布；
本次验证只做查询与预览，未启动实车清扫。ASR worker未找到可用物理麦克风，文字输入可用。
导航/Qt/相机继续运行、无录包；未更改原地图、标定、固定current或其他IGO BPU实验，未提交推送。
本条更新运行状态，不取代下方另一并行IGO BPU编译实验的记录。


2026-11-07 20:30 用户要求21步预测与代价合成一次BPU任务。新增完整展开及时间批量化
batch_time图，48候选/21步/10结点，单次调用返回全部轨迹和代价；原CPU完整车体/未知/
制动段检查及最终双精度复核保留，生产core.cpp未改，底盘禁用要求保持。24组1152轨迹
的三种图布局数学执行逐位一致；原严格双精度oracle有1组曲线零速换向边界超阈值
（约3.57cm），统一零值规范的诊断oracle全过，不放宽阈值或据此启用实车控制。
原QEMU完整图编译过慢，已终止两项重复编译留证；私有Box64 v0.4.4编译器运行方式
已用小代价模型在J6M通过7组验证，未改系统解释器/SDK。完整图compiled_box64(opt0)、
compiled_box64_opt2、compiled_time仍编译中，尚无本轮HBM或性能结果。
validation/igo_bpu_fused_20261107/finish_when_ready.py正在等待首个成功HBM，随后在
独立板端目录/map/conbine_navigation/igo-batch-ttMtdtCt执行24组数值检查及41输入×3种子
对照、profiling、生成summary；不连接ROS/不发运动命令。pipeline_state.json为实际阶段。
当前会话session-20261107_175848-2继续CPU IGO、motion/chassis关闭；未重启Qt/相机、
未发目标/初值/速度/清扫start/录包，未提交推送。说明docs/IGO_BPU_FUSED.md。
这是进行中记录，不得称21步BPU加速完成或已部署生产导航。

2026-11-07 19:13 用户要求推进 IGO 批量预测/参考代价 BPU 并保留车体约束，随后提供
Downloads/Heal-main (1).zip。已完成独立板端实验 tools/igo_bpu/batch/，未改生产 core.cpp。
J6M 原 C++ 与 BPU 分步模型在33录包快照+8合成场景、各3种子上可行性及最终v/omega一致；
12组起点外廓碰撞立即返回，其余87次完整求解CPU P50 25.42/P95 34.48ms，BPU分步版
P50 302.75/P95 312.98ms，未提速，未接入生产。48候选单积分步模型实际单BPU子图、模型
CPU节点0；BPU核心均值1.017ms/工具平均1.205ms，每次完整优化168次提交。F32近零换向
曾出现偏差，离线预测状态在步间将|v/omega|<1e-7统一为0后12批数值与运动学核对通过；
初次失败结果保留。完整车体（含前刷）、0.1m原余量、倒车过零、半径1.35m、制动段扫掠
均沿用原CPU检查，未加生产门控。完整21步融合图/opt2编译未在时限内完成，不能称已加速
或闭环实车验收；所有本轮编译/测试任务已结束。报告docs/IGO_BPU_BATCH.md，证据
validation/igo_bpu_batch_20261107/，板端隔离目录/map/conbine_navigation/igo-batch-NyQPuo0c。
HEAL压缩包版本0.14.0、含FCOS NASH_M/COCO80配置，没有权重/HBM；部分版本说明高于本机。
仅复用算子统计方法，未安装升级或替换YOLO。19:09只读确认原session-20261107_175848-2/
live229327 active、IGO已在J6M加载；motion/chassis=false，CAN无占用、速度话题无发布者。
未重启Qt/相机/导航，未发目标、初值、清扫start或录包；底盘关闭要求继续有效。
未提交推送，地图/标定/旧包/current保留。本条补充下方早期BPU及IGO等待TF状态。

2026-11-07 18:02 用户要求旧地图自动配位姿，随后明确“新增按钮，按一下自己匹配，
不按就不匹配”，本条取代此前请用户手动初始化和任何启动自动搜索设想。已增加 Qt 综合页
地图上方“自动匹配位姿”：启动 IDLE、一次点击一次全图 XY/yaw 搜索、忙时去重、失败不重试，
手动初值优先。Jetson CPU 做竖向结构 FFT 全图搜索及三维 ICP，完整 map_T_camera_init
交给 J6M 原定位器继续确认；原全局规划、IGO、地图、标定和连续定位机制不改。几何重复
场景仍可能歧义，匹配残差不是独立真值误差；不能承诺任意地图外地点均能识别拒绝。
独立构建 runtime/auto_pose_devel，板端会话 overlay 已加载新定位器；启动脚本无编译产物
仍兼容原导航。实际新会话 session-20261107_175848-2/live229327，沿用8月29日室内图，
Qt 已最大化显示新按钮，实际 status=IDLE/busy=false/attempt=0、无 attempt 文件；助手未
点击真实按钮或发初值，等待用户自行点击。MID360/FAST-LIO正常，定位仍等待初值，IGO
尚等 map/base TF，不可称路线已验证。--no-chassis 保持，CAN无占用、速度话题无发布者；
四路相机/BEV/YOLO连续运行，无录包、目标、清扫start或速度。禁止后续自动开启底盘。
验证：3项搜索几何测试、Qt单击/去重测试及原定位器6项契约通过；私有ROS用实采点云实际
经过新服务与C++定位器得到LOCALIZED（最终ICP overlap .9800/rmse .1796m，仅算法残差），
且验证无点击不发初值、无结构数据拒绝、失败不重试、过期请求拒绝、手动初值覆盖。上述
初值仅在隔离测试中发送，未送真实导航。证据 validation/auto_initial_pose_20261107/ 含
integration/result.json、final_live_state.json、实际Qt截图；文档 docs/AUTOMATIC_INITIAL_POSE.md。
未提交推送，原用户改动、固定release/current、地图、标定和录包保留。底盘关闭要求继续有效。

2026-11-07 断电后用户要求继续，并明确 MID360 已接、可启动完整导航查看 IGO，但先不要
启动底盘控制；确认仍在8月底室内通道场地。已恢复临时Wi-Fi主机路由、板端时钟（约-1.37ms），
新增本次显式 `conbine_live.sh start --no-chassis`：不挂载USB-CAN，不启动M2驱动/速度网关
及依赖它的FOD仲裁器，正常不带该参数的启动行为不变。当前session-20261107_172329-2/
live49395，Qt最大化标题“规划查看 · 底盘接口关闭 · IGO局部规划”，原8月29日静态图READY；
四路51454/BEV51456/CUDA YOLO51467运行，未另开预览窗口。17:31用户完成连接后已实读
MID360/scan/FAST-LIO约10Hz、IMU约190Hz。定位仍WAITING_INITIAL_POSE，已请用户在Qt
按实际位置/朝向设置初始位姿，助手没有猜测或发送初值。IGO参数已选择，但move_base仍在
等map/base TF，IGO动态服务尚未出现，不能称插件已初始化或路线验证完成。实查CAN无占用、
无m2_driver/watchdog节点、/cmd_vel与/cmd_vel_safe无发布者；无目标/速度/清扫start/录包。
当前底盘保持关闭的用户要求持续有效；不要因后续重启或传感器恢复自动开启底盘。
证据validation/igo_live_no_chassis_20261107/；旧服务 j6m-b-camera-sender/link 和板端receiver
的开机残留已停止，当前四路采集保持。未改固定release/current、标定、地图或提交推送。

同日BPU进展：本机QEMU+x86 HBDK4.11.11已编译46KB nash-m `igo_cost_probe`，匹配
UCP/DNN3.15.8的独立常驻接口在J6M跑通，7组数值核对通过（最大相对误差6.62e-7）；profiling
确认单BPU子图、CPU模型节点0，BPU核处理均值0.236ms、工具任务均值0.323ms；Python接口
含复制P50 .530/P95 .762ms，同板NumPy参考P50 .056ms。仅平方加权归约，不含IGO预测/碰撞/
自然梯度，未取得完整IGO加速收益，未接入生产。tools/igo_bpu/及docs/IGO_BPU_PROGRESS.md
保留编译/运行命令，证据validation/igo_bpu_20261107/cost_board_retry/。原用户BPU加速目标仍
待继续优化重计算部分，不能把此小算子当完整BPU IGO。最小录包提取已从地下车库自选覆盖1
第4/5段生成10,335,250字节输入包与33个采集时刻TF/轮速/完整局部地图快照，不含相机/点云/
控制命令，无ROS发布、原包不变；仅输入接入检查，未完成IGO闭环回放。原包缺action goal
连续记录，全局线只作固定实验参考；OccupancyGrid有损，后续CPU/BPU应统一解码。

2026-11-07 用户要求信息几何优化 IGO 替换局部规划、保持全局规划并允许倒车；随后明确
“雷达还没接好，先不测试实车控制，给我看路线及仿真”。已新增 igo_local_planner C++ ROS插件，
真正对角高斯排名效用自然梯度更新；阿克曼速度/曲率、前进/倒车、过零换向、完整含前刷外廓
及制动段碰撞检查。coverage_manager 兼容 IGO 动态限速/方向/容差和恢复，原全局规划未改；
生产展开622参数对比仅局部选择/IGO参数不同，原172状态机测试+新适配测试通过。
独立构建 runtime/igo_devel；默认config/conbine_live.json已选igo，下次正常完整启动生效，
其他未选字段配置仍teb，可改回teb回退。本次未重启真实会话：实读仍原TEB，Qt/相机保持；
未发送真实目标/初值/清扫start/速度或启动录包。J6M已在网络/PID隔离的
/map/conbine_navigation/igo-sim-20261107_164129跑六项运动学场景及真实move_base+IGO模拟底盘，
三个ROS目标均SUCCEEDED。板端绕障求解P95 60.62ms/最大62.18ms；空地203个ROS回调P95
21.55ms/最大24.60ms；都是CPU仿真数据，不是实车控制或定位精度验收。实车仍等待雷达接好。
文档docs/IGO_LOCAL_PLANNER.md；证据validation/igo_20261107/含PNG路线和HTML交互回放。
未改固定release/current、传感器标定、原地图或录包；未提交推送。用户的暂不实车控制要求保持。

2026-11-07 用户要求启动双机完整导航。原eth1到192.168.10.100不通；经旧地址
192.168.1.100及SSH主机密钥确认J6M在线，添加本次临时主机路由恢复双向通信：Jetson
wlan0到192.168.1.100/32、192.168.10.100/32经192.168.1.100；板端到192.168.10.50/32
经192.168.1.117 dev eth1。未改持久NM配置、默认路由或工程IP；当前双机走Wi-Fi，
重启/网络重连后临时路由可能消失。板端2025时钟已同步，实测偏差约-6.95ms。
已启动session-20261107_155226-2/live31241、四路31206/BEV31208/CUDA YOLO31213，
沿用8月29日图1311x670/0.1m。Qt已最大化置前，地图READY、四路实时且ZED深度NONE；
左/右/后ISX在J6M采集，前ZED在Jetson，YOLO与几何BEV在Jetson。底盘反馈/odom收到，
遥控与车体急停仍true；定位WAITING_INITIAL_POSE，MID360/IMU/scan/Odometry暂无消息。
只读抓包看到网络MID360返回Error(4)，HMS 0x01160004/0x02100003/0x04010002；随后用户
明确雷达尚未接入，已停止进一步雷达处理，保持程序等待接入，未修改雷达配置或重启硬件。
不能称自主导航就绪；未发送初值/目标/非零速度/清扫start，两录制服务inactive/MainPID0。
证据validation/dual_host_start_20261107/含路由、时钟、原始状态、Qt截图。当前Qt/导航进程/
四路视觉保持运行；源码、标定和地图不改，未提交推送。本条取代上轮运行状态。

2026-11-02 20:21 用户要求带8月29日静态地图打开Qt。已用原config/conbine_live.json
启动session-20261102_202113-2（live30696），地图为map_20260829_221335_gimp_cleaned，
1311×670格、0.1m；板端固定地图校验通过，Qt日志确认纹理/尺寸就绪，实际截图确认显示，
主Qt已最大化显示。四路29030、BEV29032、CUDA YOLO29037运行，四路帧实时、深度NONE。
J6M此前时钟为2025年，已通过固定192.168.10.100的持久SSH会话同步到本机，实测偏差约-0.6ms。
本次启动后尚无MID360/IMU/scan/Odometry或底盘反馈；板端eth1到192.168.1.112两次ping均失败，
底盘参数未收到、驱动保留零指令。定位WAITING_INITIAL_POSE，chassis_ready/avoidance_ready=false，
规划参数同步因定位TF未建立仍未完成，不能描述为可导航就绪；未猜测硬件故障或发送初值。
两录制服务inactive/MainPID0，覆盖IDLE/active=false，未发目标、清扫start或手动速度。
证据validation/qt_0829_start_20261102_202113/。源码/地图/标定和原数据保持；未提交推送。
当前Qt/导航/相机保持运行，本条取代下方全部关闭状态，待用户检查雷达和底盘连接/供电。





2026-11-02 用户要求结束并关闭Qt和导航。已正常live-stop，本次
session-20261102_171952-2的板端guardian退出码0；主Qt/导航/底盘/清扫节点停止，
独立YOLO、BEV、四路采集及预览Qt均inactive/MainPID0。四路退出后可能恢复的旧
j6m-b-camera-sender/link及板端receiver已一并停止；本机ZED与板端ISX锁实际可取得
并释放，11583/11587/18882～18885无监听，板端17441/17442亦无监听。两录制服务
及独立建图服务继续inactive/MainPID0。桌面室外落叶清扫包、室外积水清扫包、
室内垃圾定点清扫包均保留、recording_state=stopped、无.active；新静态图
map_20261102_171534及其他旧图/录包保留。证据validation/full_shutdown_20261102/。
当前整套Qt/导航/相机采集关闭，软件停止不代表相机断电；时钟服务保留。
未更改地图/算法参数、提交或推送，本条取代下方导航及相机仍运行的状态。

2026-11-02 用户“可以了结束了”。已正常停止室内垃圾定点清扫包的ROS与视觉/Qt录制，
两服务inactive/MainPID0；6个ROS包+5个视觉包+5段Qt录像，ROS跨度298.551秒（约4分59秒），
4692906269字节（约4.693GB），全部bag索引和视频容器检查通过，无.active残留。
按既有桌面保存偏好，完整实际目录已原子移动至/home/slam/Desktop/室内垃圾定点清扫包，
54文件移动前后inode/大小全部一致；内部visual/current用相对链接，项目名称入口和
localization/20261102_182750兼容链接保持可读。metadata记录stopped、not_evaluated及
用户原话，未自行判定成功/失败；说明和finalization_check.json随包，已sync落盘。
证据validation/indoor_garbage_spot_recording_20261102/finalization/desktop_saved.json。
当前没有实验录制；导航live276675、Qt和四路视觉继续运行，未另发清扫start、目标、
取消或速度。桌面落叶/积水包及其他地图数据保留，未修改算法配置、提交推送。
本条取代下方该包持续录制状态。

2026-11-02 用户要求现在录制“室内垃圾定点清扫包”。已18:27:50新建
rosbags/室内垃圾定点清扫包 -> localization/20261102_182750，ROS及视觉/Qt两服务active，
三秒实读ROS字节及Qt/四路/识别帧递增，错误均空。继续原导航
session-20261102_171952-2/live276675与map_20261102_171534，未因实验名称变更切换地图；
相机/BEV/YOLO不重启，Qt置前，未发送清扫start/目标/速度/取消。metadata记
in_progress/user_manual_only，当前地图及配置随包保存，结束后沿用桌面保存偏好。
证据validation/indoor_garbage_spot_recording_20261102/。当前持续录制等待用户结束，
桌面落叶/积水包保持，积水前两次已删除状态保持；未改算法配置/提交推送。
本条取代下方录制停止状态，清扫由用户手动开启。

2026-11-02 用户要求停止当前积水录包、保存到桌面并删除前两次。已正常停止两项录制，
均inactive/MainPID0；第三次181306录制为5个ROS包+5个视觉包+5段Qt视频，ROS跨度
242.597秒（约4分03秒）、4005793222字节（约4.006GB），bag索引/视频容器检查通过，
无.active。完整实际目录已原子移动至/home/slam/Desktop/室外积水清扫包，53个文件
移动前后inode/大小完全一致；visual/current为相对链接，项目rosbags/室外积水清扫包及
localization/20261102_181306兼容链接仍可访问。实查前两次180839和181043目录均不存在，
已按之前指令删除，本次没有误删第三次或室外落叶清扫包。metadata记录stopped/
not_evaluated（未收到成功/失败评价），说明及finalization_check.json随包保存，已sync。
证据validation/outdoor_water_cleaning_20261102/finalization/desktop_saved.json。
导航live276675、Qt及相机保持运行，未发送清扫start/取消/目标/速度；当前无实验录制。
本条替代下方持续录制状态；旧地图和其他录包保留，未改算法配置、提交或推送。

2026-11-02 用户“再来一次”，按紧邻上一轮删除当前积水录包后重录处理并已告知。正常
停止录制后仅删除第二段localization/20261102_181043及其名称/current链接，43文件
约2.054GB；首段180839此前已删除。18:13:06同名新建rosbags/室外积水清扫包 ->
localization/20261102_181306，两录制服务active，三秒ROS/Qt/四路/识别实读递增且无错误。
metadata保持in_progress/user_manual_only，当前地图/导航配置随包保存，结束后再封包
移至桌面。未重启导航session-20261102_171952-2/live276675或相机，未发start/目标/
取消/速度；桌面室外落叶清扫包及其他数据保留。证据
validation/outdoor_water_cleaning_20261102/deleted_second_take.json与restart2/。
当前新包持续录制，本条取代第二段进行状态；未改算法/地图/配置或提交推送。

2026-11-02 用户要求刚才积水录包不要、删除后重新开始。已正常停止两项录制，核实
inactive/MainPID0及无.active后，仅删除室外积水清扫包首段localization/20261102_180839
及对应名称/current链接，41个文件约1.706GB，证据validation/outdoor_water_cleaning_20261102/
deleted_first_take.json。18:10:43同名重新开始，当前rosbags/室外积水清扫包 ->
localization/20261102_181043，两录制服务active，三秒实测ROS/Qt/四路/检测帧递增且
无错误。新metadata记录重录/in_progress、user_manual_only；结束后沿用桌面保存偏好。
当前导航session-20261102_171952-2/live276675、Qt/相机/地图保持；未发清扫start、
目标、取消或速度。桌面室外落叶清扫包及其他历史数据保留，未改算法参数/提交推送。
证据validation/outdoor_water_cleaning_20261102/restart/。当前持续录制，本条替代下方
首段录制进行状态；原首段已按用户要求删除，不得当成保留数据。

2026-11-02 用户指定“室外积水清扫包”并要求现在开始录包。已18:08:39启动
rosbags/室外积水清扫包 -> localization/20261102_180839，ROS/视觉Qt两服务active；
三秒样本ROS文件字节及Qt/四路/识别帧均递增，错误为空。当前完整导航
session-20261102_171952-2/live276675、map_20261102_171534及相机/BEV/YOLO保持，
Qt置前，未发清扫start/目标/速度/取消。metadata为in_progress、user_manual_only，
assets含当前静态图及导航配置；沿用上一包桌面保存偏好，preferred_final_directory为
/home/slam/Desktop/室外积水清扫包，当前正在项目路径写入，结束后再正常封包和移至桌面，
不可在录制中移动目录。证据validation/outdoor_water_cleaning_20261102/及包内检查。
当前持续录制，等待用户结束；上次桌面室外落叶清扫包保留，未改算法/地图/参数或提交推送。
本条取代下方录制停止状态，清扫仍由用户手动开启。

2026-11-02 用户结束录包，指定命名“室外落叶清扫包”并要求保存在桌面。已正常停止
室内定点清扫2的ROS/视觉Qt录制，两服务inactive/MainPID0；7个ROS包+7个视觉包+7段
Qt录像，ROS跨度362.443秒（约6分02秒）、约6.215GB，所有bag索引/视频容器检查通过，
无.active残留。完整实际目录已在同一文件系统原子移动到/home/slam/Desktop/室外落叶清扫包，
59个文件移动前后inode/大小逐项一致；内部visual/current改成相对链接。项目入口已改名
rosbags/室外落叶清扫包，原物理路径localization/20261102_174852保留兼容软链接指向桌面，
runtime/localization_recording/current及旧绝对引用仍可解析。recording.json记录新名称、
原名称及stopped，实验结果not_evaluated（用户未确认成功/失败），封包/桌面保存证据在
validation/indoor_spot_cleaning2_20261102/finalization/，包内保留finalization_check.json及
录制说明.txt，已sync。新静态地图及所有原始数据保留；live276675、Qt与相机继续运行，
未另发清扫start/取消/目标/速度，未修改算法参数。本条取代下方持续录制状态；未提交推送。

2026-11-02 用户“算了，现在开始录包，开始后告诉我”。已17:48:52新建
rosbags/室内定点清扫2 -> localization/20261102_174852，ROS及视觉/Qt两服务active；
三秒实读ROS文件字节、Qt/四路RGB/检测帧均递增，视频及两视觉流错误为空。保持当前
session-20261102_171952-2/live276675、新静态图map_20261102_171534及原相机/BEV/YOLO，
未因上一轮高度讨论修改地图/参数，也未重启导航。Qt已置前显示；本包assets保存当前
完整静态地图及独立导航配置，metadata记in_progress、user_manual_only。助手未发清扫
start、目标、速度或取消；仍由用户手动开始清扫，等待用户通知结束录包和评价结果。
证据validation/indoor_spot_cleaning2_20261102/及包内recording_initial_check.json。
当前持续录制，本条取代下方录制停止状态；旧包/地图保留，未提交推送。

2026-11-02 用户询问新静态地图中央蓝色大块障碍（现场只有树叶）。只读分层核查确认：
ROI map X[3.5,12.5)/Y[6,12)m中静态障碍624格，原二维scan图仅61格，三维切片新增563格
（90.2%）；实时膨胀半径1.2m使它连成大片蓝色。建图固定Z切片[-.6,-.2]未随局部地面变化。
PCD低表面RANSAC估计中心(8,9)地面Z约-.410，4351个切片点中85.6%在拟合地面±.15m内，
说明该固定带已包含地面附近点；拟合不是独立地面测量/树叶语义真值。原实时scan筛选仍为
base_link Z[.4,.8]，不要将问题等同实时上限过高或只缩膨胀半径。诊断/分层对照图在
validation/indoor_map_obstacle_review_20261102/，含static/global数组、原PCD分析及统计。
本轮未更改地图、参数、算法或重启，未发运动命令/清扫start；有图Qt导航继续运行、录制
保持停止。若后续要求修复应优先按局部地面相对高度重新生成候选静态图，保留墙柱等障碍
及原图；原始三维PCD可用于离线验证，不直接把低点全部删成自由区域。

2026-11-02 用户确认建图完成，要求用刚建静态地图完整打开Qt。已向核实归属的mapper
脚本254570发送TERM并正常保存，建图服务inactive/MainPID0；新图
 global_maps/map_sets/map_20261102_171534的manifest complete，三维714874点、二维
668×461格/0.10m（含未知外接66.8×46.1m），整套11文件15152943字节。部署至板端
/map/conbine_navigation/maps/map_20261102_171534，11文件SHA-256全部一致，旧图不变。
新config/indoor_mapping_20261102.json独立指定该图；重启前实测camera_init/base
(6.76259,2.18614)、bodyZ .389120仅作ICP初始化种子。正常停止无图旧会话后启动
session-20261102_171952-2/live276675、完整有图Qt/导航/底盘及BEV清扫节点；相机
42125/BEV42127/YOLO42132连续、深度NONE。发/initialpose后实读LOCALIZED
(overlap .9492/rmse .1491/inliers4555)，是算法匹配指标而非独立精度。Qt已最大化前台，
真实截图确认新图/BEV；地图/定位/底盘/避障ready，规划参数事务已同步，局部代价地图
收到，cleaner IDLE/active=false/navigation_available=true，覆盖IDLE。未发运动目标或
清扫start；两录制服务继续inactive。用户手动开始清扫规则保持；本条替代上条建图进行
状态。复开入口：bash scripts/conbine_live.sh start --config config/indoor_mapping_20261102.json。
证据validation/indoor_mapping_20261102/，包含保存/校验/位姿种子/定位/实际Qt/状态；
原地图和室内定点清扫1保留，未修改导航算法或标定文件，未提交推送。

2026-11-02 用户要求先停录包、重新建图，等其通知建图结束后用新地图打开Qt。已正常停止
室内定点清扫1，两录制服务inactive/MainPID0；25个ROS包+25个视觉包+25段Qt录像，
ROS跨度1467.761秒、约27.812GB，全部bag索引及视频容器核查通过，无.active；实验结果
未评价，旧自动清扫回执仍保留。随后正常live-stop，启动无图session-20261102_171409-2/
live247924及Qt；不加载旧图，无自动清扫节点或新目标，四路42125/BEV42127/YOLO42132连续。
用户再次“开始建图”后17:15:34正式启动既有global_mapping_session.sh，独立服务
 autolabor-conbine-static-mapping.service（MainPID254569 bwrap，脚本254570，voxel255312，
 grid255313），输出global_maps/map_sets/map_20261102_171534。实际RECORDING，历史持久
点9546、camera_init坐标，Odometry/scan时效约.135秒。复用当前TF的body->base
(-.011,-.02329,-.60588)及当前车体裁剪前1.22/后.52/半宽.40，仅本次环境传参；原算法和
标定文件不改。二维扫描地图及三维持久体素正累积，融合地图在正常结束时生成。
当前不录包，等待用户明确建图结束；到时先向经来源核实的脚本254570发送TERM触发
正常保存（不能先停ROS或强杀整个进程组），等manifest complete后部署独立地图配置，
再打开有图Qt，保留旧地图。Qt本身未管理该独立mapper，不要用Qt建图按钮重复启动。
证据validation/indoor_mapping_20261102/，运行日志runtime/indoor_mapping_20261102/。
不擅自停止建图或开始清扫；未提交推送。本条替代下方录制进行和静态旧图运行状态。

2026-11-02 用户最新明确清扫由其手动开启，助手只确认录包；此要求替代之前自主开始和
“重新开始冲”的授权。室内定点清扫1从16:49:01持续录制，路径localization/20261102_164901，
ROS96859及视觉/Qt96892均active，四路/BEV后处理/Qt约5fps写入且错误为空。主导航
session-20261102_164336-2/live68309、室内8月地图、Qt及相机不重启。此前按原授权16:50:06
启动第一轮，记录1次轨迹通过后FAILED（TEB无法找到可用控制，12个未完成）；不等于拾取成功。
16:51:13重试因无可见目标拒绝，随后短时观察在16:51:49检测到目标后已接受再启动，该轮
实际PARTIAL/active=false、0通过、1个目标因无无碰撞路径跳过。观察进程已退出，无后台
自动重试；收到最新要求后未再发start、取消或速度。当前清扫无活动任务，由用户在Qt手动
开始，录制继续，实验结果仍in_progress。证据validation/indoor_spot_cleaning1_20261102/
及包内manual_start_handoff.json；metadata已改user_manual_only，原启动回执保留。
未改算法、阈值或标定，未提交推送。本条取代下方未录制状态。

2026-11-02 用户明确要八月底室内通道地图。已正常停止地下车库会话，改用原
config/conbine_live.json启动session-20261102_164336-2/live68309，实际地图
map_20260829_221335_gimp_cleaned，1311×670格、0.1m，原地图校验通过。Qt前台综合页
已显示室内通道地图；用户在Qt设置初值后16:44:44实读LOCALIZED（后续overlap .9903、
rmse .1636、inliers4782），规划参数同步成功，覆盖IDLE/active=false且地图/定位/底盘/
避障均ready。助手只切换显示页，未代发初值/目标/清扫start。四路42125/BEV42127/
YOLO42132连续运行、深度NONE；两录制服务仍inactive/MainPID0。证据
validation/indoor_map_qt_start_20261102/，含真实地图截图及localized_status.json。
当前沿用室内通道有地图模式；本条取代下方地下车库地图及等待初值状态。
未改算法配置、地图或录包，未提交推送。

2026-11-02 用户要求打开有地图模式。已正常停止上述无地图live/Qt并用
config/garage_manual_coverage.json启动session-20261102_164145-2/live58817，地图为
garage_mapping2_20261101，不加载固定全场覆盖计划。Qt已最大化前台显示整张地图，
/map=926×1147、0.1m、frame=map，static_map_mode=true；四路42125/BEV42127/YOLO42132
保持连续运行。实际定位WAITING_INITIAL_POSE，覆盖IDLE/active=false/map_ready=true，
底盘/避障ready，等待用户按真实位置和朝向设置初始位姿；未套用昨日XY或发送初值/目标。
move_base因map/base TF未建立等待，Qt启动参数同步超时已留证，未称规划完全就绪。
两录制服务inactive/MainPID0，未改算法/配置或新建录包。证据
validation/mapped_qt_start_20261102/。当前有地图Qt/导航与相机保持运行，未提交推送；
本条替代下方无地图运行状态，历史数据及F盘备份保留。

2026-11-02 用户要求完整打开Qt。沿用上次无地图模式启动session-20261102_163822-2，
live42161、四路42125/BEV42127/YOLO42132均active；主Qt已最大化并置于前台，真实桌面
确认实时点云、BEV及各页入口可见。MID360/scan/FAST-LIO与底盘数据收到，camera_init
至base_link TF时效约.058s，40×40m全局/20×20m局部滚动代价地图收到、motion_enabled=true。
四路两次采样帧号递增，CUDA YOLO11-GAM best6约4.5fps；ZED深度NONE、独立预览隐藏。
两录制服务inactive/MainPID0，未新建录包或发初值/导航目标/清扫start/速度。
证据validation/full_qt_start_20261102/。当前Qt、无地图导航及四路视觉保持运行；
原地图/录包/F盘备份保留，未改算法配置、提交或推送。本条替代下方全部关闭状态。

2026-11-01 用户要求把今天录包复制到F盘。当前接入的移动盘为Doribelove，exFAT、
UUID B405-D4B7，挂载/media/slam/Doribelove；已复制到其2026-11-01_实验录包目录。
12组、773个实际文件、122446454377字节（122.446GB），全部源/目标SHA-256一致；
逐文件大小/清单及源文件未改变检查通过，已sync落盘。exFAT不支持软链接，12个
visual/current别名保存为Linux软链接.tar（可移植相对目标）及JSON，真实take数据均已
复制且不重复；权限/时间在FILE_MANIFEST.json保留。目标含说明、SHA256SUMS及校验报告。
证据validation/data_copy_20261101/。原始数据、地图及成功标记保留；导航/相机继续关闭，
没有提交推送。本次复制已完成，没有后台复制任务。

2026-11-01 用户要求关闭导航。已正常live-stop，session-20261101_224840-2板端guardian
退出码0；主Qt/导航/底盘接口及YOLO、BEV、四路采集均停止，对应服务inactive/MainPID0。
旧sender/link和板端receiver保持inactive；本机ZED与板端ISX相机锁均实测可取得后释放，
11583/11587/18882～18885相关端口无监听，两项录制继续inactive。无地图导航1成功包
（894.397秒、约11.493GB）及其他录包、地图、配置保留，未改写原始数据。
证据validation/mapless_navigation_restart_20261101/shutdown/。当前完整导航、Qt与
相机采集保持关闭；软件停止不代表切断相机电源。未提交推送，本条替代下方运行状态。

2026-11-01 用户“成功,保存数据包”，随后询问大小和时长。已正常停止无地图导航1的
ROS及视觉/Qt录制，两服务inactive/MainPID0；15个ROS包、15个视觉包、15段Qt录像，
ROS跨度894.397秒（约14分54秒），11.493GB/10.704GiB。bag索引和视频容器核查通过，
无.active残留；rosbags/无地图导航1（localization/20261101_225002）的recording.json
及实验结果.txt标success，来源user_report。真实末段状态、录制日志及核查报告已保存，
不将用户反馈补造为独立轨迹精度验收。证据validation/mapless_recording1_20261101/finalization/。
无地图live663005及Qt保持运行，未启停相机或发送目标/速度，未修改算法配置。
当前无实验录制；旧地图/成功包保留，未提交推送。本条替代下方持续录制状态。

2026-11-01 用户明确“开始录制”。已于22:50:02新建rosbags/无地图导航1 ->
localization/20261101_225002，ROS670054及视觉/Qt670088均active，三秒采样ROS包
43.6->61.1MB、Qt帧30->45、识别帧33->49、四视图帧33->48，错误均空。
当前无地图live663005/session-20261101_224840-2、Qt及后台相机/BEV/YOLO保持运行；
未重启导航、代发目标或速度。recording.json记录mapless/in_progress，实读板端状态
存initial_live_check.json；证据validation/mapless_recording1_20261101/。
当前持续录制，等待用户结束并确认结果；本条取代下方未录制状态。既有成功包保留，
未改算法配置、提交或推送。

2026-11-01 用户要求重启完整导航展示无地图导航，并明确等他说录制才开始。已正常
停止旧live/Qt并确认板端guardian退出，使用原conbine_live.sh start --mapping启动
session-20261101_224840-2/live663005。不加载旧地图或静态定位器，未启动online-coverage；
实读Qt static_map_mode=false、导航坐标camera_init，move_base/TEB及底盘运动链路启用。
MID360/scan/FAST-LIO约10Hz、IMU约192Hz，camera_init->base_link TF时效约.039s；
40×40m全局滚动代价地图及20×20m局部代价地图收到。Qt真实桌面已显示实时点云、
四路BEV及YOLO，后台采集498654/BEV498657/YOLO498662连续保留；未弹独立相机窗口。
两录制服务inactive/MainPID0，没有新录包，必须等待用户明确开始录制。旧自选覆盖1
成功包及其他地图/录包保留。未发初始位姿/导航目标/非零速度或改变算法标定参数，
不将启动就绪称为无地图行驶验收。证据validation/mapless_navigation_restart_20261101/。
完整无地图导航与Qt保持运行，未提交推送；本条替代下方静态地下车库导航运行状态。

2026-11-01 用户“结束,成功”。已正常停止地下车库自选覆盖1的ROS及视觉/Qt录制，
两服务inactive/MainPID0；9个ROS包、9个视觉包、9段Qt录像，ROS跨度480.950秒，
约7.954GB，bag索引/视频容器核查通过，无.active残留。rosbags/地下车库自选覆盖1
（localization/20261101_223840）的recording.json及实验结果.txt已标success，来源user_report。
final_live_status.json保留停止前实读覆盖READY/active=false、定位LOCALIZED及零速度；
未将用户成功反馈补写为自动任务COMPLETE或覆盖率验收。证据
validation/garage_manual_recording_20261101/及包内finalization_check.json。
完整导航live598352与Qt仍运行，未另发取消/目标/速度，未启停相机或修改算法配置。
当前无实验录制；旧包及成功标记保留，未提交推送。本条取代下方持续录制状态。

2026-11-01 用户要求重启完整导航并自己选择区域覆盖。已正常取消旧PAUSED任务并封存
地下车库覆盖清扫1，保留用户success；15个ROS包+15个视觉包+15段Qt视频，897.264秒，
约15.245GB，索引/视频可读、无.active残留。旧live正常停止，guardian退出确认。
新增config/garage_manual_coverage.json，使用相同地下车库地图2及标定，去掉固定
coverage_plan_file；initial_body_z仅按重启前新鲜map/body实读-.201389设初始化种子。
新session-20261101_223810-2/live598352、主Qt已启动；四路498654/BEV498657/YOLO498662
保留连续运行。用重启前实测map/base(-3.1793,.7202,yaw约-.0248)作ICP种子，已LOCALIZED，
新/odom时效约.05s；覆盖IDLE/active=false、plan_id空，external_plan_file实读空，地图/
底盘/避障ready；宽1.2m/15%重叠及原运动参数保持。旧固定路线一键窗口保持inactive。
Qt已切清扫页并准备框定工具，由用户点选顶点、确认生成及开始；未代选区域/发新目标。
22:38:40新建rosbags/地下车库自选覆盖1 -> localization/20261101_223840，ROS601243与
视觉Qt601280持续录制，帧递增且无错误。README补充自选入口；证据
validation/garage_manual_restart_20261101/，旧包finalization_check及成功标记保留。
当前完整导航/相机/新录制保持运行；未改规划算法/安全阈值或板端current，未提交推送。
本条替代下方旧任务仍活动和旧实验持续录制状态。

2026-11-01 用户“可以,标记为成功”。已将rosbags/地下车库覆盖清扫1的recording.json及
实验结果.txt记为success，来源user_report。用户已点击独立一键按钮，StartCoverage实际
accepted=true（1793543277.710198）；标记时节点仍活动，状态PAUSED。因用户本轮只要求标记，
没有停止录制或取消导航；初始拟停止录制的说明已在操作前依据活动状态纠正。
ROS/视觉Qt录制及live均active，继续记录，success_report_snapshot.json保留当时完整状态、
定位、按钮启动回执、录像帧和服务证据。不将用户成功标记伪写为全场66.9%任务完成。
未修改规划/模型/配置，未代发目标/取消/速度；未提交推送。

2026-11-01 用户要求启动66.9%覆盖版、完整录制，并提供一键开始按钮。已启动真实会话
session-20261101_222206-2/live498690，Qt/四路498654/BEV498657/YOLO498662运行。
22:22:44开始rosbags/地下车库覆盖清扫1 -> localization/20261101_222244，ROS502279与
视觉Qt502312持续录制，帧递增且无错误。用上次实测位姿仅作ICP种子，首次短发布未到
localizer，保持发布器后实际接收并LOCALIZED（overlap约.999/rmse约.156-.158m）。
375段新计划在板端加载96.1秒，plan_id 8d26ac62d8824c34a3fc79d46a3b4d5f，READY/active=false；
定位、底盘、避障均ready。Qt已实际接收后端计划身份及1.2m参数。新独立左下角按钮
scripts/garage_coverage_button.py/.sh（service509677，PartOf=live）仅在用户点击时调用
原StartCoverage，一次点击、不弹二次确认；双击去重/禁用点击两项隔离检查通过。
旧Qt开始按钮仍保留原确认。完整导航/录制持续运行，助手未点击开始或发运动目标。
初始参数事务因等待map/base和TEB未就绪失败，定位恢复后重试成功；helper避免对
同值宽度重复提交defaults。证据validation/garage_coverage66_start_20261101/，真实按钮
截图、READY状态及录制状态已保存，计划/配置随本包保留；README已更新。
本条替代下方关闭状态。新代码随独立会话overlay加载，未改板端current，未提交推送。

2026-11-01 用户要求尽快得到车能行驶的避障覆盖路线，先允许80%，看到66.9%后明确
“66也够了”。已固定本版：375扫线/375真实连接，3640.51/5443.83m²（66.87%）；
全程约9483m/倒车1387m，回型主线+局部空地补线，非最短路线。
保持1.2m作业宽、1.94×1.00m含余量外廓及R>=1.35m；5cm采样、完整外廓内部/边界、
未知格/曲率/侧移及连续性检查通过，共252387位姿；面积为假定全程清扫的离线前刷并集，
不是实车清扫验收。停止未完成搜索，未把丢弃区域称已证明不可达。
外部计划v2保存真实曲线，生产加载器实读和控制器分段通过（1562执行段）；启动时仅重算
实时入场，后续复用曲线和原动态避障。缺少连接时不再画穿障碍的虚假Path直线。
Qt后台READY计划ID/实际参数同步已修复并构建；2项GUI、5项几何、5项导入/执行结构、
172项状态机检查通过。config/garage_navigation1.json改选新verified_plan.json；
start_garage_coverage.sh --plan-only预览后可Qt开始，默认则规划后请求开始，本轮未执行。
成果/报告/用户接受记录在validation/garage_drivable_coverage_20261101/；README/说明已更新。
导航/Qt/相机/录包继续inactive，未发新目标/速度/清扫start，无新板端部署，current未改；
上一条已关闭会话及封包结果保持。未提交推送，旧地图、录包、1027和其他改动保留。

2026-11-01 用户反馈Qt开始按钮变灰，核实急停已解除但GUI未关联后台plan_id；尝试在
Qt载入同框，实读规划失败为GUI旧清扫宽度与后台1.2m不一致，旧READY计划保持。
随后用户明确关闭导航，称路线不可行、部分位于障碍物内，再要求离线重规划，允许约80%
覆盖。已取消旧覆盖计划，正常封存完整导航1_正式（18个bag索引可读、无.active），
记录stopped_for_replanning及用户反馈；正常live-stop，板端guardian退出0。导航/Qt/
YOLO/BEV/四路采集及录包均inactive/MainPID0；四路退出自动恢复的旧sender/link及板端
receiver也已停止，时钟保留，ZED与ISX锁可取得释放，无11583/11587/18882～18885监听。
证据validation/garage_navigation1_shutdown_20261101/。目前全部保持关闭，不自动发车。
正进行独立离线规划：tools/garage_hybrid_offline.cpp调用已有Hybrid A*，Navfn只提供
绕障通道，各可执行连接重新用Hybrid计算；garage_route_validation.py独立检查完整
非对称车体、未知格、半径及横向/原地转动。旧494段有9段未通过更密检查；5项几何
检查通过。当前计算在validation/garage_drivable_coverage_20261101/，尚未最终完成。
已修改Qt源码以接收后端READY的计划身份与实际参数，当前正在正确依赖环境下构建和
验证，未启动新版Qt。旧蓝色直线参考连接不能当作可行路径，下一版需展示真实验证曲线。

2026-11-01 用户询问如何启动覆盖导航。核对发现Qt仅显示后台READY，内部coverage_plan_id
未关联外部计划，因此不能声称其开始按钮可启动。已新增scripts/start_garage_coverage.sh，
加载现有ROS环境并调用已保存plan_id的原StartCoverage入口；shell语法通过，未实际执行。
Qt已切清扫页；尝试载入同一框时界面正在交互滚动，实际未进入选区且未产生新计划，
不把这次尝试称Qt接管成功。已明确改用该一条命令，避免重启Qt打断正式录制，并说明
现有覆盖仅导航、不会自动开刷/风机/喷淋。README/说明及正式录包coverage_plan已同步。
正式录制持续，Qt823帧、四路与识别递增无错误；原READY计划/急停检查保持，未发start。

2026-11-01 21:46 用户要求关闭录包并重新录包，准备开始。已正常停止并封存完整导航1
（localization/20261101_213955），14个bag索引可读、无.active残留，约6.095GB；保留
原数据，metadata记录用户要求重录、准备段未评价，未标记成功或失败。21:46:08新建
rosbags/完整导航1_正式 -> localization/20261101_214608，ROS325894/视觉Qt325925 active，
两次采样Qt22→100帧、四路/检测递增且无错误，ROS active包增至约200MB，桌面已解锁。
原导航284725/Qt/相机/识别不重启，494段回型READY/active=false，ICP LOCALIZED，避障
新鲜；底盘仍报告遥控/车体急停。已告知录制就绪及现有急停状态，未发送start/目标/速度。
新包保留coverage_plan及initial_live_status.json，证据validation/garage_navigation1_record_restart_20261101/。
当前新录制持续进行，旧完整导航1及弓字准备/历史建图清扫包保留；未改算法、提交推送。

2026-11-01 21:43 用户要求用地下车库地图2启动完整导航1、自行匹配位姿、1.2m宽全场
覆盖，并追加必须考虑车体约束、采用回型。已结束旧在线建图会话及被取消后仍计算的
弓字准备任务，准备包保留为完整导航1_弓字准备。地图/PCD独立部署为
garage_mapping2_20261101，config/garage_navigation1.json通过新增--config选择，默认旧图
不变。新session-20261101_213932-2/live284725/Qt285469，原四路12869/BEV12872/YOLO12877
继续运行、深度NONE。用重启前实测map/base位姿(-1.89492,-.48778,yaw.00437)及推导bodyZ
-.16920播初值，ICP实际LOCALIZED，最近overlap.9988/rmse.1569/inliers4324；非独立精度。
回型离线生成、外部计划导入保序，494条有向清扫段逐点校验非对称外廓前1.32/后.62/
半宽.50，圈间距1.02、最小转弯半径1.35。首入场Navfn/TEB、段间Hybrid/TEB现算，未宣称
转弯全部验证；5项新测试和172项原状态机检查通过。实际plan_id ced4819ce25242e59c629ebe4e0f0245，
READY/active=false。参考清扫带约3094.69m²/已知自由格5443.83m²，仍有2349.14m²未覆盖，
不能称全车库覆盖完成或全部遗漏均不可达；蓝色参考连线不是已验证轨迹。底盘仍报告遥控/
车体急停，未对新回型发送start/运动目标，已请用户现场解除；避障新鲜，未改限速/急停。
rosbags/完整导航1 -> localization/20261101_213955，ROS及视觉Qt两服务持续录制。起初
锁屏，21:41后已解锁；Qt已点“显示整张地图”，实图见qt_full_route.png。路线/CSV/状态/
配置/说明保存在包内coverage_plan，证据validation/garage_full_navigation1_20261101/，
docs/GARAGE_CONTOUR_COVERAGE_20261101.txt及README已更新。当前导航/相机/录制保持运行，
等待急停解除后继续已授权导航；未实车验证回型转场或清扫完成，未提交推送，保留1027。

2026-11-01 21:15 用户确认地下车库建图2成功并要求记录大小。已正常停止ROS与视觉/Qt
录制，均inactive/MainPID0；recording.json/实验结果.txt标记success（用户确认）。共16个
ROS包、16个视觉包、16段Qt视频，ROS跨度955.413秒，约30.86GB/28.74GiB；索引/视频
核查通过，无.active残留。二维地图926x1147格、0.10m分辨率，外接92.6x114.7m（含未知），
PGM1062138字节。另从末包最后一帧/static_mapping/history_cloud导出完整持久体素PCD，
1587414点/31748491字节，与mapper的persistentPoints筛选相同，无额外降采样；坐标系
camera_init与本次map原点一致，来源/时间见pointcloud_snapshot.json。地图和PCD在包内
online_map_at_recording_end/，精确大小见大小统计.json；PCD为录制终点快照，未停在线mapper。
导航65352、Qt和相机/识别继续运行，未发取消/目标/速度或切换默认地图；当前没有实验录制。
证据validation/garage_mapping2_start_20261101/finalization_check.json与final_size_statistics.json。
第一次失败数据及清扫1～4保留，未提交推送。本条取代下方持续录制状态。

2026-11-01 20:59 用户要求第二次地下车库建图，完整导航与完整包，就绪后等待开始通知。
已启动新online-coverage会话session-20261101_205923-2/live65352，复用四路12869/BEV12872/
YOLO12877；未加载旧地图、未沿用覆盖框或平地先验。实际MID360/IMU/FAST-LIO及/map
新鲜，Qt地图READY，覆盖IDLE/active=false、定位/底盘/避障均true，cmd_vel采样0。
rosbags/地下车库建图2 -> localization/20261101_205932，自20:59:32开始录制，ROS66228/
视觉Qt66262均active；两次样本ROS包56→82MB、视觉53→72MB，Qt帧38→53，无视频或
视觉错误，桌面未锁屏。当前持续录制等待用户通知，未自动开始任务或发送导航目标。
证据validation/garage_mapping2_start_20261101/及包内initial_live_check.json/README。
第一次失败记录与清扫1～4保留，未改算法、提交或推送。本条更新上轮导航inactive状态。

2026-11-01 20:58 用户将地下车库建图1标记失败。此前状态询问发现Qt退出，主会话按既有
生命周期关闭，ROS master已退出；Qt最后有效帧20:55:45.730，视觉/BEV继续录制。现已
正常停止视觉录制，因master不存在向该包实际rosbag写入进程SIGINT封包，外层随后退出；
无.active残留，已有包/视频/在线二维地图及PCD/会话日志保留。recording.json和实验结果.txt
标记failure（用户确认），原因写明完整录制中断，Qt退出根因未确定，不推定用户关闭或崩溃。
导航和Qt保持inactive，未重启/发目标/速度；相机/BEV/YOLO仍运行，当前无实验录制。
证据rosbags/地下车库建图1/finalization_check.json及validation/garage_mapping_start_20261101/。
本条取代下方持续完整录制状态，保留清扫1～4，未提交推送。

2026-11-01 20:50 用户抵达地下停车库，要求完整导航、建图及完整录包，就绪后等其通知
开始。已启动online-coverage底层模式但未发送区域/平地先验或运动目标，不沿用旧场地
10x3框；会话session-20261101_205002-2/live12905，四路12869/BEV12872/YOLO12877。
实际MID360 CustomMsg、IMU、FAST-LIO位姿及在线/map正常；Qt地图READY，覆盖IDLE/
active=false、localized/chassis_ready/avoidance_ready=true，速度采样0。启动初期底盘参数
未回复及一条VCU0x24记录保留，末次状态已恢复ready，非行驶验收。CUDA best6约5fps、
深度NONE、四路持续出图，桌面未锁屏；Qt截图可见，终端有遮挡，顶栏旧录包指示不跟踪
后台服务。20:50:13开始rosbags/地下车库建图1 -> localization/20261101_205013，ROS14010/
视觉Qt14042均active，ROS/视觉active包和Qt帧持续增长无录制错误。当前持续录制等待
用户通知；未开始清扫或自行驾驶。证据validation/garage_mapping_start_20261101/及包内
README/initial检查。保留历史清扫1～4，覆盖旧包删除状态不变，未改算法或提交推送。

2026-11-01 用户要求关闭完整导航。已正常live-stop，板端本次guardian退出码0；主Qt、
导航、在线建图、覆盖控制及独立YOLO/BEV/四路采集均关闭，相关服务inactive/MainPID0。
四路退出后旧sender/link恢复运行，已一并停止并关闭板端receiver；ZED/ISX相机锁实测
可取得释放，11583/11587/18882～18885无监听，板端无本次会话或私有采集残留。
录制仍inactive，保持上轮覆盖录包删除结果；时钟服务、配置和历史清扫1～4保留。
证据validation/online_coverage_20261101/shutdown/。当前整套程序与相机采集保持关闭，
此条替代下方仍在运行的状态；软件关闭不代表切断相机电源。未提交推送。

2026-11-01 18:49 用户说明远程电脑没电，要求删除本次覆盖录制、稍后再开始。已正常
停止ROS和视觉/Qt两项录制，均inactive/MainPID0；删除覆盖清扫1及对应准备段的别名与
实际目录localization/20261101_182914、20261101_182438，共约26.63GB，清除指向该包的
runtime/localization_recording/current。此前清扫1～4完整保留，覆盖功能和配置保留。
导航/Qt/相机未另行启停，未发送清扫start或运动目标，当前没有实验录制；待用户通知
重新开始。本条取代下条持续录制状态，证据validation/online_coverage_20261101/recording_deletion.json。

2026-11-01 用户要求新场景在线建图定位与覆盖清扫，确认长10m沿车头、宽3m，中心
前8m/左3m，并由用户在Qt点击开始；随后确认区域平地。已新增online-coverage模式，
本次FAST-LIO原点为map，不加载旧地图/旧定位器；实时扫描建图、既有覆盖/Hybrid/TEB/
底盘链路启用。任务按会话固定身份，在线地图增长不清空任务。仅确认框内无障碍证据
的未知格采用可通行先验，真实障碍及候选保留，原始观测地图另存；框外未知保持。
入口scripts/online_coverage.sh自动录制后画框，Qt预设0.80m作业宽/15%重叠并生成预览。
6项新检查、172项原状态机检查、三模式launch展开及Qt构建通过。实际会话
session-20261101_182905-2/live523443，覆盖READY/active=false，定位/底盘/避障均true；
刷新同一固定框后9条清扫线、30/30平方米、预计144.6秒，命令采样为零。未发清扫start
或运动目标，尚未实车行驶验收。rosbags/覆盖清扫1指向20261101_182914，ROS523742及
视觉/Qt523778持续录制；准备段另保留覆盖清扫1_准备。相机396997/BEV396999/YOLO397004
保持运行，ZED深度NONE。最后检查桌面LockedHint=yes，最终Qt截图黑屏，已请用户解锁；
不能将锁屏段宣称有效Qt画面。记录docs/ONLINE_COVERAGE_20261101.txt及
validation/online_coverage_20261101/。保留旧地图、清扫1～4及1027，未提交推送。

2026-11-01 用户结束清扫4并要求标记成功。已正常停止两项录制服务，inactive/MainPID0；
134.225秒，3个ROS包、3个视觉包、3段Qt视频，约1.98GB，索引/视频核查通过，
无.active残留。rosbags/清扫4/recording.json及实验结果.txt标记success（用户反馈）；
末段cleaner实读IDLE/active=false、计数0已存final_live_status.json，未补造自动任务记录。
证据finalization_check.json及validation/cleaning4_recording_20261101/。导航397034、
YOLO397004、BEV396999、四路396997仍active，未另发目标/取消/速度；当前无实验录制。
清扫1/2/3及清扫2工作流保持，未修改算法、提交或推送。

2026-11-01 用户“开始清扫4录制”。已于18:10:36启动，rosbags/清扫4 ->
localization/20261101_181035，ROS录制420455、视觉/Qt录像420491 active；两次采样
四路/检测/Qt帧数递增无错误，ROS active包已写入约61MB。保持原live397034、
YOLO397004、BEV396999、四路396997，不重启导航/相机、不代发初值/目标/清扫start。
证据validation/cleaning4_recording_20261101/，当前持续录制，实验结果待用户确认；
清扫1/2/3数据及此前成功标记均保留。未修改算法、提交或推送。

2026-11-01 用户“结束,标记成功”。已正常停止清扫3的ROS及视觉/Qt录制，两服务inactive/
MainPID0。共151.323秒，3个ROS包、3个视觉包、3段Qt视频，约2.22GB；bag索引和视频
核查通过，无.active残留。rosbags/清扫3/recording.json及实验结果.txt标记success，
来源明确为用户反馈；末段cleaner实际IDLE/active=false、计数0保存在final_live_status.json，
未据现场成功反馈补造自动任务记录。证据finalization_check.json及
validation/cleaning3_recording_20261101/。导航397034、YOLO397004、BEV396999、
四路396997保持active，未取消清扫/发目标或速度；当前无实验录制，等待后续要求。
清扫1/2及清扫2固定工作流均保留，未修改算法、提交或推送。

2026-11-01 用户“开始清扫3录制”。当时实车与回放均inactive，已恢复既有完整实车入口：
session-20261101_180641-2，live397034、后台四路396997/BEV396999/YOLO397004，
原地图/单MID360/CUDA best6/深度NONE不变，不弹独立相机窗口。18:06:55开始清扫3，
rosbags/清扫3 -> localization/20261101_180655，ROS录制398574、视觉/Qt录像398605
active，四视图/检测/视频计数递增且无错误，实际MID360/IMU收到3/41条样本。
Qt地图READY，定位WAITING_INITIAL_POSE，cleaner IDLE/active=false、navigation_available=false，
已通知用户录制开始并需在Qt设置初始位姿后清扫。未代发初值/目标/清扫start/速度。
initial_live_check.json及validation/cleaning3_recording_20261101/保留启动证据，当前持续
录制等待用户结束；清扫2固定回放工作流及原包不变，回放保持inactive。未提交或推送。

2026-11-01 用户要求忽略未对齐的旧全局地图，重新定位建图并回放导航；随后确认效果好，
要求随清扫2保存工作流。已新增mapping回放：原始MID360/IMU重跑FAST-LIO，camera_init
局部坐标、包内body/base外参、体素历史地图及现有无图move_base/TEB代价地图，Qt同步
录制的四路识别/BEV；旧地图/定位/TF/规划输出不重播。完整135.728s实际1346帧新位姿，
预览120885点，正常退出PCD121423点，110次局部代价地图；不是闭环驾驶仿真或米制精度
验收。证据validation/cleaning2_mapping_replay_20261101/，原源码二进制只读复用并私有复制。
已保存rosbags/清扫2/replay_workflow/，含固定脚本/Qt/FAST-LIO/mapper/TEB/配置、原参数、
参考PCD与日志/验证、文件SHA；入口“回放局部建图.sh”默认mapping，可暂停/重播/关闭。
包内固定版本通过16项只读挂载启用，实测启动及从头重置通过，重播新位姿回到局部原点；
仍依赖本机Jetson/ROS/现有依赖，不称跨平台独立包。原始6个bag及3段视频未改写。
当前回放service346773 active，session_20261101_175337，已通过包内入口启动；真实导航/
YOLO/BEV/四路采集继续inactive，无实车目标或速度。该条取代下方纯录制回放运行状态；
README及录包说明已更新，保留1027和其他改动，未提交或推送。

2026-11-01 用户要求关闭导航并复现清扫2。已正常live-stop并获板端guardian退出0，
停止实车YOLO/BEV/四路采集，四服务inactive；新建scripts/replay_cleaning_experiment.sh
及replay_cleaning_session.py，回放服务307243 active，最终会话
runtime/cleaning_replay/session_20261101_174503。独立bwrap网络仅lo，无串口/CAN设备，
私有11593 ROS master、18894 HTTP；图中数据来自录包，未运行定位/规划/清扫/识别后端。
原Qt显示地图/点云/TF/四路识别/BEV，另有暂停/继续/从头播放/原始Qt录像控制窗口。
BV02 JPEG、几何、检测不变，适配Qt墙钟时效与回放ID，保留原时间；从/localization
累积黄色估计轨迹（非规划路径/真值）。实际地图READY、帧递增，11项Qt报文检查和
报文等价/暂停/继续/重播核对通过；实读节点仅Qt/player/bridge/rosout，当前原速播放。
包内清扫节点全程IDLE、定位全程LOST，未录到自动清扫任务/规划路径，已向用户说明；
用户现场成功记录仍保留，未伪造任务终态。证据validation/cleaning2_replay_20261101/，
README同步回放入口。未修改原录包、导航算法/标定，未发实车目标或速度，未提交推送。

2026-11-01 用户确认“清扫结束”“成功”。已正常停止清扫2的ROS与视觉/Qt录像服务，
两服务inactive/MainPID0，3个ROS包、3个视觉包、3段Qt视频均封包保留，无.active残留。
rosbags/清扫2的recording.json与实验结果.txt记录成功，明确来源为用户现场反馈；
final_live_status.json保留停止时cleaner IDLE/active=false及定位LOST实读，不将用户
成功反馈等同独立定位/拾取指标验收。finalization_check.json记录索引/视频核查。
导航、Qt、相机、YOLO保持运行，未另发取消/目标/速度，未修改算法、提交或推送。
当前无实验录制，本条替代上条清扫2持续录制状态；清扫1失败资料继续保留。

2026-11-01 用户“开始清扫2”，按连续录制上下文新建实验录包，未替用户点击清扫。
rosbags/清扫2 -> localization/20261101_173738；ROS267739与视觉/Qt录像267771
均active，四路/识别帧及Qt录像持续写入、无错误；清扫1失败资料原样保留。
启动实读cleaner IDLE/active=false、可见0，定位LOST，已提示先恢复定位再开始清扫。
导航/Qt/相机/YOLO未重启，未发初值/目标/速度，当前清扫2持续录制，等待用户停止。

2026-11-01 用户“停止,记录失败”。已停止清扫1的ROS与视觉/Qt录像服务，均inactive/
MainPID0，所有bag封包无.active残留；本次结果写为失败（用户报告，具体原因待复盘），
原数据保留rosbags/清扫1，结果见实验结果.txt、recording.json，封包核查见
finalization_check.json。停止前cleaner为IDLE/active=false，因此未另发取消/速度。
导航、Qt、后台相机/BEV/YOLO保持运行。正常退出后systemd --collect已卸载录包unit，
旧脚本末尾重复stop报不存在；已改为仅对active unit停止，补齐会话日志保存，未影响
bag索引或连续录制。当前无录制任务，本条替代上一条“持续录制”。未提交推送。

2026-11-01 用户准备清扫，要求完整录包供后续Qt显示，并指定命名“清扫1”。已开始
独立全ROS录制220168及新增HTTP/Qt录像服务227717，持续运行，未结束录制。命名入口
rosbags/清扫1 -> localization/20261101_172946；ROS从17:29:46开始，修正兼容后的
视觉take从17:31:05开始，已明确通知用户录制就绪。新入口
scripts/record_cleaning_experiment.sh start [name]/status/stop，stop只封包不停止清扫。
保存MV01四路RGB/融合图、BV02同组四路识别及BEV报文到独立visual_*.bag，保留时间戳/
帧ID/SHA和配置；Qt窗口录像H264/5fps，每60秒分段。不是原生相机帧率同步无损采集，
互动式Qt回放尚需独立ROS/HTTP回放适配，录像可直接播放。Qt自带录包指示不跟踪该服务。
最初str.removesuffix与本机Python3.8不兼容已修复并只重启视觉录制，初次文件保留在
visual/根目录，当前正常take在visual/take_20261101_173105/；全ROS录制未中断。
已检查封包读取、报文SHA及视频编码，实时无流/录像错误。导航/Qt/YOLO未重启、未发
初值或清扫start；读到定位LOST已提示用户先确认恢复，清扫当时IDLE/可见目标存在。
README与录制目录自述已更新，当前仍持续录制，用户将通知何时停止；未提交推送。

2026-11-01 用户要求启动完整导航，并明确只在Qt显示融合BEV，不再弹出独立相机画面。
已启动真实会话session-20261101_165120-2，live20894、Qt21726、YOLO20843、内嵌
cleaner22220；四格采集39054/BEV39056以新增--headless运行，不构造GTK窗口，
bev_perception.sh默认后台模式，独立预览入口保留原用法，README同步说明。
启动时旧板端相机server777311残留持锁，经原stop.py正常结束后恢复；三组四路源
序号递增、CUDA best6/live、ZED NONE，实际Qt截图确认融合与识别画面持续显示，
窗口树无独立四格/BEV窗口。地图READY、CAN和MID360正常，motion_enabled=true；
FAST-LIO仍WAITING_INITIAL_POSE，move_base在等待map/base TF，尚不能宣称规划已就绪。
需用户在Qt设置真实初始位姿；未代设初值/发目标/开始清扫，清扫IDLE/active=false。
两Python语法、三shell语法、四路配置检查与在线链路核对通过；仅改显示启动模式，
模型/标定/地图/清扫算法未改，HEAL保持inactive。证据
validation/full_navigation_start_20261101_1651/。本条替代此前PID状态，保留1027及
其他工作树改动，未提交推送。

2026-11-01 用户进一步要求整个程序含Qt全部重启。已正常live-stop并收到旧板端退出
确认，再停止YOLO/BEV/四格，随后重新启动全部。新真实会话session-20261101_160719-2，
live2143194、Qt2143993、四格2143154、BEV2143156、YOLO2143166、内嵌cleaner2144162；
旧独立cleaner service已随旧live停止，勿误当新清扫节点未运行。Qt地图READY，三组
四路源序号递增，CUDA best6/live、ZED NONE；清扫IDLE/active=false、记忆字段存在。
原8月29日地图/单MID360/motion_enabled=true保持；FAST-LIO为WAITING_INITIAL_POSE，
需要用户在Qt重新设初始位姿。底盘反馈零速、指令链路新鲜，启动有一条既有VCU0x24
超时记录已留证；未代设初值/发目标/开始清扫或恢复旧任务。HEAL保持inactive。
证据validation/full_program_restart_20261101/，本条取代上轮“保留原Qt/导航定位”的
运行状态；本轮只启停程序及记录状态，未修改算法参数、提交或推送。

2026-11-01 用户要求重启实验。已正常重启几何BEV2134569、YOLO2134672及新版记忆
清扫节点2134848；Qt/导航1467434和四路采集1013642保留。3组四路帧序号递增、
CUDA best6约4.70fps、ZED深度NONE，map/base TF有效；清扫IDLE/active=false，
pending=0/visible=0，导航可用，待用户摆放垃圾并点击开始。没有恢复旧轮次或发送
清扫start/目标/速度，HEAL试验保持inactive。证据validation/bev_memory_restart_20261101/。
本条更新上述程序PID；未修改算法/参数或提交推送。

2026-11-01 用户决定继续YOLO清扫，反馈两件垃圾只扫一件、另一件移动中漏检后任务结束。
旧终态实读COMPLETE/通过1/跳过1；代码有2秒失检删除、接近后2秒未重检即跳过两处。
已增加任务内map目标记忆：当前可见仍2秒时效，本轮pending不因失检过期，规划/结束
依据pending；重检优先校正，仍漏检则按最后记录坐标清扫，保留碰撞及实际刷子轨迹判据。
未完成终态改PARTIAL，新增pending/remembered数量、未完成原因及逐目标日志；Qt通过
已有reason显示待处理/漏检数，无需重编重启。结束/取消后不建长期地图登记，下轮从当前
观测新建任务。19几何/关联+12隔离ROS检查通过，模拟第二个失检7.6s仍两目标通过。
只重载cleaner为2038256/IDLE、active=false，旧计数清零，未自动恢复旧任务。
原BEV窗口当时已停导致YOLO等待图像，恢复几何BEV2026854；Qt/导航1467434、四格
1013642、YOLO1875377不变，实读CUDA best6/live约4.07fps、当次0目标。HEAL试验
inactive/MainPID0，BPU锁可取得释放；源码资产保留。未发目标/速度/清扫start，原
模型/标定/遮罩/深度NONE/导航参数保持。尚待本场景实车拾取验收，非已实测扫净两件。
说明docs/BEV_TASK_MEMORY_20261101.txt，证据validation/bev_task_memory_20261101/。
本条替代下方HEAL预览active及旧cleaner PID；保留1027与其他未提交改动，未提交推送。

2026-11-01 用户提供Downloads/Heal-main.zip并要求部署BPU BEV看效果。已校验解压到
runtime/heal_source_20261101/Heal-main，实际HEAL0.6.0/configs/bev_vtv2_resnet50；
源码权限不再阻塞。新增独立HEAL预览，直接复用官方纯几何/中心解码方法，四路真实RGB
按各自标定缩放裁剪生成S16采样索引，官方六槽位HBM的两个空位在几何上排除。
J6M私有DNN/UCP3.15.8/HBRT4.11.11及常驻tensor executor实跑，14输入/6输出匹配；
后视沿用已有白色车体像素遮罩。四路逐一遮挡均改变输出，两个空位改图输出差0。
100帧实际输入profiling单BPU子图平均16.556ms；常驻调用中位17.241ms，含SSH98.756ms。
3项几何/量化/解码检查通过；固定回放组车旁0个>=0.1候选，全大网格39个远处自行车
pre-NMS候选。随后现场换位，在线出现bus误检；5527/5535/5542/5551组递增、请求到
解码中位195.12ms。不能当垃圾或定位精度通过。当前是官方交通权重的四实拍输入试验，
不是已训练/编译四路垃圾模型，不是新的RGB拼接；尚未部署官方旋转NMS。
独立autolabor-conbine-heal-bev.service/GTK窗口保持active，scripts/heal_bev_preview.sh
可start/stop/status，PartOf=camera-bev，关闭独立窗口也结束该BPU worker。
原Qt/导航1467434、采集1013642、BEV1875372、YOLO1875377及cleaner1712302未动，
原YOLO继续CUDA，ZED深度NONE；未发目标/速度/清扫start或新map垃圾点。
原生x86训练环境、同步米制垃圾标注、正式四路细网格垃圾HBM及地图精度仍待完成。
说明docs/HEAL_BEV_BPU_PREVIEW_20261101.txt，最终证据validation/heal_bpu_masked_20261101/，
初始未套新试验遮罩对照validation/heal_bpu_real_20261101/保留。未提交推送，保留1027。

2026-11-01 用户要求范围按车体四边向外各5m。已新增四向distance_from_edges_m配置，
物理边界front1.22/rear.52/left,right.40，实际观测X[-5.52,6.22]/Y[-5.40,5.40]m，
不包含导航padding。保持600方形等比例显示，侧向画布留白明确排除观测，GTK按边缘显示。
12项定位/边界检查及11项真实报文Qt检查通过；旧配置前后投影像素完全一致。旧投影组
11/12通过，固定点/浮点remap参考一项在修改前代码同样失败，未放宽或称全通过。
新版BEV1875372及YOLO1875377 active，四格1013642、Qt/导航1467434、cleaner1712302
不变；约4.7fps、投影31ms。五组实际边界验证通过，采样无目标，非5m精度验收。
未发初值/目标/清扫start/速度/机构命令，标定/模型/遮罩/深度关闭/导航配置保持。
说明docs/BEV_EDGE_RANGE_20261101.txt，证据validation/bev_edge_range_20261101/。
本条替代下方中心四向4m范围，保留1027及原改动，未提交推送。

2026-11-01 用户反馈后视不能点击清扫。后视plastic已识别，地面估计(-2.29,+.27)m，
但原BEV仅后2m，outside_bev_range使visible_count=0；非车体遮罩或导航未就绪。
已将四路范围统一X/Y[-4,4]m，600x600、1.333cm/像素，原图二维投影坐标不变；GTK
范围文字改读配置。中间600x800方案被Qt固定尺寸校验拒绝，已改上述正方形显示兼容，
未声称Qt支持可变尺寸。真实同帧回放及11项Qt报文检查通过，最终后视候选1个、
active=false、导航可用。仅重开BEV最终PID1811032；采集1013642、YOLO1473043、
Qt/导航1467434、cleaner1712302不变。未发清扫start/初值/目标/速度/机构命令，
未验证后视路径与拾取；原模型、深度关闭、遮罩、标定、导航参数保持。
说明docs/BEV_REAR_RANGE_20261101.txt，证据validation/bev_rear_range_20261101/。
本条替代旧BEV后2m/左右3m/1cm显示范围，保留1027及原改动，未提交推送。

2026-11-01 用户反馈前方已识别目标却不可达。实读front plastic约(3.60,+.56)m，
LOCALIZED/导航可用；发现move_base/GetPlan的Path外层frame为空、逐点均map，清扫节点
错误拒绝有效路径。已兼容外层空header，在逐点坐标系/数值/端点检查后补map，未改外廓、
避障或通过阈值。真实22点报文回放、5类异常拒绝、16项几何及11项隔离ROS检查通过。
只正常重载BEV清扫节点为autolabor-conbine-bev-cleaner.service/PID1712302，PartOf=live；
Qt/导航1467434、YOLO1473043、采集1013642、BEV1013644不变。现场实际_choose只读查询
选到约4.50m接近+通过路径，跳过为空；真实节点IDLE、可见1目标、导航可用，等待重新开始。
用户此前自行初始定位/执行并取消过覆盖；本轮未发初值/目标/清扫start/速度/机构命令。
说明docs/BEV_UNREACHABLE_FIX_20261101.txt，证据validation/bev_unreachable_20261101/。
本条替代下方等待初始定位及旧清扫节点状态；未提交推送，保留1027及原改动。

2026-11-01 用户要求现在开始测试。已停私有Qt/11587，live-start真实导航会话
session-20261101_135447-2（PID1467434），原地图/单MID360/motion_enabled=true；采集
1013642及BEV1013644不变。独立YOLO最初缺ROS Python依赖，bev_perception.sh新增run
加载现有环境，修复后PID1473043 active；隔离live内部systemd调用失败，本次用宿主
bev_perception.sh start恢复，该内部调用限制仍保留。四路CUDA best6约4.7fps、10组0目标。
起初雷达/CAN无数据，随后恢复，实读底盘/避障ready=true、MID360约10Hz、FAST-LIO健康。
实际刷子参考1.22、雷达Z.65、bodyTF Z-.60588及新外廓均已加载。最后仍等待真实初始位姿，
map/base未接通、清扫IDLE；未代发初值/目标/清扫start/非零速度/机构命令，10秒采样命令
均零。Qt/导航/相机/识别保持运行，尚未完成行驶/拾取验收；未恢复深度或换模型。
说明docs/BEV_CLEANING_TEST_START_20261101.txt，证据validation/bev_cleaning_start_20261101/。
本条替代下方导航inactive的运行状态；未提交推送，保留原工作树及1027。

2026-11-01 用户确认刷子在装置最前沿，base_link离地实测25cm，并要求核对官网。
官方参数/尺寸图确认M2原长1040宽700高430mm、离地间隙110mm，但尺寸图/ROS说明/
官方241125驱动均未定义base_link离地25cm；该值作为用户指定参考点实测值使用，
不称官方确认。已设两清扫配置参考1.22m，两个控制器去掉旧1m上限、保留有限非负
校验；MID360 Z=0.65m、FAST-LIO body->base Z=-0.60588m，平面及外廓不变。
16项几何、两模式launch展开、隔离旧视觉控制器初始化通过；Qt/识别重开1438895，
实读BEV清扫参考1.22/IDLE，采集1013642及BEV1013644不变。真实导航inactive，无
目标速度机构命令；雷达外参下次live-start加载。未接通四路无深度连续视觉伺服或
验证拾取。说明docs/VEHICLE_CONTACT_HEIGHT_20261101.txt，证据validation/vehicle_contact_height_20261101/。
本条替代下方待接触点/旧Z与旧1m上限状态；未提交推送，保留1027及原工作树。

2026-11-01 用户确认BEV左右中点、MID360、原底盘中心的XY投影重合，前加70cm清扫
装置、总宽80cm，雷达离地90cm。已写rig_to_base=[0,0,0]，MID360 X/Y=0/0；按原
配置前后各52cm，外廓改前1.22/后0.52/半宽0.40m，保留10cm余量；costmap/TEB/
覆盖几何及私有持久coverage相应字段同步，其他调参/地图不变。MID360自车裁剪前沿
改1.22m，未实车验点云。15项几何及静态地图/无图launch展开通过，Qt/识别重开
PID1367985、采集1013642/BEV1013644不变，实读平面外参configured=true、IDLE、
等待导航TF；真实导航inactive，无目标速度机构命令。仍缺base_link离地高度和新装置
实际接触点（已提问）；雷达0.90m仅确认为离地量，sensor_z仍旧1.0待测，清扫参考
仍旧0.52待确认，新装置清扫几何尚未配齐。若参考点>1m还需改两控制器
旧1m参数上限。记录docs/VEHICLE_GEOMETRY_20261101.txt，证据validation/vehicle_geometry_20261101/。
本条替代下方“rig/base仍空”状态；本地导航配置下次live-start带入，未切正式current。

2026-11-01 用户要求改回项目中的YOLO模型。Qt/独立感知/直接server默认后端已改cuda，
实际加载YOLO11-GAM best6.pt（SHA256 5efa...1f2d0f），本机Jetson GPU推理；未使用旧
不同权重的垃圾HBM替代此模型。保留四原图识别、BV02五画面、后视车体遮罩与地面定位，
深度仍关闭，阈值0.25/输入640不变。10组在线报文模型SHA/四图配对通过，Qt实际CUDA
报文检查及界面截图通过；约4.87fps、四路调用中位107.77ms，左视塑料瓶6/10组检出，
存在间歇漏检，非精度验收。Qt/识别PID1202867，四格1013642/BEV1013644未重启；
真实导航inactive，未发目标速度机构命令，标定/遮罩/清扫配置SHA未变。证据
validation/vision_yolo_switch_20261101/。本条替代下方默认FCOS状态，保留1027及旧改动。

2026-11-01 用户要求Qt视觉页同时显示四路识别及融合结果，并排除后视白色蘑菇头。
已新增五画面布局及同组BV02接口，默认进入视觉页，旧BEV页/接口保留；后视960x540
轮廓遮罩保存在config/bev_detection_masks.json，模型前置黑、模型后按中心/接触点/多数
覆盖过滤，Qt红色标示。真实J6M同图A/B中原toilet/sink车体误判最终移除，置黑后产生的
person框也由后过滤移除；前左右结果一致、左视瓶子保留，遮罩外bed等误分类仍存在。
25组在线BV02均有左瓶二维点，约4.17fps、单路模型调用中位4.262ms、四路131.455ms。
3项Python/11项Qt及GUI构建通过，真实五画面截图已检查。只重开Qt/识别PID1155648，
四格1013642/BEV1013644不变且active；深度关闭、真实导航inactive、清扫未执行，
rig/base仍待确认，未称米制精度或地图定位验收。说明docs/VISION_FOUR_VIEWS_MASK_20261101.txt，
证据validation/vision_views_mask_20261101/。保留1027及既有改动，未提交推送。

2026-11-01 12:23 用户要求启动融合BEV，准备在地面放垃圾测试识别定位。已启动
四格/BEV/Qt，PID1013642/1013644/1013649 active，五组四路源序号递增，FCOS BPU约
4.6fps，Qt接受新会话；ZED仍NONE。启动采样尚无瓶杯候选，不能当作摆放后的测试结果。
真实导航inactive，未发目标速度机构命令；当前保持运行，等待用户摆放实物。
证据validation/bev_trash_test_20261101_1223/，本条替代下方关闭状态。

2026-11-01 11:22 用户再次要求启动BEV。四格采集/BEV/Qt已启动，PID
971223/971225/971229 active；三组实读四路源序号递增，FCOS BPU出图且Qt已接受新会话。
ZED深度NONE，安装角度仍为实测原值，未应用上轮试调建议；真实导航inactive。
证据validation/bev_restart_20261101_1122/。随后用户再次要求关闭，已正常停止Qt/FCOS、
BEV和四格采集；相关服务inactive/MainPID0，本机/板端无对应进程，ZED/ISX/BPU锁均
释放，18882～18885及11587无监听。关闭证据为该目录shutdown/；当前保持关闭。

2026-11-01 角度分析后用户再次要求关闭程序和相机。Qt/FCOS、BEV和四格采集均已
正常停止，相关服务inactive/MainPID0；本机/板端无本次采集推理残留进程，ZED/ISX/BPU
锁释放，18882～18885及11587无监听。证据validation/bev_angle_review_20261101/shutdown/。
当前程序和相机采集保持关闭，替代下方分析时运行状态；未调整物理角度或标定参数。

2026-11-01 用户要求重新启动BEV并分析相机安装角度。已启动四格/BEV/Qt，PID
872814/872816/872825 active，FCOS BPU约4.6～4.7fps；20组真实报文/四路图已保存，
ZED仍NONE、/rgbd404，真实导航inactive，未发目标速度机构命令。观察到桶/箱/墙平面
投影拉伸，按实际K/高度计算首轮机械试调建议：前20度、左右35度、后35度（均水平
向下），未写入配置或假定机械已调整。仅俯角不能消除同一立体点的IPM误投；前视
提高到0.6～0.8m/俯30～40度为可选对照方案，需重测外参及车体遮挡。理想覆盖图不含
遮挡，非实测新视角/清扫覆盖。说明docs/BEV_CAMERA_ANGLE_REVIEW_20261101.txt，证据
validation/bev_angle_review_20261101/。本条替代下方相机关闭状态，当前保持运行。

2026-11-01 用户要求关闭程序和相机。已依次正常停止Qt/FCOS、独立感知入口、BEV、
四格采集；相关服务全部inactive/MainPID0，旧sender/link也保持inactive。
ZED与J6M相机/BPU锁均可取得后释放，18882/18883/18884/18885/11587无监听，
板端无本次FCOS worker及私有相机server，采集日志确认PAIRED_CAMERA_STOPPED。
这是软件停止采集并释放资源，不代表切断相机电源；未改模型/配置或启动导航。
证据validation/bev_shutdown_20261101/。本条替代下方相机/Qt保持运行状态。

2026-11-01 用户要求Model Lab FCOS结合BEV并使用BPU。已复用J6M FCOS-EfficientNet-B3
HBM（SHA1daa...d7fa）及原常驻适配器，新增fcos_bpu后端并设为Qt/感知入口默认，
四路RGB原图识别后地面投影/同类跨相机去重；BPU承担FCOS网络，几何BEV仍CPU，
不是学习式四路特征融合。ZED继续NONE/enable_depth=false，/rgbd404。COCO80保留原类，
scene_ground_objects显示全体，清扫接口ground_objects仅瓶子/杯子候选，其他物体不作垃圾。
Qt显示实际模型及候选说明。11项Python及8项真实报文Qt检查通过，30组/120次板端调用
中位4.25ms、四路含前后处理/传输130.20ms、约4.74fps；后续正式显示约4.86fps。
前视检出雨伞，后视圆盘/右视杂物有误判，未检出瓶杯；不称垃圾专用精度/米制误差通过。
只重开Qt/识别PID794172，采集768840及BEV768842不变；真实导航inactive，清扫IDLE/
active=false，rig_to_base_xyyaw仍空。未发目标速度机构命令，未恢复深度或改源工作树。
说明docs/BEV_FCOS_BPU_20261101.txt，证据validation/bev_fcos_bpu_20261101/。
模型使用已安装旧DNN3.14.5/私有HBRT4.9.2；HEAL精确前后处理等价性未独立验证。
本条替代下方默认CUDA状态；1027分支/其他未提交改动保留，未提交推送。

2026-11-01 用户明确ZED与BEV深度融合很奇怪，“不要这样做，不要深度”。已彻底
撤回在线深度路径：SDK DEPTH_MODE::NONE及runtime.enable_depth=false，实际查询
getInitParameters确认关闭；删除RGBD采集/接口/深度融合分支和启动时深度库构建，
四路恢复RGB地面投影，single_source及垃圾点去重保留。历史深度试验文件/证据保留，
当前入口不加载，不因下方旧记录自动恢复深度。Qt/GTK已同步且真实重开，四格768840/
BEV768842/Qt768846 active，约4.98fps、投影28~30ms；四路序号递增、/rgbd404，
8项真实报文Qt检查通过。说明docs/BEV_NO_DEPTH_20261101.txt，证据
validation/bev_no_depth_20261101/。模型/阈值/标定/导航未改，未发目标速度机构命令。
本条替代下方深度启用状态；未提交/推送，保留1027与其他改动。

2026-11-01 用户质疑周围杂物很多却0目标。实读在线best6四路原图框全部为空，
rejected_localizations为空，故不是定位/去重过滤掉目标。保存当帧原图离线探测：
640输入降到0.05仍四路0框；1024输入仅前视地面亮斑paper=0.1495、后视白圆盘
metal=0.1263两个低分候选，均低于在线0.25，不能当可靠垃圾检测。当前五类材料
模型没有单独的垃圾桶/雨伞/托盘类别，对眼前杂物场景的检测能力未达成用户预期。
证据validation/bev_detection_review_20261101/，含真实原图、在线报文和低阈值框图；
本轮只诊断，在线模型/640输入/0.25阈值及相机/导航状态均未改变。

2026-11-01 用户要求解决前视觉相机垃圾桶拉伸。已启用ZED ULTRA双目深度，同一grab
的左目RGB/毫米轴向深度通过18885/rgbd配对，原/frame兼容；front_depth_enabled=true。
前视所属网格改实测3D点X/Y正交投影+最高表面z-buffer，CPU原生加速，不再地面拉伸桶身；
不可见/无效深度处黑色，仅1像素点绘制扩展。侧后算法/外参/所属区域未变；前视元数据
使用SDK实际校正内参。不是补全桶形/地面，也没修改垃圾接触点算法或宣称地图定位通过。
5项深度、24项原地面及8项Qt检查通过，同图原生/参考像素完全一致。实桶可见表面
X中位1.926m为深度估计，非独立真值或完整桶占地尺寸。原生回放54.15ms；线上投影
约54ms、四路识别约5fps。证据validation/bev_front_depth_20261101/，说明
docs/BEV_FRONT_DEPTH_20261101.txt。启用深度时重开过四格采集，最终四格716025/
BEV738788/Qt738792 active；旧sender保持inactive，未动导航/控制/时钟，未提交推送。

2026-11-01 用户进一步要求消除重叠、以二维垃圾定位为主。四路BEV改single_source，
每格按几何采样密度选一路图像，消除加权双影；映射/支持范围/盲区不变，三路默认
weighted保留，四路完整原图仍识别。地面去重增加15cm内双向原图框核对(3px容差)，
垃圾材质分类不一致不再单独制造重复点；保留每组最多一个同相机观测及完整组内核对。
Qt显示唯一二维目标与合并计数。24项几何/协议、8项Qt报文检查通过；同图61815个
重叠格单路供图，投影27.69->27.96ms，非地面拉伸仍存在。已经在线重开BEV/Qt，
四格源PID669916不变，BEV696187/Qt694295，约4.75~5fps；采样仍0目标，实物交界
去重/二维精度未验收。未改清扫管理器旧20cm关联、导航/控制或rig/base外参。
说明docs/BEV_OVERLAP_FIX_20261101.txt，证据validation/bev_blending_20261101/。
相机保持运行，未发目标/速度/机构命令，未提交/推送。

2026-11-01 用户要求启动查看效果，已通过camera_surround.sh start打开四格采集、
BEV与Qt，默认CUDA best6.pt。服务PID669916/669918/669922均active，四路源序号
连续递增，识别约5.0fps、四路调用106~111ms；Qt真实接收并显示新原图识别/地面
投影结果，采样时0目标。证据validation/bev_ground_live_20261101/，含3次序号、
源元数据与Qt截图。相机现保持运行，替代下方“相机关闭”状态；未启动真实导航、
发送目标/速度或机构命令，定位误差与新rig/base对齐仍待实测。

2026-11-01 用户表示不再纠结复杂环境，目标是BEV效果、垃圾识别及二维定位，可用BPU。
当前入口已改为四路原图识别、相机光线与地面相交、跨相机观测合并，再在BEV绘制米制
点位；默认沿用Jetson best6.pt，可选BEV_DETECTOR_BACKEND=bpu调用已有垃圾HBM。
J6M真实原图推理/HTTP回放贯通，单路vendor约6ms，四路完整调用中位145.83ms；CUDA
113.69ms。权重不同且测试不是受控A/B，不能将BPU核时延当完整链路加速比例。
20项几何/协议及8项Qt检查通过，Qt已构建但未启动；相机继续inactive，未动导航。
当前是观测融合而非学习式四路特征融合，不需要先完成x86/HEAL；原研发资产保留。
20张旧标注诊断BPU匹配19/38、CUDA20/38，训练重叠未知，不当作实车识别精度；
四路实拍回放没有垃圾检测，不能称真实正样本定位验收。输出为相机组地面接触点估计，
重装rig/base对齐仍空、曝光同步未验证，米制误差/地图稳定性/采集到map时延未测。
说明docs/BEV_GROUND_DETECTION_20261101.txt，证据validation/bev_ground_detection_20261101/。
保留1027与旧改动，未提交/推送，未发送目标/速度/机构命令。

2026-11-01 用户要求协助解决x86环境，确认有Intel/AMD Windows10/11电脑。
已准备WSL2 Ubuntu22.04说明及本地迁移包，包含官方4.11.11 compiler/march轮子、
固定六路BEV deploy BC、官方run_docker.sh及独立CPU环境/编译脚本；尚未连到用户
Windows电脑，未声称原生x86安装或编译通过。优先该电脑，无需先租云端或配GPU。
本机另只读复用旧工程QEMU/Box64与x86 Python，私有安装新4.11.11轮子；QEMU
真实import及官方BC的14输入/6输出读取通过，未做完整编译/训练；Box64新版本符号
hbmarchGetMarchConfigByName解析失败，证据保留。仿真不计原生x86验收，旧源树未写。
脚本tools/bev_feature/x86_{probe.py,setup.sh,compile.sh}与pack_x86_compiler.py；
说明docs/X86_WINDOWS_SETUP_20261101.txt，证据validation/x86_solution_20261101/。
相机/导航未启停，未上传SDK或创建云资源。保留1027及旧改动，未推送。

2026-11-01 用户提供 OE3.9.1 py310 开发包并确认先用官方 Hugging Face 仓库。
包已解压至 runtime/oe391_20261101/，wheel 实检 compiler/march4.11.11、plugin3.3.10，
均 x86_64；官方固定 revision 浮点/HBM/三个BC及许可文件已下载并校验。未取得HEAL0.0.2，
GitHub仍Repository not found；当前主机Jetson，无可访问x86环境，未启动OE容器或正式编译。
新SDK七个ARM库私有上传/tmp/conbine-oe391-YSqnpbu5，DNN/UCP3.15.8/HBRT4.11.11实读，
复用旧hrt_model_exec跑100帧，BPU16.36031ms/模型调用16.41243ms，一个BPU子图。
旧常驻程序因固定版本拒绝，新代码支持编译时SDK版本并以新头文件重编，J6M实际14输入/
6输出通过，10次vendor均值16.7451ms，有限/重复差0。原构建默认3.14.5保持，未切换在线库。
新增SDK/容器检查、官方BC编译准备和板端复测工具；3项逻辑检查通过，x86编译尚待执行。
四路相机/BEV/sender/link/receiver保持inactive，两端时钟保留，未改变导航/车辆控制。
仍缺HEAL/x86运行环境、同步米制标注与重装rig/base对齐；不能称四路垃圾BPU已交付。
记录docs/OE391_SETUP_20261101.txt，证据validation/oe391_20261101/。保留1027及既有改动，未推送。

2026-11-01 用户询问软件关闭相机并要求协助，已正常停止四路采集、BEV预览及旧
ZED sender、camera-link和板端receiver，均inactive/MainPID0；ZED与ISX相机锁
均释放，18882/18883/18884/18885无监听，板端记录PAIRED_CAMERA_STOPPED且PID文件
已移除。保留两端时钟服务；未改导航/底盘、配置或物理供电。证据
validation/camera_stop_20261101/。此条取代下条四格/BEV仍active的运行状态；
当前组合尚未做12小时连续运行验收。

2026-11-01 用户要求先按现有资源优化。已优化 ground_bev 固定权重/可见区/定点
remap与有效ROI，BEV每帧缓存一次JPEG，PNG导出转为最多一个待写快照的后台线程。
同图对照投影中位98.94->30.20ms，单路投影/可见区一致、融合最大差1灰度；在线
处理中位96.17->33.01ms，约4.9fps，仍为5Hz配置。14项几何/协议及2项写盘检查通过。
只重启BEV显示(PID507070)，四格源PID303816未变，外参/地图/运动设置未改。
新增可复现投影/在线性能和旧垃圾HBM诊断工具；J6M旧单类HBM在20张当前BEV上推理
完成，vendor_infer中位6.296ms、P95 6.450ms，20张均无>=0.25框，无精度真值。
旧HBM源checkpoint指纹与当前best6不同，未切换在线模型，不是四路BPU特征融合。
首次试验因camera-link自动重启receiver取消stop，已保留失败证据；修正后仅测试期间
暂停旧link/receiver并在finally恢复active，时钟和四路采集未停。正式current未改，
未启动Qt/YOLO/导航或发目标/速度/机构命令。HEAL/匹配x86环境、同步米制标注与
新rig/base对齐仍缺。说明docs/BEV_OPTIMIZATION_20261101.txt，证据
validation/bev_optimization_20261101/。保留1027分支与此前未提交改动，未推送。

2026-11-01 用户指定检查/home/slam/horizen-ch。已核查底层SDK：有BPU/UCP示例、
ISX031驱动/同步配置、全局时间源/Timesync、GDC拼接及六路BEV-CFT nash_m HBM；
其中complex_scene_test/hrt_model_exec/j6p/lib的7个库与当前私有runtime_4_9_2的SHA
全部一致，DNN头文件也一致。不同示例另有HBRT4.4.2，不能混用；未找到HEAL源码或
OE3.9.1训练编译包。板端只读globaltime=2(RTC)、phcindex=0；image_info_t明确tv是
HAL取帧时间，不能替代曝光。RX1/max96712/ISX031参考与实车触发脚/模组配置不同，
未直接覆盖或宣称曝光同步成功；ZED跨主机时间映射仍未验证。未改SDK、运行库、
相机服务或时钟配置。清单docs/HORIZEN_CH_BEV_RESOURCES_20261101.txt，证据
validation/horizen_ch_resources_20261101/。

2026-11-01 用户要求四路特征BEV垃圾中心定位、J6M BPU加速及独立RViz地图标点，
后续确认正式训练/量化/编译在x86_64，OE3.9.1、HEAL0.0.2、plugin3.3.10、compiler4.11.11。
本机实为Jetson AGX Orin；板端hb_version=J6M_Matrix_V2.0。GitHub SSH身份Doribelove
已认证，但HorizonRobotics/Heal的SSH ls-remote返回Repository not found，尚未取得源码；
本机及Docker未找到匹配OE开发包。官方固定revision六路HBM大小/SHA通过，私有4.9.2
runtime实际加载及100帧profiling通过：BPU16.5421ms、模型调用16.6277ms，一个BPU子图，
不能称为本车四路垃圾性能。常驻tensor executor新增S16 SCALE采样输入/量化元数据，
板端14输入/6输出与重复输出验证通过。测试暂停旧receiver并恢复active；四格/像素BEV
持续active，正式current未变。新四路浮点原型在Jetson通过真实图像前后向及ONNX检查，
未训练、未载官方权重、未完成HEAL距离topk/BEV encoder移植或垃圾HBM；没有替换旧预览。
新增独立/fod/bev观测/采集时刻TF/map跟踪/RViz标记，实际私有11591合成20帧回放通过，
不恢复旧Qt地图垃圾页面。6项几何/评价与14项tensor桥检查通过。实拍四图时钟仍未统一，
rig/base新平面对齐、共同实测地面点、同步四视图米制垃圾标注均缺；图中参考点为计算点，
没有实车交界去重/地图稳定性/定位误差或端到端延迟验收。正式训练限定x86；未发任何
车辆目标/速度/机构命令，测试ROS会话收尾停止。说明docs/BEV_FEATURE_J6M_20261101.txt，
证据validation/bev_feature_20261101/。本轮修改未提交/推送，保留既有1027分支与旧改动。

2026-11-01 用户提供重装外参并澄清角度指镜头主光轴：左右/后高0.80m，左右间距
0.43m且中线对称，后在中点后0.24m；前在中点前0.96m、高0.32m；主光轴下俯
左右22度、后15度、前0度。相机组地面原点仍在左右中点正下方，X前/Y左；左右
y=+/-0.215m，yaw按朝车左/车右取+/-90度，后yaw180，前yaw0，左右翻正180度。
三/四路配置均更新，移除旧前视IMU姿态及旧安装遮挡掩膜。旧左右Flash内参与当前
端口互换，已重新读Flash生成私有硬件GDC包runtime/surround_recalibrated_20261101/，
板端同名/map/conbine_camera/目录，入口默认更新。四格源服务和BEV服务均active，
四路源递增、新参数SHA及真实融合核对通过，约5.1fps，13项几何/协议检查通过。
旧camera-connections数字口服务已正常停止，由标准four-camera-view替代；ZED sender
仍由四格窗口持锁期间暂时停止，退出恢复。未启动YOLO/Qt清扫、导航或机构控制。
相机全部重装后，新中点与MID360的垂线关系待用户回复；旧rig_to_base=[0.20,0,0]
已备份并清空，不将本次相机组几何当作车体平面对齐或实测米制精度验收。
证据validation/camera_geometry_20261101/，说明docs/BEV_GEOMETRY_20261101.txt。
本条替代以下旧安装参数、旧服务及旧外参有效性状态。

2026-10-31 用户明确RX1端口0=左、1=右、2=后，0/1原图倒置。已保存独立
config/camera_connections.json并由当前四格预览读取，窗口按前/左/右/后标注，
左/右像素旋转180度且状态记录camera_role、preview_rotation_deg；后视保留原方向。
私有预览已重开、4路连续帧和实际翻正画面核对通过，仍用上述233137运行目录；
证据validation/camera_orientation_20261031/。本条替代下条“未确认映射、未旋转”
状态；仅端口与预览方向已确认，新安装的米制外参仍待测量，旧BEV外参未启用。

2026-10-31 用户说明所有相机均已连接并要求打开，重新探测RX1的0、1、2号口均
启动成功、读到各自Flash内参，加上ZED共4路实际持续出图；3号口返回-3505。
四格仅显示实际4路，按数字端口标注，未确认新左右/后视映射，未旋转鱼眼或套旧
GDC/BEV外参。原预览服务保持active，当前runtime/camera_recheck_20261031_233137/，
证据validation/camera_connections_20261031_233137/；未启动导航、BEV、YOLO或清扫。
本条替代下条的3路接线状态。

2026-10-31 用户换接后要求复查，最新RX1的0、1号口均启动成功且实际持续出图，
加上前视ZED共3路；2、3号口仍返回-3505。数字端口预览服务保持运行，已切换到
runtime/camera_recheck_20261031_225641/；原始鱼眼未旋转，左右映射与新安装标定
仍未确认。新证据validation/camera_connections_20261031_225641/。本条替代下条
“只有RX1/0出图”的上次接线状态，不据此断言原接口已损坏。

2026-10-31 用户明确所有相机位置及接口均已变化，当前连接前视ZED及左右两台相机，
本轮只做接线检查。旧相机端口对应、安装位姿及rig_to_base_xyyaw均作为历史记录保留，
不能当作新安装的有效标定。已打开数字端口原始预览，ZED(23748636)和J6M RX1/0
两路持续更新；RX1/1、2、3启动返回-3505，RX0、RX4初始化返回-3601，另一台尚未出图，
不能由此认定物理接口损坏。鱼眼保持未旋转、未套用旧GDC/BEV标定的原始方向。
当前autolabor-conbine-camera-connections.service运行；占用ZED期间暂时停止旧sender，
关闭窗口或正常stop该服务会释放相机并恢复原先active的sender。没有启动导航、BEV、
YOLO或清扫；截图及连续序号证据validation/camera_connections_20261031_225020/，
私有运行文件runtime/camera_recheck_20261031_225020/。详见docs/CAMERA_CONNECTIONS_20261031.txt。

2026-10-29 用户明确左右相机连线中点与雷达中心的连线垂直于底盘平面，故两者
底盘平面X/Y重合。已依据现导航MID360-in-base=(0.20,0,1.0)m的平面分量，将
BEV rig_to_base_xyyaw保存为[0.20,0,0]（末项yaw，不是Z）；沿用车前X/车左Y方向，
不使用或推算底盘离地高度。launch展开及前/后点转换核对通过，重开私有Qt/YOLO
显示会话后实读参数一致、rig_to_base_configured=true，状态“平面外参已配置，等待
导航定位TF”。四格/融合PID未变，真实导航inactive、清扫IDLE/active=false，未发
目标/速度/机构指令。证据validation/bev_rig_xy_20261029_215635/。本条替代下方
“平面外参仍空/待用户确认”的当前状态；米制精度与拾取效果仍非实车验收。

2026-10-29 用户要求删除Qt“BPU预览”页，以BEV视野清扫替代并适配已接入的后视。
已删除独立BPU页及其订阅/原始帧缓存，唯一BEV页放在原入口位置；综合页复用同一BEV
识别图并链接该页。清扫入口默认选四路配置，原camera_bev.sh三路默认仍保留；检测JSON
及清扫状态按实际来源显示4路环视，新增导航可用性展示，没有增加运行门或修改原控制。
Release及91项相关检查通过，只重开Qt/YOLO私有11587显示会话，四格源与BEV融合PID未变。
实读4路front/left/right/rear、清扫IDLE/active=false、rig_to_base_xyyaw仍空、导航不可用，
真实导航服务仍inactive；没有启动实车导航或发目标/速度/清扫机构指令。
用户追问高度：左右0.71m、后视0.80m已用于地面BEV；没有查到base_link到地面的独立
实测高度。MID360相对base_link的z=1.0是坐标偏移，旧zed_mount.yaml明确非地面高度；
M2 odom的z=0是二维约定，不能当测量值。仍缺BEV到底盘的平面原点对齐，机构自动
控制未接入，不宣称完整自主拾取清扫。说明docs/BEV_SURROUND_UI_20261029.txt，证据
validation/bev_surround_ui_20261029_213616/；本轮未提交/推送，保留此前四路改动。

2026-10-29 用户继续确认后视水平朝后、下俯0度、不倒装，并要求实际融合。
four_camera_bev.json后视位姿已完整保存：[-0.53,0,0.80]米、yaw180/pitch0/rotate_180=false。
真实四路BEV及原Qt/YOLO已启动并验证，约4.9fps，四路源序号递增，后视对应RX1/2。
新增本机127.0.0.1:18885/frame复用四格窗口持有的ZED SDK图像，保留SDK源时间；
四路BEV用--reuse-capture读已有18882/18885，不重复打开相机或停止该源服务。
camera_surround.sh start会自动启动四格源服务、融合及原Qt，三路原参数和默认入口保留。
Qt启动页按bevPreviewPage对象名定位，顶部和状态显示实际4路；GTK显示后视高度0.80/俯角0。
当前四格、BEV GTK、原Qt三项service均保持运行，ZED旧sender仍按原交接约定暂时停止，
关闭四格窗口才释放相机并恢复。导航/底盘/目标/速度/清扫未启动，Qt私有master11587。
同步和独立米制精度仍未验收；水平后视在当前120度透视图中，镜头后约0.82m以内地面
不在画幅中，BEV保留黑色盲区，墙/箱等立体物体会按平面假设拉伸。
证据validation/four_camera_fusion_20261029_192536/，含实际四路源/位姿/同帧YOLO验证和截图；
当前融合输出runtime/surround_rear_20261029_2/bev/。本条替代下方缺角度及未融合的历史状态。

2026-10-29 用户补充后视安装位置：左右相机中点后方53cm、离地80cm、正对后方。
已写入four_camera_bev.json的rear.position_ground_rig_m=[-0.53,0,0.80]及yaw_left_deg=180。
下俯角和是否倒装仍待回复，pitch_down_deg/rotate_180保持null；四路原视角预览继续运行。

2026-10-29 后续用户要求打开各个画面。新增scripts/four_camera_view.sh及GTK四格预览，
J6M复用上述_2私有GDC包的0/1/2，前视通过本机ZED SDK直连HD720/15fps、depth=NONE显示。
因原17446预览无帧，本次按用户打开相机的范围临时停止j6m-b-camera-sender.service，
取得其原camera.lock后显示；关闭窗口释放ZED并恢复此前active的sender，已实际stop/恢复/
再次start验证。clock/link/板端旧receiver未启停，导航和控制未启动。
当前autolabor-conbine-four-camera-view.service保持active，四格均连续出图；左右沿用原
180度翻正，后视提供仅显示旋转开关，没有改安装外参。截图与源序列证据在
validation/four_camera_view_20261029_191258/，当前状态/窗口截图在runtime/four_camera_view_20261029/。
本条是最新预览状态；前一条ZED503指原BPU预览接口，不表示本次直连前视无画面。

2026-10-29 用户要求在本合并目录加入第四路后视。保留原三路参数，新增
config/four_camera_bev.json、camera_surround.sh，以及按配置处理三/四路的采集、
地面投影、YOLO报文与Qt显示。J6M RX1 0/1/2三路已重新读Flash、生成各自GDC LUT，
实际960x540 GDC同源取帧及连续序号通过；新候选在
/map/conbine_camera/surround_rear_20261029_2/，首个同名前缀目录的VIO节点名失败证据保留。
新增2号口拟对应后视，安装位置/高度/yaw/俯角/倒装尚待用户确认，四路配置这些字段保留null；
不得把测试夹具中的后视位姿写入真实配置。原三路check通过，四路check明确报缺后视参数。
Qt构建、13项几何/协议及6项Qt报文测试通过，但没有真实四路BEV融合或Qt四路画面验收。
现有ZED进程仍运行，其17446预览当次返回503，接收端记录frame_age_out_of_bounds；
本轮未改其时间规则/配置或启停旧服务。临时GDC诊断已关闭、相机锁释放；没有启动导航、
清扫、录包或车辆运动，未提交/推送。续接见docs/FOUR_CAMERA_SURROUND_20261029.txt。

2026-10-27 用户要求先保存当前工作到1027分支，再删除旧垃圾地图标注/Qt页面，
改为三路BEV视野内垃圾逐步清扫。已先创建1027并提交保存点48b39af，随后在该分支
完成本地开发：删除旧待清扫垃圾页面、点位注册表、单点清扫节点/服务和旧专用地图
定位发布；新BEV页面接入米制相对位置、开始/停止、滚动可达排序、接近后再次观察、
前进清扫段和实际轨迹通过判据。使用现有导航桥/普通导航，不发布新速度或改变原调参。
用户明确回复“外参先预留，后续再提供，现在先用3路BEV”；真实rig_to_base_xyyaw=[]，
缺外参仍显示BEV识别，不能用零外参伪造map目标。清扫机构原本未接入自动控制，
本次仍如实区分轨迹通过与实际拾取。仅本地构建/隔离验证，未部署、启停实车或发运动
目标/速度。说明docs/BEV_VISIBLE_CLEANING_20261027.txt，证据validation/bev_cleaning_20261027/。

2026-10-26 用户明确要求部署到J6M。五项连续性修复已部署私有目录
/map/conbine_navigation/session-20261026_221305-816370/；TEB库、覆盖脚本、转发器、
launch/配置/插件描述SHA逐项一致，本机M2新驱动SHA与已测构建一致（M2仍接本机）。
板端隔离覆盖172/转发5/TEB23/M2转换14，共214项通过；本地契约15项此前已通过。
原持久coverage/transit/hybrid调参SHA和正式current未变，方向500、前视1m、失败等待
3秒、单MID360、原8月29日图及motion_enabled=true保留。部署前已保存参数/日志及
旧M2运行二进制，再live-stop正常停止旧会话。当前服务inactive/MainPID0、板端无
11583/11681监听；未启动新版、恢复旧任务或发送初值/目标/速度，不能称实车效果验收。
证据validation/navigation_continuity_deploy_20261026/，说明
docs/NAVIGATION_CONTINUITY_FIX_20261026.txt；本条替代下文“仅本地未部署/旧进程仍运行”状态。

2026-10-26 用户在了解M2 ROS驱动的零速保持转角改动后，确认“就先按照这样来改动”，
按下条五项方案完成本地收尾，最终源码/二进制SHA与已通过的229项检查记录一致。
当前运行版本仍旧会话，未因这次确认自动部署、重启或开展实车动作。

2026-10-26 用户希望一次修改多个相关问题，已完成本地五项修复：TEB方向错误后下一
有效解立即恢复（去掉连续5次等待）；Hybrid参考切换删除固定两周期归零，但丢弃旧
参考指令、原有安全/时效判据保留；M2 ROS驱动普通零Twist保持转角且速度仍0，显式
转角0仍回正，未改CAN协议/固件；短换挡段动作位置容差取原配置与段长20%的较小值
（30cm段为6cm），同时用于提前到达判断与TEB目标；清扫前连接失败保留本线跨窗口
自动重试，不再先跳线。500权重、前视1m、3秒controller_patience、原急停/超时均保留。
ARM64构建及229项检查通过（覆盖172/转发5/契约15/TEB23/M2转换14），记录的13个
过早成功位置均不在新完成窗口内；不能称闭环顿挫已解决，也未实现完整移动中后台换路。
用户随后问“改了底盘驱动？”已明确说明：确实修改本地m2_driver.cpp/辅助头并重编译，
目的仅为普通零速不回正。当前旧M2进程430041仍为20:39:55启动版本，服务429225
仍active，J6M旧会话未换包；本批未部署/重启/发速度或目标。下次正常live-start会带入
本地新库/脚本/驱动。说明docs/NAVIGATION_CONTINUITY_FIX_20261026.txt，证据
validation/navigation_continuity_20261026/。下文“尚未修短段/接入分支”是旧源码状态。

2026-10-26 20:50 用户要求结束录包并分析。录制节点已正常shutdown、11包索引可读、
无.bag.active，服务已自动回收；脚本末尾systemctl stop的not loaded不是录包失败。
633.140秒、874133消息、110话题、5.267GiB。导航保持运行，未改控制或发目标/速度。
本轮任务20:44:49.369～20:49:29.486，约280.12秒，4线/8段COMPLETED，无人工暂停，
最后有效活动面积57.84/60.74m²=95.23%；终态清理面积归零，不可写成覆盖0或100%。
旧2秒低进展取消0次；Hybrid149.25秒中最终零指令50.50秒（含正常等待），缓存后缀
接回失败16条、方向不符19条（转场15/清扫4），实际转场权重500。本轮明确找到13段
约0.30m短倒车均SUCCEEDED，但实测净位移4.3～10.2cm；换挡点位置容差0.25m，
缓存连接要求弦误差<=5.7度，实际失败9～44.2度，引起剩余转场重算。不可全归底盘故障。
实际轮角同侧打轮-回正-再打轮4次（上轮31次，但区域/速度不同，非受控A/B）。
CAN接收0x24超时27条、活动期15条；/cmd_vel录包接收间隔6次>200ms、最大250.7ms。
尚无TX逐帧时序，不能由录包间隔锁定发送/USB/VCU根因。原始监控386帧未见刹车/过流
位变化。报告、6组曲线、CSV与复算脚本在该数据目录analysis_coverage/，说明以
实验分析报告.txt、current_run_findings.json及修正后的metrics.json为准；原初算保留。
仅离线分析，未修换挡点/缓存连接或清扫前有限重试分支；替代下条“正在录制”的状态。

2026-10-26 用户希望直接跑一次覆盖分析，已通过live-start启动新版真实会话
session-20261026_203946-2，Qt打开，录制服务active，数据rosbags/localization/20261026_204006/。
保持当前代码/调参，实读controller_patience=3、转场方向权重500、前视1.0m、
motion_enabled=true，单MID360与原8月29日地图。15秒只读采样及首个已关闭60秒包读检
通过：51话题75882消息，含点云/IMU/TF/轮速/转角/控制器监控/最终指令/CAN接收；
录制全部及未来话题。地图文件和启动参数另存coverage_experiment/。
最新观察WAITING_INITIAL_POSE、覆盖IDLE/active=false、底盘与MID360避障ready=true，
需要操作者在Qt设置真实初始位姿并选区执行；未代替用户发初值/目标/速度或恢复旧任务。
启动日志发现VCU 0x24的200ms控制超时记录，已保留，不能将ROS发布频率当实际发送证明。
本轮未新增CAN TX逐帧记录，已有/canbus_msg是接收侧；通信根因仍需后续时间证据。
未修清扫前接入失败的有限重试/部分完成分支；本轮按当前版本记录，不声称已完整修复。
证据validation/coverage_restart_20261026/；本条取代下文“导航停止、尚未启动”运行状态。

2026-10-25 用户要求从当前位置向前接入剩余清扫线，并修改部署到J6M。已将入口与
恢复改为共用前进接入：可直接接上则继续，否则复用Hybrid/解析连接至原线前方，
不强制返回线头、不因旧25度/20度不一致直接人工暂停；滚动转场允许向前交接。
原线端点、路线顺序与事件触发保留，覆盖只计真实轨迹，不将跳过区域冒充已扫。
同时部署此前本地删除2秒/0.1米早取消与controller_patience=3秒的修改；后者仅指
连续控制失败等待，不能覆盖所有有效低速命令执行不动，也不是每3秒重规划。
已上传私有目录/map/conbine_navigation/session-20261025_182936-706299/，脚本/launch/
配置/TEB库SHA回读一致；本机状态机168项/契约15项、板端隔离状态机168项及原地图
记录姿态的原生前进连接验证通过。持久调参SHA与正式current均未变，保留方向500、
前视1.0m、单MID360、原8月29日图、motion_enabled=true；没有新增速度或运动门。
旧真实会话已由live-stop停止，当前服务inactive/MainPID0、板端无导航监听，新包未
启动、未恢复旧任务或发送初值/目标/速度。本条取代下文“仅本地未部署/旧会话仍运行”
状态，不能将静态验证说成实车顿挫已解决。说明docs/FORWARD_SWEEP_REJOIN_DEPLOY_20261025.txt，
证据validation/forward_sweep_rejoin_20261025/。

2026-10-25 普通点到点低速设置只读核查：launch/YAML虽写min_vel_x、
min_vel_x_backwards（均0）、min_vel_theta（-1.5），当前TEB配置结构/读取/速度边
不使用这些参数，不能仅改ROS参数就声称最低速度生效。已有oscillation_recovery=true，
10秒期望命令缓冲、归一化有符号均值阈值0.1/0.1且要求角速度符号多次改变；
恢复仅偏好一个转向方向，不直接触发全局重规划，也不能识别所有恒定小速度。
GPS近目标减速器当前MID360模式关闭。说明docs/ORDINARY_TEB_LOW_SPEED_REVIEW_20261025.txt，
证据validation/ordinary_teb_low_speed_20261025/；本次未新增或改动运行控制。

2026-10-25 用户提醒旧低速不可执行问题后找到明确历史：8月31日指令平均0.028m/s、
轮速0.002m/s且长期无进展；9月1日记录低速/大角速半径约0.197m、TEB仍报告有效。
物理低进展恢复曾用于这类有效命令却卡滞，2秒一刀切不适配与该兜底职责有用应分开。
下条本地“删除早取消+3秒controller_patience”不能覆盖持续SUCCESS小速度不动，
不得宣称完全替代所有物理卡滞检测。当前已有最小半径输出限制，旧根因不能照搬；
本轮还有-0.30m/s指令但实际移动少，不能全归小速度死区。未部署、未新增最低速度或门。

2026-10-25 后续用户选择TEB连续无有效控制等待约3秒。已完成本地修改：
删除coverage_manager中“实际进展2秒不足0.1m就cancel并重试”链路及废弃时间参数，
navigation_j6m.launch的controller_patience由10改3；不是增加零速门，也不是每3秒重规划。
保留原进度/完成/偏离跟踪、避障急停、固定挡位、整段总超时；剩余
hybrid_no_progress_distance_m只用于已完成rolling chunk的独立校验，不是执行中短时打断。
隔离状态机164项、契约15项通过；3个新子场景用旧方法验证均失败、用新方法通过。
真实启动launch离线展开3.0，证据validation/teb_control_patience_20261025/，说明
docs/TEB_CONTROL_PATIENCE_FIX_20261025.txt。仅本地修改，未部署或重启现有真实会话；
实际读取其controller_patience仍10.0，旧2秒链路仍在该旧进程中。未发目标/速度或恢复任务。
入口25度/恢复20度不一致未改；不得称本次已解决全部顿挫或实车3秒已生效。

2026-10-25 后续核对普通Navfn+TEB第一入口，约19.60秒成功接入清扫；
同样存在起步/换向响应不足：16:36:11.684～13.684两秒，最终速度中位数-0.30m/s，
指令积分0.572m，轮速累计0.0584m，ICP净位移0.0295m，FAST-LIO净位移0.0253m；
随后16:36:22.684～24.684两秒指令1.600m、轮速1.559m、ICP1.559m，速度已跟上。
源码Hybrid专用2秒低进展取消只对type=transit生效，普通entry无该取消，
本段没有此类取消日志。说明相似响应不足也在普通入口存在，Hybrid重试可放大问题；
不可据此断言底盘硬故障或调整2秒即解决。证据analysis_coverage/first_entry_motion_check.json、
06_first_entry_control.png/.svg，原导航与参数未改。

2026-10-25 后续用户追问是否速度正确/底盘未执行或进展漏算。已补充
`analysis_coverage/motion_crosscheck.json`：低进展判断源码使用map->base_link投影路径进展，
不能把离线轮速积分当作其直接判据。16:37:15事件前约2秒，最终速度积分0.555m，
轮速累计0.0826m，ICP净位移0.0524m，FAST-LIO净位移0.0637m，路径进展0.0403m。
说明此例确有少量运动而进展不足，未发现已走0.5m却被漏计；近阈值事件需精确重建TF时序。
非零/固定挡位允许不证明执行器时序可行或VCU收到，不能断言规划正确且底盘故障。

2026-10-25 16:54 用户要求结束录制并分析，随后追问末条清扫线停车原因。
录制已通过ROS节点正常关闭：30包、1780.533秒、2308154条、110话题、14.612GiB，
无.bag.active；录制服务inactive，真实导航仍active，未改控制或恢复任务。
分析在 `rosbags/localization/20261025_162452/analysis_coverage/`，含报告、5组PNG/SVG、
轨迹/控制CSV与10倍速二维GIF；原包和原地图保留。正式任务16:36:09开始，
16:41:19首次因清扫走廊恢复失败进入PAUSED，系统覆盖69.03/86.98m²=79.36%，未完成。
末线交接时横向约0.346m/朝向21.82°，入口允许25°，TEB随后反方向候选被归零，
约10秒后move_base ABORTED；恢复要求20.05°，实际仍21.65°，因此自动暂停。
首次暂停时定位/底盘/避障均ready，后续急停不能当作首次停车原因。
转场方向权重500已实包确认；15次Hybrid方向不符、另4次清扫模式1000方向不符；
Hybrid约171秒中零指令48秒（含正常换挡/等待），33次低进展重规划、11次缓存接回失败。
其中28次低进展前2秒已有>=80%时间非零最终指令，但轮速积分不足0.1m，
不能全部归因TEB归零；ROS最终输出不证明VCU收到执行，底层响应不足原因仍待定位。
仅离线分析脚本新增，未修交接/恢复或底盘逻辑，不把本次修复权重宣称顿挫已解决。

2026-10-25 16:33 用户要求录制覆盖清扫实验、供回放及报告动图使用。沿用
`rosbags/localization/20261025_162452/` 连续全话题录制，未重启或切断录制；
核验120话题已订阅，已关闭分包实读95话题580717条消息，点云/TF/地图/定位/
覆盖路径/代价地图/轮速/转角均有实包数据，TEB等任务话题已订阅待实际任务发布。
原8月29日PCD/二维地图、参数、Qt设置及显示配置已另存该目录 `coverage_experiment/`，
含实验时间标记、哈希、回放资料说明与实包读检。此时操作者已完成定位，
LOCALIZED、覆盖READY、底盘与MID360避障ready=true；取代下条冷启动等待初值/急停状态。
仍在持续录制，尚未制作本轮动图；未代替操作者启动清扫任务或发送运动指令。

2026-10-25 16:24 用户表示中断并要求重新开始实验、记录状态。检查旧服务已停止后，
通过真实live-start启动新会话 `session-20261025_162443-2`，Qt已打开；两端时钟一致。
全话题录制服务 `autolabor-conbine-localization-record.service` 已启动，数据位于
`rosbags/localization/20261025_162452/`，包含点云/IMU/TF/定位/规划/控制/底盘与未来新话题。
15秒只读检查确认MID360/FAST-LIO/轮速链路正常、运动使能true、MID360避障ready。
检查时WAITING_INITIAL_POSE，底盘报告手柄/遥控急停及机器人急停，chassis_ready=false；
需操作者设置真实初值并处理现场急停，未替用户发送初值、目标、速度或解除急停。
保持原8月29日地图、转场方向权重500及前视1.0m。证据
`validation/experiment_restart_20261025/`；本条取代下条旧会话及未录包状态。

2026-10-25 用户随后要求启动系统开始实验。真实入口live-start已启动会话
`session-20261025_150837-2`，本机服务active、Qt已打开，使用本工作区修复包与原8月29日图。
板端重启后时钟回退，已在启动ROS前同步本机，测得偏差约-0.7ms；未修改时钟准入规则。
15秒只读检查通过：FAST-LIO/scan/轮速通信正常、MID360唯一避障、底盘和避障ready=true、
原motion_enabled=true。检查结束时仍WAITING_INITIAL_POSE，需操作者在Qt设置真实初值；
未替用户发初值/目标/速度。转场方向权重配置500；move_base尚在等待map->base_link，
不能把此时普通导航权重100或未初始化插件误判为转场权重失效。
证据 `validation/experiment_start_20261025/`；本次没有额外启动全话题录包。
此条取代下条“未启动导航”的运行状态。

2026-10-25 后续用户要求部署到J6M并默认转场TEB方向权重500。已部署至私有目录
`/map/conbine_navigation/session-20261025_150231-783689/`；修复库、覆盖脚本、生成配置和
插件描述逐项SHA一致，板端隔离加载及23项原生测试通过。源码回退值、动态参数默认值、
板端coverage.yaml和Qt保存值均为500；已有其它调参（包括前视1.0m）逐字节保留。
本机会话记录已指向部署目录；未启动实车导航、未发送目标/速度、未切换正式current。
此条取代下条“未上传”的部署状态，不能将静态/隔离测试说成实车顿挫已解决。
证据 `validation/teb_deploy_20261025/`，记录 `docs/TEB_DEPLOY_20261025.txt`。

2026-10-25 用户明确要求先修复两处 TEB 问题。已在本工作区修复：Hybrid 前进/倒车
均使用 Qt 保存的转场方向权重，不再在前进段回退为普通导航权重；单个全局路径采样点
从原始参考路径获取车体朝向/切线，继续建立横向和朝向代价，倒车不重复加 pi。
覆盖状态机163项、原生TEB23项通过；原生快照252次求解仍有错误方向解，不能声称顿挫
全部解决。真实导航打包已包含新版 TEB 库及插件描述，后续 live-start 自动携带；
仅完成本机构建和隔离打包验证，未上传、启动或重启实车导航，正式板端 current 未切换。
前视、重规划、运动权限、停车和底盘逻辑未变。详见 docs/TEB_TRACKING_FIX_20261025.txt，
验证证据 validation/teb_tracking_fix_20261025/。旧诊断中的“这两处尚未修复”现为历史；
旧板端会话若未换包重启仍是旧实现，不可将源码修复冒充实车运行验收。

2026-10-24 20:14 用户要求定位精度测试并录制全部定位相关数据。当前独立录制服务
`autolabor-conbine-localization-record.service`，入口 `scripts/record_localization_test.sh {start|stop|status}`，
数据目录 `rosbags/localization/20261024_201446/`，当前目录链接 `runtime/localization_recording/current`。
录制专用真实 master 的全部话题，LZ4、60秒/2GiB分包；首包实读101话题、81071条消息，
含原始点云/IMU、三维点云、ICP定位/先验图/子图、TF、地图和底盘。原PCD/二维图与参数已另存。
用户已要求结束录包，录制服务已停止，12个包索引均可读取，无 .bag.active 残留；
末包索引已恢复、原件保留于 recovery/，未写入的末尾数据无法补回。
统计见数据目录 recording_summary.json，未停止导航或改变车辆控制。
本次定位已由操作者初始化并 LOCALIZED；下方19:02等待初值是冷启动时的历史状态。
用户后续要求只保留前5分钟并分析位姿；当前工作目录仅含 `localization_first_300s.bag`，
按记录时间精确保留[0,300)秒、420798条消息，原始消息/时间戳/发布者连接逐条校验一致。
完整11分钟原件移至 `/home/slam/robot_j6m_ws_conbine/rosbags/localization_backups/20261024_201446_full_20261024_205139`。
曲线、CSV和分析在工作数据目录的 `analysis/`；脚本 `scripts/analyze_localization_pose.py`，用系统Python `-s` 运行。
不将内部轨迹差或ICP残差冒充独立真值精度；本轮仅离线处理，未改变导航/控制。

- 用户已明确要求删除本次 AI 额外加入的运动限制，使无人车可以运动。真实导航入口
  `bash scripts/conbine.sh live-start` 使用正常运动链路，向原看门狗传入 `motion_enabled=true`；
  删除监视器“收到非零 /cmd_vel 就结束会话”和重复的禁止运动参数。
  后续正常启停保留此行为，不重新关闭、不索取重复授权、不要求额外授权文件。
- 原有急停、MID360 避障、定位、通信超时及速度配置保持兼容；不得借开发、调试、
  合并、改入口或“提高安全性”自行叠加运动门、心跳许可、强制依赖、自动归零等干预。
  用户明确要求调整已有机制时，按其具体要求实施，不用历史约束拒绝或拖延。
- 用户要求完整导航时交付可接收目标并正常控制底盘的链路，不擅自替换为静止观察、
  仿真或只能显示地图的模式。原 `scripts/conbine.sh start` 是明确保留的离线预览，
  不可将它的隔离和零速规则套用到 `live-start` / `mapping-start`。
- 当前只使用一台 MID360 建图、避障和定位，不等待前后 LD19；带图启动继续加载
  `map_20260829_221335_gimp_cleaned` 的原 PCD 与配套二维地图。
- 不将相机/BPU/Qt/日志/诊断或新模块是否运行变成普通导航的新准入条件。
  真实导航运动可用不表示三路视觉控制或标定已通过；不伪造视觉 readiness、深度或验收结果。
- 本次已重启生效：会话 `session-20261024_190236-2`，实际看门狗 `motion_enabled=true`、
  `active=true`，底盘/避障已就绪；冷启动正等待操作者实际初值。隔离非零转发/监视器存活及
  原超时归零验证通过；真实15秒只读检查通过。证据 `validation/motion_enable_20261024/`。
- 本轮授权包含必要的源码修改、私有会话更新和重启；不要求用户反复批准。
  使能导航不等于要求 AI 自行选择目标、发送非零速度、解除硬件急停或启动清扫机构。
- 源工作树保持不改，正式板端 current 不切换，不刷机、不推送；保留用户地图、调参和改动。
  验证只针对实际修改，结果如实报告，不把开发检查增加为车辆运行的许可条件。

以下是合并来源和历次会话的历史记录，用于溯源；其中时态、进程身份、授权边界及
旧的待验收事项不能覆盖以上当前规则或用户后续明确要求。

# 合并分支工作区说明（2026-10-23）

- 当前目录 `/home/slam/robot_j6m_ws_conbine`，分支 `robot_j6m_ws_conbine`。
- 独立 Git 仓库，数据库在本目录 `.git`，不是依赖父目录的 worktree。
- 用户明确要求将当前三路视觉与导航调参两条开发线主要成果合并保存到新分支，并打开 Qt。
  用户称视觉分支 vision_bpu_dev；本机实际名称 vision-bpu-surround，按当前三路版本处理。
- 来源一 `/home/slam/j6m-dev-b-surround` / vision-bpu-surround；来源二
  `/home/slam/robot_j6m_ws_navigation_tuning_20261023` / feature/qt-navigation-tuning-20261023。
  两源 HEAD 均为 5d1028e，但成果包含未提交和未跟踪源码。已在新仓库分别保存来源快照，
  清单与恢复 tar 位于 runtime/conbine_merge_20261023/，不得只以旧 HEAD 代表源码。
- 允许在新目录做合并、修复、构建、隔离验证和保存本地提交；不推送、不改源工作树内容。
- 集成内容：三路 GDC + 原 BPU 双模型 / 原 Qt 视频顶部端口切换；导航调参页、三组参数
  持久化、Qt 与后端最小面积外接矩形；同时保留共同继承的视觉/AI/导航修复。
- 原合并预览入口 `scripts/conbine.sh start` 的 Qt 导航后端必须在只有 lo 的网络命名空间，使用合成地图/TF/零速 odom。
  真实三路视频通过仅允许 GET /state 和 /frame/0/1/2 的独立本地桥读取已运行环视服务；
  不打通车辆 ROS、不发布真实目标/速度，不把模拟调参持久值当作已部署板端。
- 旧 optimized.sh、surround/operator_qt.sh 的来源目录保护保留，不能直接绕过运行。
  本目录新入口 scripts/conbine.sh；独立服务、日志、ROS/Qt 配置保存在本目录 runtime。
- 保留模型身份/帧龄/源会话与端口检查、BPU 独占锁，真实标定模板仍为空；
  production_ready=false、motion_eligible=false 不变。尚未授权整栈部署、刷机、车辆动作。
- Release、339 项独立覆盖/Qt 测试、17 项视频协议/转发测试和 7 项后端持久化检查通过。
  当前运行范围与验证证据见 docs/CONBINE_INTEGRATION_20261023.md。
- 2026-10-24 用户授权将 J6M MID360 接收地址永久保存：eth1（33100000.ethernet）
  为 192.168.1.100/24，无默认网关，已保存到厂商持久配置并当前生效；不能再按历史
  测试的临时地址撤回。仅验证原始点云/IMU UDP 接收，未启动 FAST-LIO/导航/底盘，
  未重启验收；详见 docs/MID360_PERSISTENT_ADDRESS_20261024.txt。Qt 隔离要求继续保留。
- 2026-10-24 后续用户明确要求启动整个导航。新增独立 `scripts/conbine.sh live-start`
  / `live-stop` / `live-status`：J6M 直接接收 MID360 并运行 FAST-LIO、原地图 ICP、
  move_base、覆盖/Hybrid/TEB 后端；本机运行当前 CAN 驱动、固定 motion_enabled=false
  的看门狗和合并版 Qt。使用专用 master 11583 与 /map/conbine_navigation/ 私有会话，
  新后端文件仅放私有会话，不切换正式 current，不套用离线调参持久值，不放宽运动/视觉门。
  当前等待真实初始位姿；底盘报告手柄/机器人急停，LD19 缺失，不能行驶。相机/BPU未启动。
  未发初值/目标、解除急停或授权运动；原预览入口隔离继续保留。见 docs/CONBINE_LIVE_NAVIGATION_20261024.txt。
- 2026-10-24 再后续：用户明确永久拆除前后 LD19，建图/避障/定位仅使用一台 MID360。
  新 `/mid360/scan -> mid360_scan_guard -> /scan` 和 `/avoidance/mid360_active` 为唯一避障链；
  覆盖任务不再订阅或要求 LD19，仍要求 MID360 扫描/源状态新鲜，保留全部底盘/定位/运动门。
  新建图使用 MID360 360° 扫描，旧双雷达模块仅保留作历史资产，不在当前入口启动。
  用户要加载之前建好的 PCD 及配套地图文件：默认固定为 map_20260829_221335_gimp_cleaned，
  配置及原文件 SHA256 在 config/conbine_live.json；不得改用 9月14日地图、mutable current/latest
  或新生成的地图代替。原件只读，旧地图来源元数据不改写。
  真实会话已按该配置重启，MID360 避障准入 true；仍等待真实初值、底盘急停且运动门 false。
  当前说明取代上条“LD19缺失导致准入不满足”的首次启动状态。见 docs/MID360_ONLY_ARCHITECTURE_20261024.txt。
- 2026-10-24 18:29 操作者已在 Qt 设置真实初值，ICP 已 LOCALIZED。随后定位完成暴露独立
  会话遗漏 costmap_plugins.xml/配套库，move_base 加载 UnknownSpaceGuardLayer 失败退出；
  已补齐资源，在同一受管 PID 命名空间仅恢复 move_base，保留操作者定位、雷达和 Qt。
  全局1311x670、局部200x200代价地图及10Hz车体轮廓、map->base_link已实收；Hybrid/TEB
  参数协议和同步恢复。后续启动自动打包所有顶层插件XML与库并预检，move_base设为关键节点。
  当前仍单MID360、原8月29日PCD/二维图、运动门false及底盘急停，不重发初值或恢复任务。

下列两源记录均为历史，目录、服务和已完成测试不自动代表本合并分支的新验收或授权。


## 视觉来源的历史记录

# 环视试验分支工作区说明（2026-10-20）

本工作区由用户明确要求，从现有 vision-bpu 创建，供 J6M 适配相机四路环视方案试验。

- 当前目录：`/home/slam/j6m-dev-b-surround`。
- 当前分支：`vision-bpu-surround`；父分支：`vision-bpu`。
- 父分支目录：`/home/slam/j6m-dev-b`，继续保留 ZED + J6M BPU 原方案。
- 原项目基线：`/home/slam/robot_j6m_ws_navigation_20260907`，分支 `0914`。
- 这是 Git worktree；共享 Git 数据库在 `/home/slam/j6m-dev-b/.git`。不要直接移动或删除父目录。
- 已继承父工作树的未提交源码、未跟踪源码、原方案文档及模型/转换环境；它们仍未提交，不能把 HEAD 当作完整成果。
- 分支创建交接：`docs/team/handoffs/B/20261020_surround_branch_setup.txt`。
- 方案输入：根目录 `方案.txt`、`bev/方案.txt` 及父目录新上传的相机资料。
- 2026-10-20 后续用户已授权整理相机镜像并搭建环视整体框架；本分支已新增
  `distribution/j6m_bpu_navigation/surround/` 和 `src/application/autolabor_surround_vision/`。
  使用说明以新模块 README 和 `docs/team/handoffs/B/20261020_surround_framework.txt` 为准。
- 已核验的镜像包、驱动资料与解压 SHA 清单在 `runtime/surround_vendor_20261020/`。
  此为用户上传包的独立副本，没有执行烧录脚本。
- 2026-10-20 后续用户要求先配好 BEV 软件环境，暂不处理相机硬件或标定。
  已新增独立 `bev.sh` 入口、私有 `runtime/surround_env/`、ARM64 双版本离线依赖包，
  四路图像可独立计算 BEV，不依赖检测/BPU/ROS。最新交接为
  `docs/team/handoffs/B/20261020_bev_environment.txt`；不要将合成演示当实机验收。
- `bev/待同步压缩包.txt` 记录源 ZIP 仍在写入的情况，未将不完整压缩包当作可用输入。
- 父 ZED 会话的 state 目录已在此副本移至 `runtime/inherited_session_state/`，仅作历史证据，不代表本分支有运行服务。
- 2026-10-21 用户要求鱼眼去畸变全部改为 GDC。实时检测/预览/BEV 相机入口现要求
  PYM NV12 layer0 + 已校验的四路透视 LUT；不允许实时 CPU 去畸变回退。
  CPU 参考仅保留显式离线调用，BEV 地面投影仍用 CPU。仅本地修改/隔离验证，
  未部署或启停设备；最新记录 `docs/team/handoffs/B/20261021_surround_gdc.txt`。
- 2026-10-23 用户已连接相机并明确要求打开四路画面；本次授权相机预览及其私有采集程序，
  不扩展到刷机、导航/控制或旧会话启停。实际发现 RX1/MAX96712 的端口 0、1、2 可出图，
  端口 3 仍链路未锁定；不是四路全部验收。板端仍为 20260311 镜像，系统相机库未替换。
  独立原始鱼眼诊断窗口已建立，私有运行文件在 `runtime/surround_raw_preview_20261023/`；
  仅采样缩小和颜色转换，没有 CPU 去畸变。实测 CIM 输出 NV12，私有诊断库补充此读取方式。
  原 GDC/BEV 配置与空标定模板未改；其 RX4 候选不能直接当作当前 RX1 接线配置使用。
  本次记录：`docs/team/handoffs/B/20261023_surround_camera_preview.txt`。
- 2026-10-23 后续用户要求用现有三路经 GDC 显示透视画面；已正常关闭上文原始预览，
  从端口 0/1/2 相机内部 Flash 读出各自镜头参数，按 KB4 鱼眼模型解释生成私有透视 LUT。
  当前三路 RX1 -> PYM1 NV12 layer0 -> GDC0 -> AGX 独立 Qt 窗口已实板出图，960x540、
  中心约 120°，预览约 5 fps；真实 GDC 标记和源序号连续性已核验，无实时 CPU 去畸变。
  参数来源真实，但 SDK 未明确报告畸变模型类型，光学精度尚未独立验证；accuracy_verified=false。
  本次是数值端口调试预览，未替换正式四路配置或填充安装外参，未生成 BEV。
  私有入口 `runtime/surround_gdc_preview_20261023/open_preview.sh`；与原始预览互斥。
  当前状态与复现记录：`docs/team/handoffs/B/20261023_surround_gdc_preview.txt`。
- 2026-10-23 后续用户要求三路接入原 BPU 识别，并在原 Qt 视频顶部加入端口切换。
  用户进一步明确：直接在该分支原有 Qt 内替换 ZED 画面，其余 Qt 部分不变。实际修改
  原 `autolabor_operator_gui/MainWindow`，保留原页面/分栏/RViz，只在视频上方加三个按钮，
  视频、检测列表及原相机/模型状态显示对应端口数据；没有另做替代 Qt 界面。
  三路公平轮询复用原一对 HBM 和独占 BPU 锁，已实板识别/显示，每路约 5 fps；
  Release、15 项新测试及 52 项原 Qt 契约通过，三个实际按钮切换已逐项核验。
  当前板端候选 `/map/j6m-dev-b/vision-bpu-surround/operator_20261023_2/`；_1 为缺少
  接口校验依赖的首次失败版本，日志保留，已补完整依赖预检。
  本轮按明确替换 ZED 识别视频输入的范围执行必要临时 BPU 资源交接：暂停旧接收和
  自动拉起服务，旧 ZED sender/时钟继续运行；关闭本次 Qt 后恢复旧识别，已验证恢复。
  此前待确认/未运行记录为历史；当前 `take_over_existing_bpu=true` 仅限上述交接，
  不扩展到导航、刷机或运动。正式四路/外参/曝光时钟校验和 readiness 标记仍保留待验。
  入口 `distribution/j6m_bpu_navigation/surround/operator_qt.sh`；当前交接为
  `docs/team/handoffs/B/20261023_surround_operator_qt.txt`。

源码开发仅在本目录；2026-10-23 增加上文相机预览、原 Qt 识别接入及必要输入切换操作，不修改父工作树、稳定工作区或其他成员源码。
旧文档中的路径、启动命令、部署状态和运动许可是历史记录，不构成本分支的新执行授权。
复制的工具、环境和配置可能含父目录绝对路径；首次构建/运行前须适配本分支路径、独立日志与服务身份，不能直接运行旧启停/部署脚本或删除路径保护。
相机适配、模型、时间同步、标定与消息接口应按已评审方案分阶段验证；除上文相机识别/Qt 联调及其必要输入交接外，未授权刷机、整栈部署、其他设备启停、录包或车辆动作。
相机已连接做桌面预览，安装方位与标定尚未确认；真实标定模板保留空值。合成标定仅在演示/测试目录，不能复制到硬件配置。
新框架保持 production_ready=false、motion_eligible=false；平面估计不是实测深度，
不得将其填为旧视觉伺服的 depth_valid=true。新消息仅发布 /surround 观察接口。
首次连接硬件前核验新镜像与 SDK/BPU ABI、端口方向、YUV 布局、曝光时钟和源时刻定位；
原生采集库在本机构建成功不等于四路相机或 GDC 实板验收。
保留所有现有修改和模型资产；未经明确要求不清理、重置、提交、推送或合并。
共同协作规则继续使用 `/home/slam/Desktop/地平线挑战杯/J6M_五人协作_Codex开发与合并约束_20261019_v3.txt`。
下面保留继承的历史 AGENTS.md 原文；与本分支目录/状态冲突时，以本说明和用户后续明确指令为准。

---

## 导航调参来源的历史记录

# 2026-10-23 后续：永久调参 / Qt预览最新

用户要求关闭当前Qt，打开本分支调参Qt，并要求每次修改后重启保留。
已由原 `j6m-dev-b-surround/distribution/j6m_bpu_navigation/surround/operator_qt.sh stop`
正常关闭环视Qt会话（原unit已inactive/MainPID0）；原BPU恢复由其原入口完成，未改该分支源码。
本分支新增 `scripts/navigation_tuning_preview.sh {start|stop|status|test}`，当前预览服务
`autolabor-navigation-tuning-preview.service`，仅lo的独立网络/PID命名空间，私有master11543；
真实move_base/TEB/coverage_manager与本分支Qt，合成地图/TF/零速odom，不连接实车/相机/CAN。
界面标题明确离线；导航调参页内有覆盖/转场TEB/Hybrid三个子页签，高级组自动读实际值。
基础参数编辑不再依赖地图渲染/区域库，但仍要求后端状态新鲜、无活动任务/预览；
规划/运动的地图、定位、授权门未放宽。
Hybrid/转场高级参数永久保存到 `$ROS_HOME/autolabor_navigation/{hybrid,transit}_tuning.json`，
启动时已存值覆盖launch/YAML默认；临时文件fsync+原子rename成功后才更新运行态和应答。
保存失败拒绝并回显原值，损坏/越界历史配置拒绝启动；Qt要求后端persistence_protocol=1。
基础组沿用coverage.yaml和Qt设置。当前用户预览配置为runtime/navigation_tuning_preview/，
首次初始化后保留；不是板端部署配置，不自动同步J6M。
验证：Release、333项独立覆盖/Qt用例（Catkin400含重复）通过，真实后端7项保存/失败/重启
过程检查通过。旧失败证据和最终日志均在validation/tuning_persistence_20261023/。
未部署/启停实车导航/发真实目标速度/改运动授权，未查询J6M current，未提交推送。
下面“高级参数仅会话生效”是上一阶段历史，已由本条替代。生产optimized.sh目录保护仍保留。

# 2026-10-23 本工作树最新

本目录现为 `/home/slam/robot_j6m_ws_navigation_tuning_20261023`，独立分支
`feature/qt-navigation-tuning-20261023`。原 `/home/slam/robot_j6m_ws_navigation_20260907`
仍为 `0914`，未改动；新 worktree 带入原未提交源码，未提交/推送。
新增“导航调参”页，基础覆盖参数迁入并保留事务持久化；转场 TEB 16项和 Hybrid 11项
经 dynamic_reconfigure 回读确认，无需重启。覆盖/转场只在无预览/任务时修改，Hybrid
在完整搜索之间切换；高级参数仅本次会话生效。Qt确认、后端单区/批次统一使用点集的
最小面积外接长方形，拒绝退化和面积<0.5m²，原安全/授权门保留。
Release、覆盖222项、Qt105项及真实插件隔离14项全部通过，0失败；327为独立叶子用例，
Catkin390含嵌套重复。测试仅lo/合成数据，不是实车验收。初始环境/夹具/页签断言失败
保留；详见 `docs/QT_NAVIGATION_TUNING_20261023.md` 与 `validation/navigation_tuning_20261023/`。
本目录可用 `scripts/validate_navigation_tuning.sh {build|test}` 隔离验证；原devel仅作只读
依赖，未复制构建缓存、私有配置、地图/模型、授权标记。生产启停/部署路径尚未迁移，
`optimized.sh`旧目录保护保留，禁止绕过保护启动或连接旧会话。
未部署、启停/接管实车、发初值/目标/速度或改授权；未重新查询J6M current，以下版本和
运行状态全部为继承历史，不能作为当前实测状态。

# 导航优化专用候选版约束（2026-09-07）

2026-09-14 11:47 本轮覆盖实验监测最新：用户要求开始实验并由助手持续监测。只读确认
导航服务为11:28新会话、active/MainPID1246402；操作员已为该会话设置真实初值，开始前
LOCALIZED，覆盖/视觉/AI空闲且全部速度与双轮反馈为零。11:35挂载被动记录器后，操作员
先生成并取消5份覆盖预览，均未执行；最终计划c53e5a10bd8b4bba8acab951ecfadd1e于
11:43:06进入PREPARING，11:47:42完成10/10段，实测275.604秒。捕获7次短暂
WAITING_OBSTACLE，分布于2/3/5/9段；第5段覆盖到一次整轮重试耗尽后保留依赖清扫线并
继续自动重规划，最终无PAUSED。26次Hybrid action结果均以SUCCEEDED返回，其中23个结果
直接取得入口，3个报告目标footprint处于占据/未知区后由后续重试恢复；另有9次2秒低进展
取消。11:46:57记录1条coverage_manager未跟踪GoalHandle的晚到回调ERROR，但未中断或
改变最终完成状态；任务开始时optional_cloud_enhancer有1条LD19 stale瞬态告警，记录窗口
内/scan与三雷达采样无超过1秒断流。定位138个变化样本均LOCALIZED，最低overlap0.6497、
最高RMSE0.1936。控制线性/角速度峰值1.60m/s、0.444rad/s，左右轮峰值1.831/1.893m/s；
结束后新记录窗口内导航/FOD/安全/最终指令各20/20/20/49条及双轮各50条全部为零。
J6M整板CPU平均28.55%、峰53.42%，move_base平均8.98%/峰151.04%（约1.51核），coverage
manager平均15.40%/峰103.36%。本轮视觉始终DISABLED/GPS_ACTIVE、AI IDLE，不构成视觉
3%～97%或消失后0.50m实车验收。原始证据完整保留于
validation/coverage_live_20260912/20260914_113507/（311MB）；发现自定义enforced_path
仍被高频完整落盘后，仅修正被动记录器按路径身份/点列变化去重并通过py_compile，未改业务
节点。11:50无缝续录于validation/coverage_live_20260912/20260914_115042/，tmux socket
runtime/run/coverage_monitor_20260914.tmux.sock；当前服务/Qt保持运行、覆盖COMPLETED、
localized=true、视觉DISABLED、AI/待清扫空闲，记录器继续等待后续实验。未删除原证据，
未启停导航、部署、发初值/目标/速度、改授权、提交或推送。

2026-09-14 09:53 参数重部署/完整启动最新：用户明确要求重启、部署后启动实验。部署前
沿用map_20260914_064202（fused），视觉DISABLED/GPS_ACTIVE、无活动覆盖，安全速度为零。
统一stop退出0；同历史停机问题，仅核对并SIGKILL服务cgroup唯一残留SSH881583，原入口
继续按PID停止J6M并退出0，两端停净。统一deploy退出0、43秒，J6M current由091120切至
20260914_095005。新增3%～97%、消失10帧后0.50m参数、节点及两launch安装文件与本地
逐字节一致；板端静态、库加载/Python导入及实际参数核验通过，私有配置/运动授权不变。
随后统一start显式加载原地图退出0，完整runtime健康通过，Qt PID995913、服务active/
MainPID987924；相机、检测、BPU、MID360、CAN、move_base、覆盖、AI和地图就绪。运行参数
实测0.03/0.97/0.5/10，视觉DISABLED/GPS_ACTIVE、覆盖IDLE/active=false，3条安全速度
均零。定位WAITING_INITIAL_POSE/localized=false，操作员须设置本次真实初值后实验；未替
操作员发初值/目标/速度。/map剩余908MB、97%，未删除旧发布物。仍0914未额外提交/推送，
证据validation/redeploy_03_97_0914/。下方“本地未再次部署”和091120均为历史。

2026-09-14 后续参数最新（本地未再次部署）：用户要求初始锁定3%～97%、消失后前进0.5m。
已同步YAML、节点默认/合法范围、两处launch默认及测试/README；仍连续10个正常检测帧
消失，从第10帧当前odom起算0.50m，原0.55m硬上限和安全/停车回执门保留。
98项视觉/完成单元及11项仅lo的真实节点ROS测试通过，launch展开为0.03/0.97/0.50/10帧。
09:35旧采样81帧q=0.953在新范围门离线回放81/81通过，不等于实车锁定验收。
本轮未部署/启停/发真实控制/改授权；最近板端091120仍是5%～90%及0.30m。
仍0914未额外提交/推送，证据validation/visual_range_03_97_0914/，报告
docs/AI_VISUAL_NAVIGATION_0914.md末节。下方09:14部署不包含本次新参数。

2026-09-14 09:14 部署最新：用户明确“现在部署”。部署前实测视觉DISABLED/GPS_ACTIVE，
覆盖COMPLETED/12/12/active=false/paused=false，采到安全速度零，已非08:19中止状态。
统一stop退出0；仅对服务cgroup唯一残留SSH466600核对后SIGKILL，原入口继续按PID记录
结束J6M栈。两端停净后统一deploy退出0、165秒，current由20260912_165656切至
20260914_091120。11包原生Release，两个规划器修改单元均重编译，14项源码/安装文件
SHA256逐字节一致；新增SetOrdinaryGoalPolicy两端MD5为81b3245c2d180492c0e35d90e5dd93a6。
板端两个规划器库即时符号加载、安装Python导入、0.05～0.90参数及两端静态健康通过。
本机AI加载本目录当前源码，私有配置/主运动标记哈希不变。09:14:33两服务inactive/PID0，
板端run空、11311/11681无监听，未启动Qt/导航、发初值/目标/速度或恢复任务，非新实车验收。
/map剩余929MB（97%），未删除旧发布物或日志。仍0914未额外提交/推送，证据
validation/deploy_0914/，报告docs/AI_VISUAL_NAVIGATION_0914.md末节。下方未部署属历史。

2026-09-14 近处锁定/AI朝向最新（本地未部署）：按用户要求先新建0914并提交修改前
完整源码043e28d，原0912引用未移动，未推送。现场08:07视觉停留ACQUIRE至75秒超时，
08:19当前检测82帧均因纵向锚点q=0.953超原0.20～0.80而拒绝；没有故障全程检测证据。
现初始捕获范围改0.05～0.90（闭区间，0.953仍不接受），原其他筛选/安全门保留。
AI按本次新COMPLETE回执确认清扫，另等真实停车及控制权归还再执行下一步。原move_base
不能直接省略四元数表达yaw不限；现MCP角度可省略，默认返回冻结点也只约束x/y，明确
角度保留。配套新增按目标登记服务、导航桥登记后复查取消、普通Navfn计划策略序号及
TEB任意终点yaw到达判定，保留XY/新鲜物理停车门，固定角/Qt/覆盖不继承策略。
Release、AI229项、视觉98项、桥28项、原覆盖177项、AI模拟31组、自由朝向真实插件
隔离10项、原固定挡位5项、视觉真实节点隔离11项及静态通过。ROS只有lo/合成传感器，
不是实车/云端/ASR验收；初期失败与修复证据保留于validation/changes_0914/。
源码修改未额外提交/推送/部署，未启停或接管实车、发真实目标/速度、改授权/私有配置。
08:19导航服务运行，J6M current仍20260912_165656；下方9月12日停机状态为历史。
旧板端无新协议时AI拒绝无朝向目标，需双机配套部署，不能只重开新版AI。
详见docs/AI_VISUAL_NAVIGATION_0914.md与docs/VISUAL_ABORT_ANALYSIS_20260914.md。

2026-09-12 16:58 视觉同步版部署最新：用户随后明确“杀死所有程序，然后部署到J6M”。
通过vision_0908原统一stop结束当前视觉Qt/相机/AI/底盘及板端旧栈；仅对该服务cgroup
唯一残留SSH116777显式SIGKILL，随后原入口按PID记录清理J6M，stop退出0。两名被动
记录器通过其私有tmux发送INT正常退出，日志保留；没有宽泛杀进程或删除源码/Release。
确认两服务inactive/MainPID0、板端两run目录空、11311/11681无监听后，从本目录0912
统一deploy，44秒退出0；导航current由20260912_134337切到20260912_165656，视觉
current仍20260912_163710未变。板端静态健康通过，视觉控制/状态机/回执/配置/launch、
原覆盖连续性源码配置及私有配置共10项两端SHA256一致。本机Release及隔离ROS11/11
已在部署前通过；没有启动Qt/导航/恢复任务，不属于新导航版实车验收。主运动/FOD持久
授权和私有配置未改，两个服务仍inactive/MainPID0，板端无ROS/BPU监听。/map剩余1.5G、
95%，未删除旧发布物。未提交或推送，证据validation/visual_sync_0912_r70Yhl/，报告
docs/VISUAL_SERVO_SYNC_0912.md末节。下方“未部署/保持视觉运行”为同步阶段历史。


2026-09-12 视觉伺服同步最新（本地，未部署/启停）：按用户要求，从同级vision_0908的
robot_j6m_ws_vision_0912当前工作树选择性同步到本目录0912，共同检查点5cb44aa，未切换
分支、提交或推送。初始最大距离/模式接管≤8m；去掉关联框面积及深度平面/纸类拒绝；
锁定后连续10个正常检测帧消失，再从第10帧当前odom起前进0.30m即提交COMPLETE。
取消底部中央、最短接近、5/20cm预停车、回中等待、尾段4°/8cm及最终5mm漂移门；
真实停车另由新odom更新回执，AI等待同会话/新序号/COMPLETE/stopped/控制权归还。
原硬件/时效/控制租约/里程异常保护保留。旧显式空completion_policy兼容坐标覆盖，
当前待清扫visual_servo使用新规则。导航覆盖连续性修复、AI详细原因/本地失败摘要保留，
只局部合并AI延迟回执等待；未同步视觉部署路径迁移或待清扫独立路径头修复。
280项单元/契约、162项原覆盖状态机、31项AI模拟及Release/静态通过；参数展开确认
10帧/0.30m/8m。首次隔离ROS9/11，两项control heartbeat lease expired，原始失败保留；
编译结束后同源码参数正常优先级重跑11/11通过，见docs/VISUAL_SERVO_SYNC_0912.md。
源码24文件与来源逐字节一致，
原覆盖/AI后端/部署隔离脚本/私有配置/运动授权哈希不变。来源视觉版操作员实验曾于
16:41:50和16:50:29返回COMPLETE，尾段0.3081/0.3044m，不等于本导航版部署验收。
早先检测源帧龄0.508/0.506s和初始q=1.0拒绝仍未修，本次仅同步。
只读J6M导航current=20260912_134337、视觉current=20260912_163710；本机vision服务
active/MainPID113399、navigation inactive。本轮未启停/部署/发目标速度或改授权，
不接管当前实验。证据validation/visual_sync_0912_r70Yhl/，详见上述同步报告。


2026-09-12 覆盖连续性修复部署最新：用户明确要求部署。部署前本机vision_0908服务已
inactive，但J6M残留13:18从/map/robot_j6m_vision_0908启动的旧栈（实际库release
20260912_131623）；通过其原统一stop入口退出0，随后11311无监听且受管进程清空。由本目录
0912统一deploy退出0、44秒，J6M原生Release `20260912_134337`安装并切换current。安装的
coverage_manager.py与coverage.yaml SHA256为37e848b3...4829、504bda6d...fd7b，与本地
逐字节一致；0.30m map/odom残差、0.50m/s速度余量、0.15m距离余量、5秒制动记录四项参数
均在安装树。板端静态健康通过。当前导航/Qt/master均未启动，无活动任务可恢复；未发初值、
目标、覆盖请求或速度，原主运动/FOD授权配置未改。/map剩余1.7G、使用率94%，后续Release
需关注空间。源码仍在0912工作树，未额外提交/推送；实车五类回归尚待启动后验收。报告
docs/COVERAGE_POSE_CONTINUITY_RECOVERY_FIX_20260912.md，部署日志与核验位于
validation/coverage_pose_continuity_fix_20260912/。

2026-09-12 覆盖定位连续性/手动恢复修复最新（本地未部署）：现场紧凑日志确认三次
`localization jump detected`；第一次暂停后的1秒窗口导航指令已归零，但左右轮仍在制动，
峰值1.781/1.856m/s、末值1.262/1.138m/s。共记录34次`coverage resuming`和33次立即
`continuous ... history is untrusted`，旧逻辑一旦作废跟踪器，按钮只清外层暂停标志，不能
重建历史。现将大于原0.50m的map位姿步长与新鲜底盘/odom相关：检查时间戳、速度包络，
将odom位移旋转到map后要求残差不超过新增可调0.30m；真实物理运动可继续，不能解释的
重定位仍停车。第一次手动恢复等待两份不高于0.08m/s的停车证据，要求原入口历史、odom
连续性、原线走廊/朝向和不倒退进度，随后保留最大进度并只下发剩余线段；失败信息细分为
缺odom、时间戳倒退、速度包络、map/odom残差或离开走廊。暂停后最多5秒继续记录制动路径，
连续两份停车证据即一次性关闭，后续遥控移动不计入。跟踪器入口准入统一为管理器原
0.40m/25°；入口0.45m捕获段沿用0.40m，进入线后仍为原0.30m质量门，不影响合格入口进入
SWEEPING。新增配置为map/odom残差0.30m、速度余量0.50m/s、距离余量0.15m、制动记录5秒；
原完成/停车/安全门、Hybrid/TEB/定位/驱动/速度/授权未改。最终Release构建、214项coverage
独立测试（162状态机+26几何+15契约+3命令复用器+8 Hybrid C++）、全工作区648项汇总及
静态检查通过，0失败；直接catkin_make曾因未加载依赖前缀在CMake阶段失败，统一隔离环境
重跑通过。源码位于本地0912，尚未提交/推送/部署。最终只读核对显示本工作区导航service
inactive，但另有/home/slam/robot_j6m_ws_vision_0908独立服务自12:31 active且Qt进程存在；
它不包含本地0912修复，本轮未启停或改动。当前工作区直接rostopic因master配置不同未取得
可信任务/速度快照；未发初值/目标/速度。报告
docs/COVERAGE_POSE_CONTINUITY_RECOVERY_FIX_20260912.md，证据
validation/coverage_pose_continuity_fix_20260912/。实车五类场景尚待部署后验收。

2026-09-12 0912保存/视觉结果反馈最新（未部署/启停）：用户要求先保存再复制源码，随后
修改本目录。已新建0912并提交修改前完整源码5cb44aa；同级Vision工作树原未提交修改
先保存到backup/vision-0908-before-0912，提交41f32d4，然后切到新分支
robot_j6m_ws_vision_0912，源码与5cb44aa一致。两个目录共用Git，未改原旧命名分支或推送。
私有配置/地图/模型/日志/构建目录原地保留；Vision副本含导航绝对路径保护，尚不是可直接
启动的迁移版本，不能绕过路径保护使用旧构建产物。后续业务修改仅在本目录0912工作树，
Vision新分支保持修改前快照。MCP补齐visual_reason/mode_reason/service_message；视觉失败
结构化区分未启动、已启动未完成及启动不明，保留清理前原因。本地生成失败摘要，防止云端
把已运动但中止说成从未执行；退出服务应答不作为物理停车证据。原COMPLETE/完成回执、
启动与所有权门、0.50s传感器时效、候选筛选和5cm保护均未改，检测时效/近距离候选导致的
实际ABORT尚未修复。216项AI回归、49个隔离连续任务/存档云端重放、84项视觉单测、52项
Qt契约、Release构建及静态检查通过（639是已有结果汇总）；
不是本轮真实云端/ASR/实车验收。源码修复未额外提交。只读本候选J6M current仍
20260912_011633（导航专属rootfs，非历史基础rootfs）；导航服务active/MainPID=282115、
Vision inactive，不据此推断当前任务/速度/定位。未启停/发初值/目标/速度、部署、改授权，
未停止原被动记录器。详见docs/AI_VISUAL_FEEDBACK_0912.md，证据validation/ai_visual_feedback_0912/。

2026-09-12 01:39 最新启动/首轮实验监测：用户要求启动并在实验期间持续监测。通过本工作区
统一start显式加载map_20260829_221335_gimp_cleaned（fused），J6M current为新部署
20260912_011633；网络、ZED、MID360、CAN、完整ROS图、Qt地图和639项已有runtime汇总检查
通过，定位报告LOCALIZED/initial_pose=applied。操作员在记录器就绪前已开始计划
f797c6317857437cbdac3cf0a5bac383；只读记录从第4/8段中途01:31:51开始，01:34:12完成8/8，
全程捕获窗口无PAUSED。7次Hybrid请求均有有效路径、最长0.443秒；捕获8次TEB固定挡位反号
拒绝、1次2秒低进展取消、3次cusp后缀角差失效（6.1/21.0/36.7度），均恢复完成。两次
WAITING_OBSTACLE各约1秒且仅为retry 1/3，没有耗尽整轮，因此不能据此声称新增“整轮耗尽
后继续”分支已实车覆盖。记录窗口整板CPU均值27.86%/峰50.0%，move_base均值9.34%/峰
155.03%（约1.55核），清扫段实测/odom含停车均速1.078m/s、运动时1.109m/s。结束后覆盖
COMPLETED/active=false，定位保持LOCALIZED，无四类急停，最近1秒所有命令及双轮反馈全零。
首轮原始记录234M，因旧记录器逐次保存高频完整局部路径；完整保留后已只停止记录器并换成
紧凑版，不影响导航，新的持续记录目录为validation/coverage_live_20260912/20260912_013815/，
tmux socket为runtime/run/coverage_monitor_20260912_v2.tmux.sock。紧凑版仍保存覆盖自有完整
路径、动作/Hybrid结果、状态、速度、位姿和0.25秒J6M CPU，只压缩高频move_base路径及里程计
冗余字段。导航/Qt继续active等待后续实验；助手未发送初值、目标或速度，也未暂停/取消任务。

2026-09-12 01:20 全工作空间双机部署最新：用户明确要求把整个当前工作空间源码部署到
相应位置。部署前只读确认旧板端覆盖为COMPLETED/active=false，连续3条/cmd_vel_safe
全零，底盘和避障反馈陈旧；随后由本工作区统一stop完整结束PID记录的旧J6M栈，未改变
原运动授权。统一deploy退出0、44秒，J6M current已从20260911_160159切换为
20260912_011633；11个板端包原生Release构建并安装，板端静态健康通过。覆盖自动续试、
待清扫和视觉会话完成回执源码均已安装，6个关键源码/接口/launch文件与本地SHA256逐项
一致，SetFodCleaningTarget两端MD5均为0c6be3379e5f6ea397f1cbc11681d36b；安装参数保持
2m转场前视、4m入口恢复、5m清扫碰撞窗口及待清扫1--2m视觉交接。本机随后全工作空间
Release构建退出0，Qt、AI/MCP、视觉、消息和导航产物已更新到当前devel；导入及接口字段
检查通过。当前两套本机服务inactive/MainPID=0，J6M旧PID已停且11311无监听，未启动Qt/
导航、未发初值/目标/速度、未恢复任务，也未做实车验收。/map剩余2.3G、使用率91%，
后续继续部署前需关注空间。源码仍在robot_j6m_ws_vision_0911工作树且未提交/推送；
证据validation/full_workspace_deploy_20260912/release_20260912_011633/。下方“未部署”均为
对应阶段的历史状态。

2026-09-12 AI连续任务修复最新（本地，未部署/启停）：用户要求继续修复并模拟验证。
仍在robot_j6m_ws_vision_0911。规划前对新请求尝试冻结可用map位姿，不再用少量返回关键词
触发；保留补答原快照，短停止/取消跳过采集，人的位置/历史点不能由机器人快照冒充。
动作续句等待3秒、连续动作4秒、查询补答1.5秒，停止/说完了即时；不是无限合句或ASR
准确率验收。J6M视觉节点新增ai_completion_protocol=1/visual_session纯结果元数据，
实际启用分配新ID，原最终停车COMPLETE提交处生成递增回执且跨DISABLED保留。AI要求同ID/
新序号/COMPLETE/停车/视觉不活动/仲裁回导航模式才成功，ABORT/手动退出/旧回执/报错不
放行下一步；启动响应丢失保留归属门，未知或外部会话不擅停；启动中取消在回执到达后补
退出。泛指“去区域清扫”无区域依据不得默认选A。未改视觉运动/5cm保护、综合页导航、
桥、覆盖/TEB/底盘；原未提交待清扫/Qt及另一任务覆盖自动重试修改保留。
最终真实云端基础12/12、扩展8/8、最低原话5/5（合计25，一次响应，平均2.00s/最长2.70s）；
隔离47/47（17控制、10停顿、2四步对照、18份最终云端三段计划回放），AI206/视觉84/Qt52
单测契约及真实视觉节点11项合成传感器ROS通过。只有lo的网络/PID隔离，非实车、非录音/
Whisper重测。Release/静态/暂存安装及模块导入通过，静态639为已有结果汇总非新增测试数。
中间云端11/12、旧夹具/路径/ROS相对XML路径错误均保留，详见
docs/AI_CONTROL_REPAIR_20260912.md与validation/ai_control_repair_20260912/；README全部15
工具及AI逻辑已更新。私有配置/主运动标记/真实区域哈希不变，无新增测试区域。本轮未
部署、启停Qt/实车、发真实初值/目标/速度、改授权、提交或推送，未重新查询板端状态。
最近历史J6M版本仍20260911_160159且旧master曾运行，不可宣称两端停净。此次需要配套
部署J6M视觉元数据，旧板端无协议时AI拒绝启用视觉，不能只重开Qt；后续须用户确认后
统一停净/部署/启动和新真实初值。下方“仅模拟未修复/无需J6M部署”属历史。

2026-09-12 AI模拟与README最新（未改业务/未启动）：用户要求模拟多组实验，随后明确
最低原话“清扫A区后回到当前点进行视觉清扫”，最后要求更新全部MCP/AI逻辑到README。
最低用例真实云端5/5、对应隔离执行5/5：规划前只读记录一次map坐标/朝向，A区匹配真实
名称A，覆盖完成/所有权释放后回到冻结点，再开视觉；模拟清扫后位姿变化不改变返回点。
既有187项AI/MCP/ASR和52项Qt契约重新通过；基础云端12例重复3轮36/36。新增返回表达
仅3/8，“记住现在位置完成后回来”“返回现在这儿”“回原地”等5例因本地正则未触发
位姿采集而整单追问。文本停顿1.6/2.5秒且前半句完整时仍拆成两个READY。视觉执行器仅
凭恢复导航模式就判成功：ABORT后显式退出、无COMPLETE退出、异步仍active及工具报错
注入均误报；四步扩展中视觉未完成仍调用后续导航。正常FOD_ABORTED/FAULT_STOP可拒绝，
不能断言9月11日现场也发生同一种误报。最终49个模拟场景42通过/7未满足预期，包含23份
云端三段计划回放；失败不是通过项，不与云端/单测累加作实车验收。Qt无心跳超过5秒的
真实等待及600秒合成年龄场景均正常完成，授权未误撤。新增simulate_ai_control.py和云端
测试--minimum/--extended，只有lo的网络/PID隔离、内存机器人反馈，无真实ROS控制、无
录音/播放/Whisper实测。本轮未修上述三类业务问题；测试夹具早期错误保留并已修正。
详情docs/AI_CONTROL_SIMULATION_20260912.md，证据validation/ai_control_simulation_20260912/。
项目README AI章节现含全部15工具（5只读/10变更）、参数、授权、合句/上下文、动态区域、
冻结点、顺序/清理/日志及未修边界；包README已同步。主运动/私有配置/真实区域哈希不变，
未新增测试区域、构建、部署、启停、提交或推送，原未提交业务修改保留。分支仍
robot_j6m_ws_vision_0911；本机两服务inactive/PID0，J6M只读current仍20260911_160159、
11311仍为晚间旧rosmaster PID98896，未接管/停机/发目标，也未测当前定位或速度。

2026-09-12 覆盖转场自动续试最新（本地，未部署）：用户要求Hybrid/TEB连续无进展重试
耗尽，以及转场路径偏离/边界交接后未确认停车时不再进入人工暂停。已在当前
robot_j6m_ws_vision_0911工作树修改coverage_manager：Hybrid线间转场和清扫入口rolling
Hybrid对准的一轮有限重试耗尽后，保留同一段及其依赖清扫线，进入WAITING_OBSTACLE并按
原任务transit_replan_period持续开启下一轮，直至成功、安全暂停、取消或节点关闭；不再
要求Qt点击恢复。路径偏离、越过转场边界或进入清扫入口后仍先精确取消旧Goal，原3秒内
未停车则持续等待新鲜物理里程计，连续2个样本|v|<=0.08m/s后才自动重规划/交接，等待时
不提交新目标。操作员暂停/取消、FOD仲裁、定位丢失、雷达失效和VCU故障仍优先中断；首次
Navfn入场重试耗尽仍人工暂停。未修改0.40m入口准入与0.30m清扫tracker武装差异，该问题
仍待另修。Release全工作区构建通过；覆盖包独立XML共205项（状态机153、几何26、契约15、
mux3、Hybrid C++ 8）0失败，catkin汇总213含同一8项C++嵌套重复；新增自动重试、停车等待
及并发人工/安全暂停回归；直接catkin测试
曾因绕过依赖环境缺costmap头失败，规定optimized环境重跑通过。报告
docs/COVERAGE_AUTOMATIC_TRANSITION_RETRY_20260912.md，证据
validation/coverage_auto_retry_20260912/。未部署/启停导航/发目标或速度，
未改配置、授权、提交或推送；此前未提交修改全部保留。

2026-09-11 深夜AI审计/修复最新（本地，未启动）：用户要求删除AI看门狗、修复区域覆盖
→返回当前点→视觉清扫，随后要求核对今天两轮日志。凌晨覆盖b9000178最终完成，后续
00:33:27普通导航控制失败；00:38:23视觉LOSS_CONFIRM期间移动0.063m超过原0.050m门
而ABORT，不能凭时间断言这些后续动作均属同一AI计划。晚间22:01:02有点位依据校验
拒绝；22:02的AI批次2faf091e在完成3条线后于22:04:57因Qt心跳超3秒撤权取消，Qt直到
22:44:13才退出。两轮原话/完整云端计划未持久化，不能声称已逐项还原语义；详见
docs/AI_CONTROL_AUDIT_FIX_20260911.md。现仅在robot_j6m_ws_vision_0911删除Qt3秒
自动撤权/取消逻辑，保留一次令牌认证、主动停止/撤权/节点关闭及底盘/定位/急停保护，
J6M真实AI后端失联GoalID租约保留。Qt不再重复已认证会话心跳。AI规划前可只读冻结
新鲜LOCALIZED map->base_link及地图摘要，作为本轮返回点，保持朝向；不把camera_init
当map、不在覆盖后重新取当前位置。补答保留本轮快照，独立新任务不复用旧预览；地图
变更阻止执行。云端通用提示和本地门检查返回/视觉步骤的存在与顺序；新增关键AI事件
request_id/原话/计划/步骤/拒绝原因脱敏日志。综合页导航、桥、覆盖/TEB/底盘及原视觉
0.050m保护未改。187项AI/MCP/ASR离线及52项Qt契约通过；真实目录+合成位姿云端最终
12/12 plan-only、均一次响应、平均2.04s/最大2.39s，首轮10/12缺信息格式拒绝证据保留。
新增日志测试首轮离线时间夹具失败后修复通过，最终Release与Qt重链退出0。
证据validation/ai_control_fix_20260911/。
本轮不需要更新J6M控制接口，最近已核对板端仍20260911_160159；本机两服务inactive/PID0，
但23:56只读发现J6M晚间21:52–21:53会话仍有rosmaster PID98896/11311监听及导航
roslaunch PID99133，不能声称两端已停净，未据此推断当前定位/任务/速度。助手未开
Qt/导航、未停止或接管板端旧会话、未发初值/目标/速度、未改私有配置或运动授权、未
提交/推送。后续重启须经用户同意先统一停止并核对两端停净，再同目录带原静态地图
完整启动Qt和AI，不能新Qt连接旧AI或叠加板端旧会话。实车连续任务尚未验收。

2026-09-11 16:41 再次启动最新：用户要求再次打开Qt。启动前两套服务inactive、无Qt，
J6M current实测仍20260911_160159，时钟正常，无11311监听。通过本工作区统一start
显式带原map_20260829_221335_gimp_cleaned（fused），退出0，内外runtime通过。
导航服务active/MainPID=231723，Qt PID=239306来自本工作区；地图READY、原5条区域
已加载，当前WAITING_INITIAL_POSE。本会话VCU报告硬件/机器人急停，未解除；待清扫/
覆盖/AI均无活动任务，ASR可用medium/cuda，三道AI授权false。16:39:24–39被动观察
三条速度指令及双轮反馈全零。主运动/FOD授权及配置哈希未改，未发初值/目标/速度、
未恢复旧任务。本轮未构建/部署/改业务逻辑/提交/推送；原未提交修改保留。证据目录
validation/pending_navigation_0911/reopen_20260911_1637/。须操作员设置本次真实初值，
不能沿用16:06会话；下方PID和运行快照均为历史。

2026-09-11 16:06 待清扫新版部署并完整启动最新：用户要求启动修改后的Qt，并明确带
静态地图、全部功能。仍在robot_j6m_ws_vision_0911，未提交/推送。统一stop退出0，
清理断电遗留记录；板端时间从2025-06-26校正至当前，随后deploy退出0、47秒，
J6M current已从20260911_014849切换为20260911_160159。板端静态检查通过，
共享接口两端MD5核对及实际运行服务握手为0c6be3379e5f6ea397f1cbc11681d36b，
视觉状态pending_target_protocol=2，待清扫IDLE/visual_servo/stand_off_m=1.5。
统一start显式加载map_20260829_221335_gimp_cleaned（fused），退出0，内外runtime
检查通过；635为已有Catkin结果汇总，不是本轮新测635项。导航服务active/MainPID=54061，
Qt PID=62108来自本工作区，旧Vision服务inactive。导航/覆盖/视觉/相机/BPU/AI节点均在，
Qt地图READY，加载原5条区域。当前WAITING_INITIAL_POSE，须操作员设置本次真实初值；
VCU报告遥控/机器人急停，未解除。AI/覆盖/待清扫无活动任务，ASR可用medium/cuda，
语音/解析/控制授权均false。16:05:39–54只读观察3条速度指令及双轮反馈全部为零。
主门true/FOD=true及两端私有配置、授权标记哈希未改；未发初值/目标/速度或恢复旧任务。
启动期Qt有等待TEB动态重配置服务超时提示，尚未定位时move_base未完成初始化，不能
据启动检查宣称任务/实车验收。记录docs/PENDING_LITTER_READY_20260911.md，证据
validation/pending_navigation_0911/launch_20260911/。下方“未部署”均为上一阶段历史。

2026-09-11 待清扫修改交付最新（本地可部署，未部署）：用户确认按方案实施且仅允许
robot_j6m_ws_vision_0911分支，当前分支已核对，原0911仍为e648da6。已修正普通目标
订阅者身份检查，允许Qt显示；待清扫独立选择默认1.5m、朝向垃圾的可达接近点，
检查现有代价地图完整外廓并查询原普通规划。近处侧后方/过近目标仍导航调整；到
1–2m且朝向合格，精确结束本次目标、确认不可重发及连续停车后交接FOD。原综合页
主窗口/RViz、导航桥、模式仲裁、覆盖/TEB/底盘移动逻辑均未改。仅待清扫指定新的
visual_servo完成策略：允许获取时以唯一近邻map证据重关联检测ID，尾段用原视觉
滚刷通过流程，不再额外要求map10cm；保留本轮令牌/新完成序号/停车证据门。Qt中文
状态和失败日志已补齐。SetFodCleaningTarget新增策略/令牌字段，MD5为
0c6be3379e5f6ea397f1cbc11681d36b，两端部署前后自动核对，旧空策略兼容保留。
Release、121项控制单测、108项Qt/导航桥/双机契约、7项真实协调器/桥合成后端ROS场景、
11项真实视觉控制合成传感器测试、Qt页12项/注册存储20项、静态及本地暂存安装检查
通过。ROS测试网络仅lo，不等于实车/完整TEB移动验收；首轮序号关联与夹具失败证据
保留。报告docs/PENDING_LITTER_READY_20260911.md，证据validation/pending_navigation_0911/。
本轮未部署J6M、未开实车Qt/导航、未发真实目标/速度。主门/FOD授权及私有配置哈希
未改；本机两服务inactive/MainPID=0，最近已验证J6M版本为20260911_014849，本轮
未重新实测板端current。用户后续自行完整停机后执行本目录optimized.sh deploy。
修改尚未提交/推送；不要把下方“待确认”当作当前状态。

2026-09-11 待清扫入口分析/新分支最新：用户要求先保存、再提出方案，确认后才改。
已把当前完整源码保存到原0911，提交e648da6，随后在本工作区建立并切换至
robot_j6m_ws_vision_0911；未另建目录、未改旧Vision工作树、未推送。已离线复现
待清扫前置条件把simple_goal订阅总数必须为1，和Qt已启用的Navigation goal显示
订阅冲突：2个订阅者即拒绝，综合页发点则无此门；另复现1m后方目标跳过导航后因
180°朝向拒绝。现场点击日志未取得，J6M SSH当前超时，不能声称该次现场原因已经
逐条实测。本机两服务inactive/MainPID=0；最近已验证部署仍为20260911_014849，
本轮未改业务代码/构建/部署/启停/授权、未发目标或速度。待确认方案见
docs/PENDING_LITTER_NAVIGATION_PLAN_20260911.md：同普通导航入口、1–2m接近停车后
视觉交接，并按用户新要求拟恢复普通视觉完成逻辑，取消旧10cm额外完成门；尚未实施。

2026-09-11 转场交接修复部署最新：用户明确“部署”，已统一停机退出0，清理断电遗留
PID记录；无可达本候选ROS master/活动目标。统一deploy退出0、169秒，J6M current已
从20260910_233119切换为20260911_014849。断电后板端时间回到2025-06-26，构建早期
有clock-skew警告，已用原校时脚本修复（偏差-2ms）；日志确认两个修改单元均原生重编译。
6个源码/配置及安装头文件/两配置SHA256与本机一致，新库包含标记和恢复代码，两库即时
符号解析加载通过，板端静态健康和两个交接接口MD5一致性通过。安装launch展开2m前视、
4m入口恢复，安装碰撞配置5m保持。私有配置/运动授权哈希保持，主运动及FOD持久授权
未改。当前两服务inactive/MainPID=0、板端本候选run目录为空、11311无监听；未启动
导航/Qt、未发真实初值/目标/速度、未恢复任务。后续由操作员正常完整启动Qt，设置
本次真实初值并等LOCALIZED后实验，实车摆动改善尚待验收。报告已追加到
docs/FIXED_GEAR_HANDOFF_FIX_20260911.md，证据validation/fixed_gear_handoff_20260911/
deploy_20260911_014837/。0911修复仍未额外提交/推送，修改前检查点8bdd8e2保留。

2026-09-11 转场/TEB交接修复最新（本地未部署）：用户要求保存当前源码到0911后添加
动作标记和处理逻辑。已从0909建立0911，修改前完整源码检查点为8bdd8e2（包含此前
待清扫垃圾/视觉/Qt修改，不含忽略的私有配置和运行资产），未推送。随后覆盖全局规划器
每次同步装载路径分配动作序号，经PoseStamped.header.seq传给TEB，周期规划/租约刷新
不换号；同挡位新段及同线恢复均清除旧优化带和振荡/不可行历史。错误挡位仍输出零，
每次故障首次只重置一次，要求连续5次可行且明确同向的解后放行；零速和其他失败不计
稳定证据。新增互斥锁保护优化/重配/装载，覆盖管理器及2m前视、4m入口恢复、5m碰撞
窗口未改。Release、220项独立单测、5个真实插件隔离交接场景及静态检查通过；合成
目标/速度仅在lo网络命名空间，未接实车。报告docs/FIXED_GEAR_HANDOFF_FIX_20260911.md，
证据validation/fixed_gear_handoff_20260911/，最终模拟20260911_014531_845048。
用户中途报告断电后继续；只读SSH确认板端已重新在线，current仍20260910_233119。
本轮未部署、重启导航、恢复任务、发真实初值/目标/速度；断电前LOCALIZED不可视为当前
会话验收。主运动/FOD持久授权保留。修复源码和报告仍在0911工作树未额外提交/推送，
实车摆动改善需后续部署和现场实验验证。

2026-09-10 FOD持久运动授权最新：用户明确“运动授权打开，后续Qt打开要能实现全部功能”。
主门true及已有motion_authorized.ok保留，将本目录私有配置FOD_MOTION_ENABLED从false
改为true，并同步J6M本候选配置；两端SHA256一致。此为用户要求的持久配置，下次正常
完整启动无需额外--authorize-fod-motion；不能再按下方历史false在收尾撤回。没有改公开
launch默认值、速度上限、急停/定位/传感器/唯一速度源保护，也未自动开启麦克风或AI
控制授权。两端配置读取及板端安装launch展开验证allow_motion=true、external_estop_override=false
通过；只是启动参数验证，没有运行态或实车移动验收。Qt由用户自行启动，两服务仍
inactive/MainPID=0，J6M current仍20260910_233119，无导航运行PID/11311监听；未发初值/
目标/速度，本轮无需重新构建部署。完整启动后须操作员给本次真实初值并等LOCALIZED，
语音/解析/AI控制继续通过Qt各自授权入口使用。备份及证据位于
`runtime/fod_motion_authorization_20260910_DgGBPN/`；板端原配置保留为
`dual_host/config/dual_host.env.before_fod_motion_20260910_DgGBPN`。未提交/推送。

2026-09-10 待清扫垃圾部署最新：用户明确“部署，部署后告知，我再打开Qt”。已通过本目录
统一deploy入口在J6M原生安装release `20260910_233119`，退出0、53秒，current已从
`20260909_003347`切换到该版本。新增共享消息包随release安装；板端静态健康通过，
5个消息/服务MD5与本机一致，11个关键源码/配置/接口文件哈希一致（两节点忽略catkin
改写的shebang）。板端实际安装的协调器/视觉控制节点导入及launch节点展开通过，包含
`/pending_litter_cleaner`；未启动ROS节点。两服务最新仍inactive/MainPID=0，J6M11311
无监听、无本导航运行PID记录。主门true、FOD=false保留，未开Qt、未发初值/目标/速度，
由用户自行通过本工作区统一入口完整启动；不要自动打开Qt或开启FOD运动门。本机Qt
已构建，本轮未再改业务逻辑、提交或推送，未进行实车移动验收。证据位于
`validation/pending_litter_cleaning_20260910/deploy*.log`与`deploy_verification.json`，
部署记录已追加到`docs/PENDING_LITTER_CLEANING_20260910.md`。下方“未部署”属前一阶段。

2026-09-10 待清扫垃圾合并/控制最新（本地未部署）：按用户要求，将独立视觉工作树
`feature/vision-map-localization-0908` 的 Qt 待清扫界面及地图定位/消息依赖合入本目录
`0909`；来源工作树未改。本地新增独立 pending_litter_cleaner：普通 move_base 导航到
距所选点 1.50m 的朝向目标位姿，等待确切 GoalID 完成及禁止旧目标重发，再经原 FOD
仲裁器交接视觉。仅此入口启用选定 ID/map 坐标绑定和前方参考点轨迹 10cm 完成判据；
倒车、零速漂移、方向切换段不计，且要求停车确认。普通视觉/智能语音保留原 0.50m
消失后流程；覆盖、move_base/TEB、导航所有权桥和底盘驱动移动逻辑未改。GPS_ACTIVE
本身不作为成功，必须匹配本次新序号、ID、坐标和前向覆盖证据；取消末端竞争也拒绝
提交成功。Qt 异步服务/中止反馈/精确删除已接通，旧锁存结果不会删除新任务点。
相机参数同步 Vision 中用户确认的前0.42/右0.13/低0.03m、42°；清扫参考点0.52m仍需
现场核对，不能把代码10cm判据当物理精度验收。Release及最终Qt重链通过，控制90项、
地图/Qt契约75项（含检测解释器包装，内部15项不重复计）、依赖24项、Qt页面12项、
注册/存储20项及隔离真实视觉控制节点10项通过；静态健康通过。隔离测试只有lo和合成
传感器，无实车ROS连接；选点约0.20m消失后前进即完成，横偏30cm触发行程门而不完成。
证据 `validation/pending_litter_cleaning_20260910/`，报告
`docs/PENDING_LITTER_CLEANING_20260910.md`。两服务最新只读均inactive/MainPID=0，J6M
导航current仍`20260909_003347`，本轮未部署、未开真实Qt、未发初值/目标/速度。主门true、
FOD=false保留，私有配置/授权及真实区域未改。部署脚本已补齐新消息包白名单和服务/
安装检查，仅本地语法校验，未实际部署。新源码未提交/推送；后续须先部署共享
消息及J6M控制代码再完整启动。用户要求修改后先询问是否打开Qt，不能自动启动/放开FOD。

2026-09-10 19:40 云端计划格式修复/断电恢复最新：现场智能语音请求 HTTP 200，但两次
`submit_plan.arguments` 均非合法 JSON，本地在计划阶段拒绝，覆盖 IDLE、控制授权 false，
没有执行动作。旧解析只接受裸 JSON 字符串。现增加有边界的兼容解析：对象参数、唯一完整
对象的围栏/文字包装、字符串外结尾逗号、原始控制字符和单层双编码可归一化；缺括号/引号/
值、截断或两个对象仍拒绝。归一化后原唯一计划、字段、工具参数、动态区域、点位和完整性
校验全部保留；首次失败会要求基于原指令从头提交严格 JSON，二次失败继续零调用。新增格式
回归后 9 个隔离 Nose 文件共 170 项通过，Release 构建通过；真实目录云端 plan-only
28/28，均一次响应，平均 1.55 秒/最长 2.13 秒，证据
`validation/voice_region_cloud_20260910_0909_v7.json`，报告已追加到
`docs/VOICE_DYNAMIC_REGION_SYNC_20260910.md`。首次统一重启停机时现场断电；供电恢复后确认
无残留再冷启动，退出 0、583 项 runtime 通过。当前服务 active/MainPID=26730，Qt/AI
PID=34579/34575，地图 READY、WAITING_INITIAL_POSE、覆盖 IDLE，三道 AI 授权 false，
3 条最终速度全零；底盘报告 VCU 遥控/机器人急停，未解除。断电后 Deli USB 音频虽为
ALSA card0，但两个设备节点异常为 root:root 0600，AI 因当前用户打不开而 ASR UNAVAILABLE；
无免密 sudo，未强改权限。需现场拔插 Deli 接收器让 udev 重建设备，确认 arecord 可见后
再重启/切模型；在此之前不能称现场语音回归通过。J6M 未重新部署，未发初值/目标/任务。

2026-09-10 19:12 现场语义二次修正最新：操作员指出“研究院大楼前门区域”就是当前
目录的“研究院大楼前大厅”，且“看周围有没有垃圾，有垃圾就清扫”应直接启动视觉伺服；
另明确“原点”默认地图原点。只读复现确认云端虽已判断前大厅为唯一前部候选，却因门/大厅
字面差异追问；此前还把正确的“地图上面的原点/地图零点”被本地点位证据门拒绝。现通用
规则改为主体+方位优先，入口/门口/门区域与厅/大厅/门厅在唯一候选时兼容；没有为当前地图
加固定别名。同地点同方位多候选增加本地兄弟候选门，防止模型按目录顺序任选。
“查看/搜索周围垃圾，有垃圾即清扫”现映射一次 `start_spot_cleaning`，目标存在性由 FOD
视觉伺服内部处理；“原点/零点/地图上面的原点”均作为 map(0,0,0) 的明确原文依据。
同时修复长计划完整性：未保存的“现在/刚才/说话时的位置”不得被静默跳过，必须空计划
询问其 map 坐标，其余动作仍在 understood_sequence 保留。真实目录 28 种口语 28/28、
内存动态目录 9/9、整段历史 large 转写语义/噪声检查及 167 项隔离单测通过，均为
plan-only，无 ROS 机器人动作。中间 `_v2/_v3/_v4/_v5` 失败证据保留，最终证据为
`validation/voice_region_cloud_20260910_0909_v6.json`、
`validation/voice_dynamic_region_cloud_20260910_0909_v4.json`、
`validation/voice_turn_fix_20260909/cloud_and_noise_visual_v3.json`。
统一 restart 退出 0、583 项 runtime 通过；当前导航服务 active/MainPID=265424，视觉服务
inactive，AI/Qt PID=273119/273132，地图 READY、WAITING_INITIAL_POSE、覆盖/AI IDLE，
三道 AI 授权 false，3 条最终速度全零。J6M 仍为 `20260909_003347`，未重新部署；未发送
初值/目标/任务。后续修正保存于本地 `0909`，未推送，真实区域配置未增加测试区域。

2026-09-10 18:44 智能语音同步/重启最新：已确认操作员此前确实从本目录启动；问题不是
启动目录错误，而是通用动态区域语义修复当时只存在于独立视觉工作树，本目录 `0909`
仍运行旧规划逻辑。现已把语音防伪触发、自然停顿合句/短片段等待、三轮上下文，以及
动态区域目录、近似地名匹配、区域清扫不拆导航、模糊区域禁止充当导航点等完整同步到
`0909`，并完成本机 Release 构建。系统提示词只描述通用匹配规则；“研究院后大厅”等
仅为可替换推理示例，运行时每次读取完整真实目录并在目录变化时清除旧区域上下文。
新增区域必须能由同一规则生效；多候选、方位冲突、未知区域均要求澄清。实验虚拟区域
仅以内存目录注入测试，未写入或污染真实配置。9 个语音/MCP 测试文件逐个隔离运行共
164 项通过；真实云端现有目录 10/10、内存新增目录 6/6 计划预览通过。目标原话
“请你到研究院前门去，在那里清扫一下”只返回一次
`start_coverage_cleaning(研究院大楼前大厅)`。验证均为 plan-only，未执行机器人工具。
统一 restart 带原静态地图退出 0，583 项严格运行检查通过；当前服务
`autolabor-navigation-20260907` active/MainPID=122771，视觉服务 inactive，Qt/AI PID
130311/130307，地图 READY、WAITING_INITIAL_POSE、覆盖 IDLE。语音/解析/控制三门默认
false，3 条最终速度全零；未发送初值/目标。J6M 仍为 `20260909_003347`，本轮未重新
部署。报告 `docs/VOICE_DYNAMIC_REGION_SYNC_20260910.md`，云端证据位于
`validation/voice_region_cloud_20260910_0909.json` 与
`validation/voice_dynamic_region_cloud_20260910_0909.json`。修改保存于本地 `0909`，未推送。

2026-09-09 21:57 语音重启交接：用户现场实际运行的是独立视觉目录
`/home/slam/robot_j6m_ws_vision_0908`，21:39 的 submit_plan 拒绝来自其旧语音节点。
按用户“用新的、全部重启”要求，新语音源码已合入该视觉分支并本机独立构建，保留其
视觉二维坐标/标定及 false/false 运动门。该目录 full-restart 带原地图退出 0，
内外 runtime 通过；服务 autolabor-vision-0908 active/MainPID=2146813、Qt=2154494、
AI=2154507，新 WebRTC/1000ms/medium 已生效。地图 READY，仍需本次真实初值；
语音/解析/控制授权默认关闭，15 秒指令与轮速全零，无活动覆盖。未发送初值/目标。
视觉 J6M current=`20260909_194502`，本目录 J6M current=`20260909_003347` 不变。
本目录未启动、未部署，0909 原语音源码及未提交修改保留；两目录均未提交或推送。
后续现场启停/监测以视觉目录及其 `docs/SMART_VOICE_MERGE_RESTART_20260909.md` 为准，
不要把下方旧完整会话仍运行的记录当现状，也不要同时启动本目录争抢硬件。

2026-09-09 智能语音自然停顿修复（本地候选）：用户要求解决伪指令和长句切碎，已在
0909 工作树加入 WebRTC/平稳噪声/识别置信及重复输出过滤，声学切段1秒，语义等待
1.5/4秒、孤立短片段6秒过期、最近3轮/60秒上下文。Qt显示合并草稿和待补充动作理解。
实际60秒操作员录音数字回放，small/medium/large对此前large整段机器转写差异率为
52.17/18.84/10.14%，非人工真值准确率；small后15秒重复“车”字被拒绝，medium漏句，
不能宣称全部模型识别通过。large保留主要任务顺序；返回说话时位置和条件清扫工具缺口
仍存在，返回空可执行计划并要求补充。真实云端区域补答及支持的多区域→原点顺序通过。
本机Release、143项语音包及Qt的52项契约/11项存储/6项隔离窗口检查均通过；
真实云端与噪声10项检查通过。Qt窗口检查包括合并草稿及待补充序列，未启动实际渲染。
未重启完整栈、未开麦/发目标/改运动设置、未部署J6M；只读current仍20260909_003347。
运行中Qt/AI仍为重启前逻辑，新代码待下一次统一重启生效。未提交/推送，私有配置未改，
ASR venv新增webrtcvad。报告docs/SMART_VOICE_TURN_FIX_20260909.md，原始证据
validation/voice_turn_fix_20260909/；最终文件为small_verified/medium_verified/large_final.json。

2026-09-09 智能语音优化最新：用户要求先保存当前代码到 0909，再优化并测试
small/medium/large。已创建本地分支 `0909`，优化前检查点为 `d36febb`；其后的覆盖导航
公开发布提交 `febc449` 原样保留。Whisper 三个独立冷进程均复现首句 12.68/19.11/24.98 秒
且输出无效连续感叹号，连同模型装载的冷路径为 17.75/29.21/42.20 秒。现改为语音授权后、
开麦前异步加载并静音预热，Qt 的 LOADING 阶段禁用录音/智能监听；撤权仍使结果失效并在
CUDA 调用退出后卸载。文本解码关闭时间戳，VAD 尾静音 800→600 ms，并记录加载、排队和
纯解码耗时。16 条 edge-tts 中文指令合成集（两音色，一组 18 dB 固定噪声）预热后
small/medium/large 平均 0.99/1.89/2.48 秒，CER 4.81/2.88/0.48%，槽位召回
90.74/96.30/98.15%；默认 medium 是当前速度/准确率折中。合成集不是现场准确率。
32 项 worker、29 项授权和 Qt/构建等验证以最终报告为准。未启动导航/Qt、未开麦、未调用
DeepSeek、未部署 J6M、未发送控制。详见 `docs/SMART_VOICE_OPTIMIZATION_20260909.md`，
原始数据 `validation/smart_voice_optimization_20260909/`。

2026-09-09 覆盖导航已公开发布：源项目发布准备提交为 `5ddce5d`，独立公开仓库 main
为 `0350307f9a41e140c3fc5a73a8dc4ec00c00541b`，目标
`https://github.com/cl4mat/autolabor-coverage-navigation`。GitHub 授权账号已核对为
cl4mat，远端哈希与本地发布提交一致，About 简介已更新；HTTPS 全新克隆后几何示例及
26 项测试通过。GitHub Actions `build-and-planner-tests` run 34325629265 成功：干净
x86_64 Noetic 容器构建、单元测试和真实插件合成场景均通过。此前本地 ARM64 干净容器
验证为245项独立单元检查、36项清扫插件及14项首入口场景通过。仓库公开版包含覆盖包、
定制 TEB、底盘接口和所有权桥；不包含整机历史、运行资产、地图、凭据或运动授权。
本次未启动/部署/控制实车，运动设置未改。源项目原 origin 未修改或推送。
完整发布方法见 docs/COVERAGE_OPEN_SOURCE.md；本地证据在
runtime/coverage_publication_20260909/。工作树随后出现两个与本任务无关、未跟踪的 ASR
脚本，未纳入提交，不要清理或误称工作树完全干净。

2026-09-09 覆盖导航开源准备：用户明确要求在源项目补齐架构/测试/提交步骤，再提交到
其新建公开仓库 `https://github.com/cl4mat/autolabor-coverage-navigation.git`。现有 origin
属于 Doribelove，不是用户目标，不向它推送，也不改原远端。独立白名单导出包含覆盖包、
定制 TEB、底盘接口/驱动和所有权桥；不复制原 Git 历史、运行资产、地图、凭据或授权。
源文档和公开模板见 `docs/COVERAGE_OPEN_SOURCE.md`、`distribution/coverage_navigation/`，
出口为 `scripts/export_coverage_navigation.py`。README/简介已说明四轮前轮转向、阿克曼
运动学、自选区域以及区域外需留入场/转弯/换向自由空间；区域不是硬边界。
干净官方 Noetic/Focal ARM64 容器 Release 构建通过；245 项独立单元检查、36 项清扫
插件及 14 项首入口场景通过，原工作区 15 项源码契约也通过。Catkin 原汇总264含嵌套
C++重复，独立 XML 为221，另桥24，勿夸大。验证详见公开模板 docs/VALIDATION.md。
运行算法和实车配置未改、未重启/部署 J6M、未恢复实验；已有5米修复一并纳入源码保存。
目标仓库已确认公开且为空。现有 SSH 身份 Doribelove 被 GitHub 明确拒绝目标写入；
需要 cl4mat 授权后才能远端推送及更新 About，不能声称已公开提交。发布工作与验证记录
位于 `runtime/coverage_publication_20260909/`，本地身份按用户提供的 cl4mat 账号设置，
不改全局 Git/SSH 配置。原主门 true/FOD=false/1.60 与授权保持，后续不得自动恢复运动。

2026-09-09 11:22 实验记录最新：操作员已自行启动本候选并设置本次初值，实测 LOCALIZED，
J6M current 为 `20260909_003347`，运行参数清扫前方 5.0 m / 入口恢复 4.0 m。
本组 3 轮均最终 COMPLETED；第三轮先因 VCU robot emergency 暂停 17.5 秒，再因
转场执行重试耗尽暂停 21.5 秒，恢复后完成，不能算无人干预通过。清扫实测均速
1.08/0.98/0.91 m/s；71 次 Hybrid 请求得到 69 条有效路径、2 次目标外廓无效，无搜索
超时。第三轮换向接续缓存失效 25 次，规划有路径但仍出现执行无进展；不是 CPU 持续满载。
用户宣布实验结束后，被动监测于 11:22:19 正常退出，未发控制指令、修改运动设置或停机。
本次未改业务代码/构建/部署/提交；主门 true/FOD=false/1.60 上限及原授权保留。
不要将下方凌晨停止或等待初值当成现状，也不要自动恢复旧实验。
报告 `docs/HYBRID_CPU_EXPERIMENT_20260909.md`，原始数据
`validation/coverage_live_20260909/20260909_110209/`，含整板/进程/线程 CPU、动作、速度与 perf。

2026-09-09 00:36 部署最新：用户要求先保存当前代码到 0908，再把清扫碰撞检查限制为
可配置的前方 5 米并部署 J6M。修改前代码/交接已提交到本地分支 `0908`，提交
`9c69b7d`，未推送；本轮修复仍留在该分支工作树，未额外提交。
新增 coverage_global_planner.yaml 的 sweep_collision_check_horizon=5.0，ENFORCED_SWEEP
每次从实时位置沿剩余清扫线检查前方窗口，完整外廓/TEB/未知空间/边界检查保留；
覆盖入口准入、状态机、Hybrid 3 m 和 entry_recovery 4 m 均未改。本机 Release、193 项
覆盖 Python 测试、36 项真实插件隔离检查及静态检查通过。J6M 原生发布
`20260909_003347`，板端静态检查、安装/编译源哈希、安装库及 launch 展开 5.0 m 均通过。
原任务停机前为 PAUSED，已保存快照并统一停净。MID360 固定网口无载波、底盘与雷达
反馈此前已长时间中断；当前完整导航 inactive/MainPID=0，未恢复启动/旧任务。
无当前实机运行态/移动验收结论，需现场链路恢复后完整启动并设置新的真实初值。
主门 true/FOD=false/1.60 上限和授权保留，私有配置未改。被动记录器已随原服务结束。
详见 docs/SWEEP_COLLISION_HORIZON_20260909.md、validation/sweep_horizon_fix_latest.txt。

2026-09-08 22:14 当前清扫停滞只读审计：本次操作员初值已设置，LOCALIZED，不能再
沿用下方 WAITING_INITIAL_POSE。当前计划 a902200d614d4f0cbe9dd285f59208fc，第 8/8 段，
79.9652%，active=true、paused=false；SWEEPING 和短暂 WAITING_OBSTACLE 循环，指令及
双轮零速，底盘/避障就绪。22:06:06 起全局规划器反复拒绝强制清扫线，非入口/4 米门。
实时地图复算命中前方约 15.126 m 的单个致命栅格（16.75,-26.95），原静态图为空地。
整条剩余约 19.1 m 清扫线碰撞检查导致入口立即拒绝；实际清除射线范围 11 m，未确定
远端障碍记录是否残留或现场实物。已截图、保存地图/日志，未清图、改控制或暂停/取消。
运行版仍 20260908_214006，主门 true/FOD=false/1.60 上限保留。证据与运行边界见
docs/SWEEP_BLOCKED_AUDIT_20260908.md、validation/sweep_blocked_audit_latest.txt。

2026-09-08 21:45 部署启动最新：用户要求“现在部署，进行实验”。已通过视觉会话的
stop.request 正常关闭 Qt/相机与其私有 BPU 服务（返回 0），主导航此前已统一停净。
本地已验证代码通过候选部署入口原生发布为 J6M `20260908_214006`，板端静态检查
通过，管理器与 coverage.yaml 两端 SHA256 一致。带原静态地图完整启动返回 0，
严格 runtime 通过；active/MainPID=1092384，管理器 PID=824590，Qt 地图 READY。
运行参数 4.00 m、入口 0.40 m/25°、规划 0.30 m/20° 已核对，新触发代码生效。
当前为本次冷启动的 WAITING_INITIAL_POSE，需要操作员按真实位置设置新初值。
覆盖 IDLE/无活动批次，急停反馈已解除、底盘/避障就绪；30 秒最终指令 1483 条、
双轮各 1507 条全部零速。启动期记录 2 次 VCU ControlTimeout 和急停状态，后续
30 秒未复现控制超时。完整归档另见 21:43:38–43 的双轮非零反馈（最高
0.458/0.433 m/s），以及零星 ±0.01237 m/s 反馈，最后一次为 21:46:15；全会话
ROS 最终指令均零，来源尚未确认，不能把上述 30 秒静止窗口推广到整个会话。
当前双轮已归零。等待初值期间 move_base/FOD 的 TF 告警仍存在，不能宣称
定位或实车恢复已验收。当前沿用操作员手动实验，ABC 自动控制 STOP 保留。
被动记录器恢复于 `validation/coverage_live_20260908/20260908_214201/`，
部署证据见 `validation/entry_recovery_deploy_latest.txt`。主门 true、FOD=false、
1.60 上限与配置/授权均保留；助手未发送初值、运动目标或非零速度。未提交或推送。

2026-09-08 入口恢复触发修复（本地未发布）：用户要求恢复 4 米上限，只收紧触发，
且不得影响入口合格后进入清扫。配置和默认值现为 4.00 m；不再因普通转场失败距入口
2 m 内或单独清扫前入口超差就启用特殊恢复。必须有最终接近段可信连续记录、有向进度
达到 85%、沿实际行进方向越过原入口平面至少 0.02 m、当前在原 0.40 m/25° 容差之外
且距入口不超过 2 m，才应用原恢复代价及 4 m 门。每次规划前重判并清除过期标记；
入口合格仍直接进入原停车/清扫交接，不新增 85% 或越界门槛。原代价数值与运动保护不变。
2 项旧代码误触发断言复现，修复后 149 项状态机、193 项覆盖包 Python 测试通过；
本机 Release 构建和静态检查通过。J6M current 只读确认仍为
`20260908_192331`（10 m 旧触发版），未部署、未启动导航、未发运动目标。
导航 inactive/MainPID=0，独立视觉会话保留。未提交或推送；详见
`docs/ENTRY_RECOVERY_TRIGGER_FIX_20260908.md` 和 `validation/entry_recovery_trigger_latest.txt`。

2026-09-08 21:08 最新：用户要求只打开本版 Qt 视觉识别。已通过统一入口完整停止导航
（退出 0），被动覆盖记录器随原服务退出；随后在本机独立 ROS master
`http://127.0.0.1:11571` 启动 ZED QUALITY RGB-D、FCOS 几何筛选和 Qt BPU 预览。
导航、定位、雷达、覆盖、底盘及 CenterPoint ROS 节点均未启动；ZED 跟踪及 RViz 关闭。
25 秒观察收到 373 帧有效且已标定结果，约 14.91 Hz，未收到速度、目标或初值消息。
当前场景保留不确定框，不能据此宣称垃圾精度验收通过。窗口持续运行，无演示截止；
关闭 Qt 会结束本次相机、识别及私有 BPU 会话。主门 true、FOD=false、1.60 m/s 和
授权标记保留，J6M current 仍 `20260908_192331`。未构建、部署或提交；原有未提交
导航修改保留。完整导航会话已结束，后续重启导航需新会话真实初值，不能沿用旧定位。
运行记录和停止方式见 `docs/VISION_ONLY_SESSION_20260908.md`。

2026-09-08 后续只读转场审计：用户手动任务 `8c3ae04f72e84a73b6277e6b0e0aea3b`
在 19:50–19:51 的第 2→3 条线转场失败，停于第 5/8 段、56.6495%。11 次 Hybrid
请求均在 6×6 m 窗口成功，最长约 0.757 s；包含获准执行的 6.90 m 全倒车大圆弧，
取消前定位反馈累计约 1.779 m，横偏 0.357 m 后重规划，再因低进展耗尽重试暂停。
两搜索线程只区分启发权重，并无前/倒车起步分工；日志未保存选中 lane。
发现短 cusp 的 SUCCEEDED 终态直接返回、未复核有向进度的代码缺口，与 0.30 m
小段仅挪约 0.07–0.08 m 就报告到达、随后无法接回后缀的现象吻合，尚未修复。
当前恢复代价按 F/R 0.20/0.80 m/s 计算、实际倒车上限 0.30；候选选择优先换向次数。
详细时间线、证据及边界见 `docs/TRANSITION_REVERSE_PATH_AUDIT_20260908.md`。
本次仅只读查询和保存分析，未改控制/参数或恢复任务，自动实验 STOP 仍保留。

2026-09-08 19:40 最新：用户明确要求“解除暂停，恢复手动实验”。操作员已提交本次
真实初值，实时 LOCALIZED（overlap=0.9992、RMSE=0.1645、inliers=4854），无需再次
设置本会话初值。底盘/避障就绪，无活动任务、无保留目标；助手已调用导航暂停服务
false，返回 `navigation resumed without a retained target`，导航与覆盖 paused 均
确认 false。恢复瞬间覆盖 IDLE、无批次，指令/双轮零速；此后由操作员手动实验。
入口恢复总长运行值仍 10.0 m，release `20260908_192331` 不变。后台被动记录器继续
运行，自动多轮实验 STOP 标记保留；不据此恢复助手自动巡扫或重发旧目标。
证据 `validation/manual_experiment_resume_20260908_194029.json`。本次仅解除暂停并记录，
未重启、构建、部署或发送初值/运动目标，保留既有运动授权和速度上限。

2026-09-08 19:30 最新：按用户要求，将入口恢复路径总长从 4.00 m 调整为 10.00 m，
配置及两处默认值已同步；入口容差、恢复分类、速度和其他保护不变。140 项状态机
测试（含 10 m 接受/超限拒绝）通过，本机 Release 构建、静态检查、J6M 原生发布与
板端静态检查通过。current 已更新为 `20260908_192331`，配置和管理器两端 SHA256
一致。统一停机、带原静态地图冷启动均退出 0，runtime 检查通过；候选 active，
MainPID=523119，覆盖管理器 J6M PID=781319，Qt 地图 READY。
19:29:36–19:30:36 静止观察中，实际参数前后均 10.0；3022 条最终指令、双轮各
3067 条反馈全零，覆盖 IDLE/无活动批次、导航暂停 true，传感器持续更新。
当前新会话为 WAITING_INITIAL_POSE；须由操作员在下次实验前重新设置真实初值，
不能沿用 17:33:51 的旧会话初值。初值前 move_base 尚无 status 发布、记录 12 条
等待 map→base_link TF 的告警属该阶段预期，不能宣称已完成定位/导航移动稳定性验收。
用户要求读取和运行稳定后告知再开始实验，本轮仍保持暂停，ABC STOP 标记保留，
没有发送初值、目标或非零速度。主门 true、FOD=false、1.60 m/s 和授权标记保留。
被动记录器已恢复至 `validation/coverage_live_20260908/20260908_192709/`。
变更、验证及当前生效状态见 `docs/ENTRY_RECOVERY_LIMIT_20260908.md`，证据路径见
`validation/entry_recovery_10m_latest.txt`。未提交或推送。

2026-09-08 18:13 最新：用户因下课高峰期明确暂停实验，并要求在切换网络前保存
实验进度与终端数据。18:09 已设导航暂停 true，A 批次此前已按精确 ID 取消；
18:13 连续 15 秒确认无活动目标，730 条最终指令、双轮各 755 条反馈全零。
保留主门 true、FOD=false、1.60 m/s 和授权标记，完整栈及被动记录器留存运行。
`validation/abc_trials_20260908_1752/STOP` 保留；未经用户明确继续，不得自动恢复
实验、发送目标或位置调整。切换网络后的运行/连接状态须重新实测。
第一轮 A 在 27.5172% 的第 3/8 段转场复现恢复路径 4.20 m 超过 4.00 m 门限，
已取消，B/C 与提速对比尚未执行，辅助 reposition.py 未运行，尚无最佳参数结论。
本次 17:27 启动会话已有操作员真实初值，不重复索取；如后来完整冷启动则须新初值。
交接见 `docs/EXPERIMENT_HANDOFF_20260908_PAUSED.md`，固定归档位置见
`validation/network_switch_20260908_latest.txt`。本轮未构建、部署或提交。

2026-09-08 17:51 多区域实车实验授权：用户明确将底盘控制权限交给助手，授权对 Qt
新保存的 A、B、C 反复进行多轮实验，包括轮流清扫、约半程取消后转另一区域；突发
行人情况由现场操作员告知。随后追加重点关注转场停滞及覆盖管理器拒绝运动，并允许
卡住时经受保护控制入口调整至下一条轨迹附近，研究入口恢复路径总长上限。
沿用已确认的封闭测试区/实体急停/1.60 m/s 最终上限，主门 true、FOD=false 保留。
助手可在本次授权范围内发起任务，不得再把下方历史“助手未发目标”当作禁止本轮执行。
本轮先以清扫/转场前后向不超过 0.30 m/s 验证；保留定位、避障、运动门、唯一最终
速度发布者和完整任务所有权，不允许绕过保护直接发布第二路最终 cmd_vel。
每次人工式位置调整、任务取消和暂停必须记录，不能当作无人干预成功。实验定义及
控制证据位于 `validation/abc_trials_20260908_1752/`，原被动记录器继续运行。

2026-09-08 16:56 主运动授权最新：用户明确要求“开启主运动授权”。沿用已记录的封闭净空
测试区、人员远离、实体急停可用与 1.60 m/s 上限确认；当前 CAN 固定端口已确认。
预检 LOCALIZED、底盘及避障就绪、无活动目标、指令及双轮零速。统一停机退出 0 后，
通过本候选授权入口创建 `runtime/motion_authorized.ok`，私有配置仅将 MOTION_ENABLED
改为 true；FOD=false、导航 0.80/倒车 0.30 和最终 1.60 上限不变。
带原静态地图完整冷启动退出 0，严格 runtime 通过；active/MainPID=980973、Qt PID=988649，
地图 READY。实际网关参数 motion_enabled:=true，看门狗 true/1.60/0.25 秒，J6M 配置
同步为主门 true/FOD=false；current 仍 `20260907_214928`，本次未构建或重新部署。
16:56 快照为新会话 WAITING_INITIAL_POSE、覆盖 IDLE/无计划；需操作员按真实位置重新
设置初值，不能复用上次。新监测会话累计 5446 条最终指令、双轮各 5544 条全零。
助手未发送初值、目标或非零速度，不自动恢复旧任务。不要在收尾撤销此次授权或按下方
历史记录恢复 false。后台监测已恢复于 `validation/coverage_live_20260908/20260908_165422/`。
配置备份、运行证据和范围见 `MOTION_AUTHORIZATION_20260908.md`。

2026-09-08 16:36 最新：用户要求停止正在运行的 GNSS 版、保存其进度，再启动本目录。
GNSS 版已通过其统一入口完整停机（退出 0），源码与文档保存到其原本地分支，提交
`9603e23`，工作树干净、未推送；私有配置和运行资产仍留本地。
本目录仍为 `feature/litter-perception-optimization-20260908`，统一入口带
`map_20260829_221335_gimp_cleaned` 启动退出 0，严格 runtime 检查通过；候选
active/MainPID=880803，Qt 地图 READY（1311x670、0.10 m）。J6M 与 MID360 网络正常，
FCOS 筛选状态及 CenterPoint 观察状态持续更新。本次未重新构建或部署，导航 J6M current
仍 `20260907_214928`，GNSS 独立 current 仍 `20260908_143728`。
16:35:43 起约 20 秒观测：990 条最终指令、左右轮 809/781 条反馈全零，覆盖 inactive；
定位全部 WAITING_INITIAL_POSE，需操作员在本次 Qt 按真实位置设置初值，不能复用旧值。
两运动门保持 false，未创建授权、发送初值、目标或非零速度；程序启动不等于实车移动验收。
证据 `validation/start_navigation_20260908_163602_runtime.json`。此条取代下方停止交付状态。

2026-09-08 垃圾误框优化候选：当前本地分支为
`feature/litter-perception-optimization-20260908`，从导航验收提交 `99e8ac9` 分出。
本轮用户要求本地保存、次日亲自启动验收；不启动实车、不部署 J6M、不改变运动配置。
AGX FCOS RGB-D 后处理新增类别无关的地面/前景几何及连续确认，Qt 默认显示筛选结果，
保留橙色不确定框，并可切换全部原始框。原始 `/perception/fcos/objects` 保留，新增候选与
逐框审计 topic 全部仅观察；没有迁移垃圾专用权重或接入自动清扫。
J6M 只读确认 current 仍 `20260907_214928`；原导航分支及其他工作树保留原提交。
当前目录会留在新分支，本机产物供此次验收使用；停止状态切回旧分支后必须重新构建，
不能让旧源码与新 Qt 产物混用。原因、验证与启动/对照步骤见
`docs/LITTER_PERCEPTION_OPTIMIZATION_20260908.md`。下方为此前导航交接历史。

本日收工保存：用户要求将当前全部进度保存到 Git 分支，供明日验收；当前分支为
`feature/navigation-optimization-20260907`。验收流程与证据归档说明见
`docs/ACCEPTANCE_HANDOFF_20260908.md`。此保存操作不启动程序、不改变现场运动设置。

2026-09-07 22:46 仿真验证最新：按用户要求，首入口修复已完成隔离 ROS 场景验证，15 项
集成检查通过。独立网络/PID namespace 只含 lo；运行真实 move_base、Navfn、TEB 插件、
覆盖管理器和导航所有权桥，用合成地图/TF/状态输入。旧 release 20260907_212100 的
管理器生成 307 点后约 7 ms 被空消息覆盖，晚订阅者为 0 点；修复版连续 3 次保留
307 点，绕墙场景保留 462 点/23.272 m。取消、换图、新批次替换、规划中取消和 Navfn
封闭无路检查通过，0 个 move_base/Hybrid goal、没有 cmd_vel 消息。仿真进程已全部结束。
本轮新增仿真工具和原因报告，未改业务代码、未重新部署或启动实车。候选 current 仍为
20260907_214928；用户主动断开底盘及雷达供电，实车服务继续停止。此结果不等于 Qt/Ogre
实际渲染、TEB 行驶、J6M Hybrid CPU 或实车验收。详见 `FIRST_ENTRY_SIMULATION_20260907.md`。

本轮随后现场确认：用户已主动断开小车底盘供电，雷达因此无电，要求先汇报工作进度。
这解释了下述 MID360 无载波，不能继续误报为待查网线故障。停止恢复启动和待连接的监控器；
当前程序保持停止，修复已部署但实机回归未完成。待用户恢复供电并继续实验后再统一启动。

2026-09-07 22:08 最新：用户覆盖实验复现首入口预览仍为空。批次因主运动门 false
失败时，`_record_batch_region_result` 先清掉路径和 plan_map_digest，导致后续 finalizer
保留逻辑失效，上一轮修复未闭环。本轮已在两级清理中统一保留判定，预览独立记录地图摘要
和批次令牌；取消、跳过、执行过、地图变化和旧批次均不保留。先复现再修复的回归通过；
206 项针对性测试、AGX Release 构建、静态检查、J6M 原生部署及板端静态检查通过。
候选 current=`20260907_214928`，板端管理器与本地 SHA256 一致。
完整双机栈已统一停净，但带原静态地图恢复启动退出 1：MID360 网卡
`50:54:7B:E3:C9:10`（本次 eth0）无物理载波，192.168.1.112 不通；J6M 双向通信正常。
当前原版/候选均 inactive、MainPID=0，J6M 11311 无监听、候选 PID 记录空。已请求现场
检查雷达供电与网线；不要称程序已恢复。链路恢复后完整冷启动，再由操作员给真实新初值。
两个运动门仍 false，助手未发送初值、目标或非零速度。21:39:44–21:44:37 实验快照最终
命令 14149 条、左右轮 14625/14622 条全零；没有 Hybrid action，CPU 仅为空闲基线。
另捕获 7 条 VCU ControlTimeout 日志，后续 60 秒未复现，根因未定，不能称无故障。
详见 `COVERAGE_CPU_EXPERIMENT_20260907.md` 与 `validation/coverage_live_20260907/`。

2026-09-07 21:27 首线入场预览修复最新：用户要求修复“当前位置到第一条清扫线入口没有
规划路径”。根因是旧实现只在运动安全预检通过后提交首个 move_base 目标，主运动门为 false
时预检提前拒绝，因此 Navfn 从未运行，Qt 也没有独立的真实入场路径 topic。候选现增加
`/coverage/first_entry_path`：覆盖几何和实时位姿确定后，通过插件只读
`/move_base/CoverageGlobalPlanner/make_navfn_plan` 查询 Navfn，校验 map 坐标及首尾位置，
Qt 以深蓝色常显；执行前失败时保留供检查，新任务、地图变化或取消会清空。该服务不发送
action 目标。插件内所有 Navfn 调用现由同一互斥锁串行，避免预览、move_base 规划和 Hybrid
拓扑查询并发访问同一 NavfnROS 实例。AGX Release 构建、204 项针对性测试、283 项汇总检查、
J6M ARM64 原生部署和板端静态健康均通过；J6M 候选 release 为 `20260907_212100`。统一入口
带原静态地图冷启动返回 0，服务 active/MainPID=2724377，Qt PID=2731384，地图 READY。
当前新会话为 WAITING_INITIAL_POSE；move_base 插件及其预览服务会在操作员按真实位置设置
初值后初始化，尚缺同一区域的真实首入口路径回归。不要复用旧初值。`MOTION_ENABLED=false`、
`FOD_MOTION_ENABLED=false`、候选授权标记不存在，10 条最终速度全零；助手未发送初值、目标
或非零速度。详见 `COVERAGE_CPU_EXPERIMENT_20260907.md`。

2026-09-07 Qt 闪退修复最新：用户已授权修复，已在本候选完成实现、构建与完整冷启动。
实际 GUI 回归先复现全局 AsyncSpinner 抢走 RViz GUI 队列回调；已改私有业务队列。
真实 Ogre 压测又复现删除后第二次建窗的纹理错误/SIGSEGV，现 ROS master 恢复仅重置
显示缓存并重新注册本进程 ROS 端点，保留同一原生窗口与 manager。ZED 项目启动入口
同时关闭位置跟踪和会隐式开启跟踪的深度稳定，QUALITY RGB-D 保留。283 项汇总测试、
1000 次实际页签切换与 5 次真实渲染重连均通过，未改故障级联停机或运动安全策略。
共享 robot_bringup 已随 J6M 原生 release `20260907_191248` 发布，板端静态健康通过。
统一入口带原静态地图启动与严格 runtime 均返回 0；候选 active/MainPID=2161491，
Qt PID=2169173、地图 READY（1311x670、0.10 m），ZED PID=2167341、诊断跟踪 INACTIVE。
19:16:13 起 60 秒观测 faults=[]，2907 条最终速度及左右轮反馈全零。当前新会话仍
WAITING_INITIAL_POSE，需要操作员按真实位置设置初值；不要复用旧初值。两个运动门
保持 false，候选授权标记仍不存在，助手未发真实初值、目标或非零速度。麦克风仍未枚举。
原工作区未改，CenterPoint 仍只观察。详见 `QT_CRASH_FIX_20260907.md`，短时通过不等于
小时级老化、ToDesk 热重启/显示热插拔或实车移动验收。

2026-09-07 17:48 最新：用户准备继续实验时 Qt 消失。只读日志确认不是 Qt/Ogre 自身断言：
ZED 先报告位置跟踪发散并重置里程计，随后必需节点 `/zed2/zed_node` 以 `-11`（SIGSEGV）退出；
其 roslaunch 关闭了视觉链，UI 伴随进程也随生命周期退出。已按统一入口带原静态地图做完整冷重启，
不是单独拉起 Qt；命令退出码 0，服务 active/MainPID=1667551，195 项检查和严格 runtime 检查
均通过，Qt 地图 `READY`（1311x670、0.10 m），ZED、正式检测、双 BPU 感知、导航与覆盖节点
均在线。新会话当前 `WAITING_INITIAL_POSE`，须由操作员按真实位置重新设置初值；不要复用旧会话
初值。`MOTION_ENABLED=false`、`FOD_MOTION_ENABLED=false`，watchdog inactive，10 条最终
`/cmd_vel` 样本全零。助手未发送初值、目标或非零速度。J6M `current` 仍为
`20260907_170157`，本轮没有重新构建或部署。

2026-09-07 17:10 最新：用户要求打开本目录的静态地图完整功能 Qt；MID360 物理链路恢复后，
已修复独立候选遗漏的 BPU 私有路径迁移和 `live_protocol.py` 运行依赖。旧候选遗留 BPU worker
仅按其 `service_manager.py` 的 PID/启动身份记录精确停止；旧工作区源码未修改。AGX 全量 Release
构建、BPU 包 21 项测试、195 项静态检查、J6M 原生部署及板端静态健康检查通过；J6M `current`
现为 release `20260907_170157`。候选统一入口带
`map_20260829_221335_gimp_cleaned` 启动返回 0，服务 active/MainPID=1443773，Qt 地图
`READY`（1311x670、0.10 m），严格 runtime 健康检查通过；FCOS BPU 结果约 7--10 Hz、
CenterPoint 约 5 Hz。当前是本次冷启动的 `WAITING_INITIAL_POSE`，必须由操作员按车辆真实位置
设置初值；不要复用历史初值。`MOTION_ENABLED=false`、`FOD_MOTION_ENABLED=false`、候选运动
授权标记仍不存在，10 条最终 `/cmd_vel` 样本全零；助手未发送初值、目标或非零速度。当前未枚举
实体麦克风，Qt/AI 节点在线但语音采集不可用。CenterPoint 仍仅候选观察，不接入导航控制。

2026-09-07 最新：本目录是独立工作树
`/home/slam/robot_j6m_ws_navigation_20260907`，分支
`feature/navigation-optimization-20260907`。开工时完整保留了
`robot_j6m_ws_optimized_20260905` 的 tracked/untracked 源码修改，并补齐当前地图、私有配置、
ASR 与 CLIP 运行资产；原工作区未清理、重置或修改。覆盖转场 Hybrid A* 已改为可取消 action，
每层两路并行搜索，按 6x6 m、10x10 m、全图逐级回退，滚动/恢复总预算 5 s。AGX 全量 Release
编译通过；覆盖包 187 项测试、全局汇总 195 项和隔离生命周期 10 项均零失败。J6M 已在独立
ARM64 chroot 原生构建并部署 release `20260907_141331`，其独立 `current` 已通过静态健康检查。
部署后原/新导航均停止，11311 无监听，`MOTION_ENABLED=false`、`FOD_MOTION_ENABLED=false`，
没有复制运动授权标记、发送目标、发送非零速度或做实车移动测试。详见
`NAVIGATION_OPTIMIZATION_20260907.md`；一键启停以 README 顶部命令为准。

2026-09-06 19:36 最新：已修复已知地图 localizer 在人工初值附近被 5 m 粗 ICP 拉入
重复走廊错误极值并持续 LOST 的问题；改为 0.50 m 局部精 ICP 优先，原粗到精路径仅作
质量门失败后的回退。J6M current 已部署为 20260906_190656，实机进程和运行参数归属已
核对。操作员在冷启动后重新设置真实初值，当前 LOCALIZED、Qt 地图 READY，无活动目标，
最终指令与双轮反馈为零。固定同一人工初值完成 5 个完整组、每组 12 次重定位，5/5 组
均满足两轴绝对偏差 P75 <= 0.05 m。按追加试验前固定的最差轴最小规则，第4组最佳：
X/Y P75=0.01442/0.02330 m；全部60次合并 P75=0.01289/0.03592 m。该结果只证明
重复定位一致性，没有外部真值，不能写成绝对地图坐标精度。操作员说明此前压力试验期间
有人走动，那两组数据不纳入完整组；另有一次旧24秒窗口内中止尝试，也未拼接进完整组。
详见 `FAST_LIO_REPEATABILITY_20260906.md`。本轮未发送导航目标或非零速度，主运动门
true、FOD=false 和既有授权标记保持不变。

2026-09-06 17:12 Qt崩溃后重启最新：用户要求再次实验，已通过候选统一入口带原静态地图
完整冷重启，退出码0、997项检查及runtime健康检查通过。候选服务active/MainPID=1261687，
Qt PID=1266732且未再出现Ogre断言，原版inactive；J6M进程仍来自release
20260906_152402。地图READY，操作员已在新会话设置真实初值，最新LOCALIZED，overlap=0.9846、
RMSE=0.1786、inliers=4339；不要再要求重复本次初值。主运动true、FOD=false、1.60上限和
已有授权保留。本轮用户在Qt先发起28.00 m²批次任务；因其与初值提交时序交叠，助手只调用
`/coverage/set_paused=true`作短暂停车核对，确认指令/轮速归零。随后操作员从Qt新建了不同的
61.49 m²计划9f6498e3，非旧任务倒退；17:12实测其TRANSITING、5/6段、进度66.21%，车辆
正在执行，不能沿用此前零速状态。助手未发送初值、目标或非零速度。本轮没有改业务代码、
构建或部署；第二条CenterPoint仍为候选观察，未接入正式导航控制。详见
FULL_PROJECT_START_20260906.md 的17:12追加记录。

2026-09-06 16:34 完整重启最新：用户暂停第二条链路开发后，单独要求重启整个程序。
已通过候选统一 restart 入口带原静态地图完整冷重启，退出码0、运行态检查通过。
候选 active/MainPID=1131832，Qt PID=1136854，原版 inactive；原生双模型 BPU 新PID=46646，
J6M current 仍20260906_152402。现场已在新会话设置初值，最新 LOCALIZED，overlap=0.9998、
RMSE=0.1704、inliers=4462；不要再次要求本次已完成的初值。地图READY，20秒最终指令与两轮
反馈全零、faults=[]、末次无导航目标。主运动true、FOD=false、1.60上限和已有授权保留。
本次场景FCOS RGB-D约13.10 Hz、CenterPoint约4.99 Hz；这不是此前多框瓶颈的修复或性能保证。
第二条导航接入及Qt三维框开发仍暂停，CenterPoint仍候选观察、检测为0框。本轮未改业务代码、
构建或部署，未由助手发送初值/目标/非零速度。详见 FULL_PROJECT_START_20260906.md 的重启追加记录。

2026-09-06 15:53 完整启动最新：用户明确要求启动完整项目，并确认MID360已接线供电；
链路已恢复，经候选统一入口带原静态地图启动成功。候选服务active，MainPID=919104，
Qt PID=927465，原版inactive，J6M current仍20260906_152402。地图READY，当前本次冷启动
仍WAITING_INITIAL_POSE，未由助手发送初值/目标/非零速度。20秒最终指令/轮速全零，faults=[]。
主运动运行态true、上限1.60、FOD=false，已有授权保留。FCOS RGB-D、CenterPoint和原正式后端
均运行，J6M原生BPU服务PID=10033；真实MID360去畸变点云约10 Hz、CenterPoint约5 Hz。
全栈多框场景下FCOS有效深度输出只有约1.7–2.4 Hz，源帧龄接近0.35 s导致大量过期丢弃；
不能用下方独立测试10–14 Hz代表当前完整项目性能。CenterPoint仍仅候选观察，精度未验收。
本次只启动与被动检查，没有改业务代码/配置、构建或部署。项目保持运行，详见
FULL_PROJECT_START_20260906.md。本条取代下方“网口未接/全部停止”的历史交付状态。

2026-09-06 双感知接入最新：用户已确认 ZED 左目相对 MID360 前0.42 m、右0.14 m、等高，
光轴水平向下41°，无偏航/侧倾。先完成 GitHub 修改前备份分支和标签（e0cbf76），
本地 runtime/backups/before_dual_perception_20260906 保留独立解压副本、归档和 bundle；
2531个文件校验一致。已部署新 J6M ROS current=20260906_152402，新增 FCOS RGB-D 与
CenterPoint ROS 包、独立双模型常驻服务。候选 BPU_PERCEPTION_ENABLED=true，随下次正常
UI 启动伴随链路。主运动 true、FOD=false、1.60上限和已有授权标记保留。
真实 QUALITY 深度+Qt+合成 CenterPoint 并行实测 FCOS约10–14 Hz；997项测试通过。
MID360现场网口无载波、不可达，真实点云验收未完成，不能把263帧合成ROS数据写成MID360实测。
CenterPoint仅候选观察；发现旧TEB自定义障碍物保留旧帧及TF失败单位变换问题，本版明确拒绝
开启学习型障碍物控制入口。COCO/nuScenes不是五材质垃圾模型，正式后端未替换，未验收GPU节省。
本轮没有启动完整导航、发送初值/目标/速度；最后相机、Qt、远端测试节点和私有BPU服务均退出，
原版/候选导航服务均inactive，无当前运行态LOCALIZED/watchdog结论。详见 DUAL_PERCEPTION_20260906.md。
此记录优先于下方历史存活状态，不自动重启导航，也不删除或重新索取已完成的历史主运动授权。

2026-09-06 12:39 最新：本轮 FCOS 性能优化已部署到 J6M 私有实验，候选 Qt 已构建。
旧桥 0.5 Hz 改为默认上限 30 Hz、模型常驻；独立 15 Hz 相机实测 14.90 Hz，
30 Hz RGB 相机实测 28.22 Hz、结果源帧年龄均值 84.57 ms。正常导航相机仍为 15 Hz，
不能把独立 depth=NONE 测试写成完整导航性能验收。详见 `FCOS_PERFORMANCE_20260906.md`。
本轮进入时两导航服务已 inactive、J6M 刚重启，旧 BPU 已停止；仅启动隔离相机/Qt 测试，
现测试全部正常退出，两导航服务仍 inactive，BPU ratio=0。没有启动导航、发送初值/目标/
非零速度或恢复旧目标。保留主运动配置 true、FOD=false、1.60 上限和既有授权标记；
没有当前运行态 watchdog/LOCALIZED 结论。候选 J6M current 仍为 20260905_160700。
J6M 墙钟重启后回到 2025-06-26，后续完整启动使用现有同步流程；本轮测量不依赖板端墙钟。
下方“主链/BPU 存活”是此前会话历史，不能据其自动恢复导航或要求重复本次未启动会话的初值。

本轮后续最新：已收到现场初始位姿，实测 LOCALIZED（overlap=0.9994、RMSE=0.1732、
inliers=5156）。主运动门仍 true、BPU tmux 存活；不要再要求重复设置本次已经完成的初值。
助手未发送任何目标或非零速度；实际移动导航/高速制动仍未由助手验收。

2026-09-06 00:13 最新：主运动授权已完成统一冷重启并实际生效，watchdog motion_enabled=true、
最终线速上限 1.60、超时 0.25 秒，FOD=false。完整 runtime 返回 0，原版 inactive。
候选服务 MainPID=577140，Qt PID=584969，BPU 持续会话 qt_20260906_001122_676676。
10 秒检查最终指令/轮速全零、无保留目标；现为 WAITING_INITIAL_POSE，必须由操作员在
新 Qt 重新标真实位姿。没有自动发目标/恢复旧目标/助手实车移动测试。用户要求删除安全逻辑，
未删除任何避障、定位门、急停或失联保护；已落实其主运动授权诉求。
现场封闭净空/人员清场/实体急停可用已由用户明确确认，不再重复此前不等价的遥控状态位要求。
当前交付状态不再是 false，后续不得把下方历史静止阶段误当现状。详见
`MOTION_AUTHORIZATION_20260906.md`，该记录包含实测证据、诊断探针误报修正及未验证场景。

2026-09-06 00:04：用户再次明确要求开启主运动授权，并已回复确认测试区封闭净空、
人员远离车辆且实体急停有效；这是 README“安全启用运动”中的封闭测试区路径，
没有声称车辆架空。此前仅凭 gamepad_emergency=false 判断遥控停车不可用不成立，
不要再让用户重复该不等价按键检查。只开启主运动门，不开启 FOD、不恢复旧目标、不发非零速度。
00:02:33 起 12 秒预检定位全部 LOCALIZED，最终指令和两轮全零、归属唯一、faults=[]。
已通过现有授权入口生成候选专属 motion_authorized.ok，config 主门改 true、最终线速
上限由 1.70 收紧至用户上限 1.60；NAV 默认 0.80 和 FOD=false 未改。正在统一带原地图
冷重启使参数生效；本条只记录配置和授权，不能据此声称运行态已经 true 或实车导航已验收。
原始配置备份 validation/motion_enable_config_before_20260906.env。保留全部安全保护。

23:45 最新：用户已明确确认在测试区、遥控器停车，要求最高 1.6 m/s；不要再将
测试区域、速度要求和停车方式写成未提供。尚未取得遥控停车键触发的实测反馈，
也没有完成当前现场的制动/失联停车验证或架空条件确认，不能虚构授权标记。
本轮只在验证 candidate master 归属后取消活动 move_base 目标并设置 navigation_pause=true，
服务返回 `move_base goal canceled and retained`（保留的目标不可未经确认恢复执行）。
没有创建 motion_authorized.ok、没有修改速度配置、没有删除看门狗、没有改动两个 false
运动门、没有发送非零速度或目标。23:43:55 起 25 秒只读检查：500 次定位均 LOCALIZED，
MID360/IMU/LD19/融合 scan/ZED 持续更新，1232 条最终指令和两轮反馈全零，faults=[]；
证据 `validation/motion_preflight_20260905_2344.json`。另 25 秒急停断言订阅未收到任一
急停字段 true（timeout 124），这不证明急停故障，也不证明其有效，需现场按键配合。
ControllerMonitor 未更新不单独判故障：源码明确其为固件可选广播，四项必需 CAN 状态
仍新鲜。候选导航/Qt 保持运行、原版 inactive；BPU 独立 tmux 同一会话已达 639 秒/312 帧。

23:35 最新：用户要求启动车辆测试，并提出删除看门狗/设置 true。尚缺测试区域、
最高速度和实体急停确认；未删除看门狗、未改变两个运动门。实时定位 LOCALIZED，
已有活动导航目标，上游曾请求约 0.70 m/s，最终 watchdog 因 motion=false 输出零。
不得未经现场条件确认直接放行旧目标。BPU 旧桥 361402 退出码 137，无正常退出记录，
不能确定强制终止来源；非十分钟到期。已在隔离环境中启动独立 tmux 后台会话恢复，
私有 socket=`runtime/run/bpu_preview.tmux.sock`，session=`j6m-bpu-preview`；
当前 BPU 会话 `qt_20260905_233426_560948`，不依赖本轮临时终端。没有修改系统服务。
停止仍用实验 `start_qt_bridge.sh --stop`，不要删除私有 socket 或杀未知进程。

23:21 最新：用户再次要求关闭当前 Qt 后带静态地图重启，已统一完整冷重启并恢复持续 BPU。
地图仍为 `map_20260829_221335_gimp_cleaned`，Qt 地图 READY、实际框图更新；
20 秒静止检查命令/轮速全零，等待新的初始位姿，两个运动门 false，原版 inactive。
当前运行会话和证据见 `STATIC_QT_RESTART_20260905.md`；本轮没有代码或导航 release 变更。

22:42 最新：用户明确要求 BPU 一直运行，不要十分钟演示。已查明旧桥 `time_limit`
正常退出，改为导航伴随无参数默认持续模式，同时处理板端 660 秒截止；保留超时、
帧龄、限频、资源余量和独占保护。当前持续桥运行，同一进程已实测超过 696 秒/340 帧，
跨过两处截止，55 秒静止检查零速/无故障，详见
`CONTINUOUS_BPU_20260905.md`。下方 600 秒描述只适用于显式限时演示。
没有重启完整导航或切换正式后端；原版仍停止、两个运动门 false。
只写候选/私有实验，无系统服务变更。相机朝向/局部位姿较 22:06 变化，已询问现场
是否人工挪动；最近两段检查输出/轮速均零，不据此宣称全程无移动。
用户随后回复“是有变化”，记录现场变化，不解释为允许发送运动目标。

22:08 最新接续：用户后续明确要求“你帮我启动”，已授权保持静止的完整导航启动，
不是运动授权。21:44 的完整栈和 21:50 的 BPU 伴随运行均完成零速短测；
最新又要求综合页直接显示 BPU，因此仅修改候选 Qt 的综合页显示源，构建和 Qt 测试通过，
已统一停止旧实例、冷启动新 Qt 并确认综合页实际 BPU 框图。22:06 起 20 秒实测速度命令/
轮速全零，地图 READY、等待初始位姿；候选导航运行，原版 inactive。实验桥约 22:16 到期。
实际最新状态、证据和伴随桥接入口以
`FULL_NAV_BPU_OVERVIEW_20260905.md` 及 `validation/overview_bpu_*` 为准。
这条更新取代下方“全部停止/不得自动重启”的历史交付状态；仍不授权运动、猜测初始位姿
或放开两个 false 运动门。18:22 的轮速脉冲根因、全局定位稳定性仍未查明。
FCOS 仅显示，未替代正式 YOLO/五材质后端，未验证 GPU 节省量；BPU 伴随预览最长 600 秒。

21:16 最新补充：用户要求 BPU 与导航 Qt 一起显示。候选 Qt 新增独立预览页，
通过私有相机 master 的真实显示/隐藏停算/恢复/桥接停止留图验证，135 帧 BPU 结果。
当前相机、Qt、桥接和 BPU worker 均停止；两个完整导航栈仍停止。源码/Qt 本机构建已更新，
正式后端和 J6M 导航 release 未改。详见 `experiments/j6m_bpu_20260905/QT_PREVIEW_RESULTS.md`。
正常导航并行运行、原模型 BPU 量化与 GPU 节省量未验收，不自动恢复运动或完整栈。
开工时主机资源未饱和；用户反馈卡顿来源尚未确认，不得擅自重启 ToDesk/修改系统服务。

本副本为 `/home/slam/robot_j6m_ws_optimized_20260905`，当前交付状态见
`OPTIMIZATION_REPORT.md`。下方从原项目继承的历史描述不授权改动原目录。
所有修改、日志和构建仅在副本及 J6M `/map/robot_j6m_optimized_20260905` 中进行；
本机运行统一经 `scripts/optimized.sh` 隔离入口。不得为消除权限错误解除只读隔离。
原版与候选版不能并行控制底盘。运动区域、速度和急停尚待用户确认，不能复制旧运动授权标记。
不得把回放、单元测试或相机静态测试写成实车导航验收。
用户最新明确要求“不要移动，可以启动导航，MID360 已启动”。16:59 已通过隔离入口启动
候选完整栈，双运动放行 false、地图 READY；原版 inactive。17:08:57 起 Qt 操作员
已提交初始位姿，costmap 开始发布。17:11 能进入 LOCALIZED，但 30 秒窗口仍有
DEGRADED/ALIGNING；RMSE 接近 0.35 m 门限，不能宣称定位稳定。详情及实测 JSON 见报告。
18:22 后状态更新：静止续测检测到 4 次左轮 ±0.01237 m/s 反馈，命令均为零，
已通过统一入口停止双机栈；原版也停止。相机画面有近距离白色遮挡、深度有效比例低。
在现场确认车辆静止、轮速脉冲来源与相机遮挡之前，不得自动重启。
新增相机内参别名修复已本机构建并通过 949 项测试，但未做修复后实机启动，J6M 发布未变。
最新状态和证据见 `STATIONARY_FOLLOWUP_20260905.md`。不得猜测初始位姿、发送目标或恢复运动放行。
用户随后确认“完全静止”，但轮速反馈来源和相机遮挡未查清，不自动重启完整栈。
用户已授权把神经网络推理迁至 J6M BPU、释放 NVIDIA GPU；ZED SDK/深度仍留 NVIDIA。
19:27 BPU 实验阶段结果见 `experiments/j6m_bpu_20260905/RESULTS.md`：
参考 FCOS 实机离线运行成功，原模型三份 ONNX 导出及 30 项浮点对照通过；
没有生产切换、实时跨机适配或 GPU A/B，缺 x86 OpenExplorer 量化编译环境。
实验只写独立实验目录，原/候选导航均停止，默认后端和两端导航 release 未变。

# 原项目继承的工作约束

本文件适用于 `/home/slam/robot_j6m_ws` 整个目录树。进入子目录工作时也必须遵守。

## 信息源与优先级

开始任何修改前，至少阅读：

1. 本文件；
2. `README.md`；
3. 与任务有关时再读 `docs/ARCHITECTURE.md`、`docs/HANDOFF.md` 和对应脚本。

`/home/slam/AGENTS.md` 要求读取的全局交接文档记录的是更早期的
`/home/slam/robot_ws` 迁移状态，其中旧网络拓扑、旧设备归属和“尚未完成”结论可能
已经过时。发生冲突时，本项目当前的 `AGENTS.md`、`README.md`、
`config/dual_host.env`、实际脚本和实时只读检查优先。

本项目是室内 J6M 双机版本；`/home/slam/robot_ws` 继续承担机场 GPS 模式。不要用
旧工作区的一体化脚本启动本项目，也不要顺手修改、同步或清理旧工作区。

## 源码和工作区保护

- 工作树可能包含用户已有的 tracked、untracked 和子模块修改。先运行
  `git status --short`，只改任务直接涉及的文件，保留所有无关变化。
- 未经明确要求，不得执行 `git reset`、`git checkout --`、`git clean`、提交、推送、
  删除地图/rosbag/日志/发布版本或重写用户配置。
- 不得刷写 J6M 的 ACORE、MCU、boot、system、整盘镜像或机器人固件。
- 不要把 `/home/slam/robot_ws` 或 J6M 上的无 Git 源码副本当作本项目权威源码；权威
  开发目录是 `/home/slam/robot_j6m_ws`。
- 不要为了抢占串口或 ROS 节点而使用宽泛的 `pkill`/`killall`。项目脚本只停止具有
  PID、运行令牌或严格工作区来源证据的进程；无法证明归属时应报告并停止操作。

## 双机职责和 ROS 拓扑

NVIDIA 本机负责：

- MID360 物理网口驱动；
- USB-CAN/M2、前后 LD19；
- ZED、CUDA、YOLO11、Qt/RViz；
- `/cmd_vel` 最终看门狗。

J6M 负责：

- ROS master；
- Livox topic relay、FAST-LIO、已知地图 ICP 定位；
- MID360/LD19 避障融合、map_server、move_base + TEB；
- FOD 安全仲裁。

两端是两个独立进程环境，但加入同一 ROS1 图：

```text
J6M:    ROS_MASTER_URI=http://192.168.10.100:11311
        ROS_IP=192.168.10.100
NVIDIA: ROS_MASTER_URI=http://192.168.10.100:11311
        ROS_IP=192.168.10.50
```

不得设置 `ROS_HOSTNAME`。ROS1 节点通信使用动态 TCP 端口，两端必须双向可达，不能
只验证 11311。不要默认跨机发送 ZED 未压缩图像、深度图或完整视觉点云；跨机 topic
应维持现有最小数据链。

节点运行位置由两端不同的启动入口决定，不是由 ROS 自动调度：

- NVIDIA：`scripts/nvidia_gateway.sh` / `nvidia_gateway.launch`；
- J6M：远程 `deploy/j6m/start.sh` 最终执行已安装的 `j6m_stack.sh` 和
  `j6m_fastlio_navigation.launch`；
- `scripts/start_dual_host.sh` 通过 SSH 启动 J6M，再启动 NVIDIA 端，并由用户级
  `autolabor-dual-host.service` 托管完整进程树。

## 本机编译与 J6M 部署是两套产物

严禁假定本机 `devel` 会自动出现在 J6M。

### NVIDIA 本机产物

`./scripts/build_workspace.sh` 在 NVIDIA 本机执行 `catkin_make`，产物位于本项目的
`build/` 和 `devel/`。`scripts/setup_env.sh` 加载本机 `devel/setup.bash`，因此本机
节点使用本机产物。

### J6M 产物

`./scripts/deploy_j6m.sh` 执行另一条独立部署链：

1. 通过 `rsync` 只发送选定源码，明确排除本机 `build`、`devel`、`install`；
2. 通过 SSH 在 J6M 的 Ubuntu 20.04 ARM64 chroot 内原生执行
   `catkin_make install`；
3. 生成 `/map/autolabor_runtime/rootfs/opt/autolabor/dual_host/releases/<时间戳>/install`；
4. 完成 `rospack`、共享库和 launch 检查后，原子切换
   `/opt/autolabor/dual_host/current` 符号链接；
5. J6M 启动时依次加载 `/opt/ros/noetic`、基础
   `/opt/autolabor/ros/install` 和项目版本 `/opt/autolabor/dual_host/current`。

不要复制 NVIDIA 的 `devel` 或本机 ELF 到 J6M，也不要让 J6M 直接运行源码目录中的
未安装脚本。J6M 使用版本化 catkin install 空间，回滚只允许在停止主链后通过
J6M 上的 `/map/autolabor_runtime/dual_host/bin/rollback.sh` 切换 `current`。

当前 `deploy_j6m.sh` 只同步并编译其 `paths` 和
`CATKIN_WHITELIST_PACKAGES` 中的包，主要包括：

```text
conventional
teb_local_planner
fast_lio
fast_lio_localization
robot_bringup
autolabor_dual_lidar
autolabor_fod_control
autolabor_dual_host
```

`livox_ros_driver2` 等当前来自 J6M 基础
`/opt/autolabor/ros/install`。若修改了不在部署白名单中的包，不得声称普通
`deploy_j6m.sh` 已让修改在 J6M 生效；应先核对依赖，再明确扩展同步路径和白名单，
或按用户授权更新基础 install。自定义消息有变化时必须保证两端消息定义和 MD5 一致。

### 修改后的选择

- 只影响 NVIDIA 节点：本机重新构建、相关测试、完整冷重启；通常无需部署 J6M。
- 影响 J6M 节点、J6M launch/config 或两端共享包：停止双机栈，本机构建和静态检查，
  执行 `deploy_j6m.sh`，同步时间，再完整冷启动。
- 同一个包在两端都有节点：本机 `devel` 和 J6M 版本化 `install` 都必须更新。
- 静态地图不是程序发布物；使用现有 `sync_static_map.sh` 或带 `--map-set` 的一键启动
  同步，不要塞进程序 release。

推荐发布流程均在 NVIDIA 执行：

```bash
./scripts/start_dual_host.sh --stop
./scripts/build_workspace.sh
./scripts/health_check.sh --static
./scripts/deploy_j6m.sh
./scripts/sync_j6m_time.sh
```

部署属于外部状态修改；若用户只要求解释、审查或诊断，不要擅自部署。

## 网络与设备身份

当前固定拓扑：

```text
MID360 192.168.1.112
  ↕
NVIDIA WCH USB Ethernet 192.168.1.50

J6M eth0 192.168.10.100
  ↕ 交换机
NVIDIA ASIX USB Ethernet 192.168.10.50

NVIDIA wlan0：互联网默认路由
```

NVIDIA USB 网卡的 `eth0/eth1/eth2` 名称会在重启后变化，绝不能把接口名当作硬件身份：

```text
6C:1F:F7:C4:96:B8  ASIX -> 交换机/J6M
50:54:7B:E3:C9:10  WCH  -> MID360
```

- 使用 `scripts/load_config.sh` 的硬件身份解析结果；永久 MAC 未命中时，只允许用
  `config/dual_host.env` 中同时配置且唯一匹配的 USB VID:PID + serial 兜底。不得仅凭
  VID:PID、驱动名或现存 `ethN` 自动认领网卡。
- 正常启动会在任何 J6M 远程停机前调用 `scripts/network_prepare.sh`，恢复
  NetworkManager 托管、修正 profile、等待载波/地址/两端可达；不要把这个顺序改回
  “先远程 stop，后修网络”。同步停机后还必须再次复检网络。
- NetworkManager 持久 profile 应绑定永久 MAC、`connection.autoconnect=yes`，并让
  `connection.interface-name` 保持为空。空接口名是预期状态，不要“修复”为某个
  易变的 `ethN`；激活时可以临时传入当前 `ifname`。
- 两个机器人有线接口必须位于不同 `/24`，且不得接管 Wi-Fi 默认路由。
- J6M 固定地址由厂商硬件持久配置 `hrut_ipfull` 保存；不要依赖易失 overlay 中的
  `/etc` 网络文件，也不要未经确认删除 J6M 默认路由。
- `scripts/network_check.sh` 同时检查 J6M 和 MID360。若它失败，要逐项区分是哪条链路，
  不得把 MID360 未供电误报成 J6M 网络仍故障。

首次网络配置只在两端设备均已接线供电且用户授权时执行：

```bash
sudo ./scripts/configure_network.sh --apply
./scripts/network_check.sh
```

常用只读诊断：

```bash
ip -br address
ip route
nmcli -t -f NAME,TYPE,DEVICE connection show
./scripts/network_check.sh
```

J6M 重启后时钟可能失效；网络恢复后运行 `scripts/sync_j6m_time.sh`。不要把错误时间
引起的启动拒绝误判为编译或 ROS 故障。

## 串口规则

不要猜测 `/dev/ttyUSBn`：

- J6M 串口控制台：
  `/dev/serial/by-path/platform-3610000.xhci-usb-0:4.1.1:1.2-port0`，`921600` baud；
- CAN：`/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B400CG51-if00-port0`；
- 前后 LD19：`/dev/autolabor/lidar_front`、`/dev/autolabor/lidar_rear`，由稳定物理 USB
  路径产生；改变插口后必须重新做逐个拔插确认。

先运行 `./scripts/discover_devices.sh`，再核对 `config/dual_host.env`。出现
`IN_USE_BY_PID` 时只报告占用者或安全停止能证明属于本项目的进程，不得杀死未知进程。
使用 screen 诊断后必须退出并释放串口。

## ZED 相机就绪判定

- ZED 2 视频端 `2b03:f780` 必须以 `5000M` 或更高的 USB 3.x 速率枚举；`480M`
  是 USB 2.0 降级，不能仅凭 `2b03:f780/f781` 出现在 `lsusb` 就判定正常。
- 启动或诊断先运行 `./scripts/zed_camera_check.sh --wait 0`。`f780/f781` usbfs 必须对
  `slam` 可访问；hidraw 是可选内核接口，不得因它未生成而单独拒绝已能被 ZED SDK
  识别的相机。重启后 usbfs 若遗留为 `root:root 0600`，使用已安装的
  `autolabor-zed-coldplug.service`，首次安装入口为 `scripts/install_zed_udev.sh`。
- `/zed2/zed_node` 存活不是相机 ready。必须确认 `/fod_camera/image_raw` 和
  `/fod_camera/depth_registered` 有新鲜消息；否则检查 `log/nvidia_ui_*/vision.log`。
- 不要用可能争抢相机的 ZED Explorer/Diagnostic 作为运行栈内健康探针；确需运行时
  先通过统一入口完整停止双机栈，诊断完再完整冷启动。

## 启停、地图和运行态

正常操作只使用统一入口：

```bash
./scripts/start_dual_host.sh             # 无图 FAST-LIO 模式
./scripts/start_dual_host.sh --status
./scripts/start_dual_host.sh --restart   # 完整冷重启
./scripts/start_dual_host.sh --stop      # 同步停止并验证残留
```

- 不要只重启 `nvidia_gateway.sh`；Livox 断流而 J6M FAST-LIO 未同步重置曾导致位姿严重
  发散。修改和故障恢复优先完整冷重启。
- 手工分端启动仅用于诊断，不能替代一键脚本的地图同步、时间同步和生命周期管理。
- 静态地图模式使用 `--map-set global_maps/map_sets/latest`。切换地图模式必须冷重启。
- 静态地图冷启动不会复用历史位姿；必须由操作员根据车辆真实位置发送
  `/initialpose`，并等 `/fast_lio/localization_status` 为 `LOCALIZED`。不得猜测初值，
  也不得把 FAST-LIO 健康等同于全局定位成功。
- `map_server` 只加载二维地图；全局定位由 `fast_lio_localization` 提供
  `map -> camera_init`，本模式不使用 AMCL。
- 定位前 Qt/RViz 依靠 `operator_gui.launch` 的
  `map -> autolabor_map_display_anchor` 静态叶子识别二维地图根帧。该叶子绝不能改成
  `map -> camera_init/base_link`，也不得据此声称车辆已定位；它仅解决初始位姿前的
  地图渲染循环依赖。
- Qt 收到 `/map` 不等于内嵌 RViz 已完成渲染。静态地图启动验收还必须要求
  `/autolabor_operator_gui/map_display_status` 为 `READY`；保留 MapDisplay 自动重订阅和
  实际宽、高、分辨率校验，禁止把这项检查降级成仅检查 `/map` 有消息。
- 静态建图必须从无图模式开始，并确认 MID360、IMU 和要求的固定物理口 LD19 在线；
  普通 rosbag 录制不会自动生成地图。

日志位置：

```text
NVIDIA: /home/slam/robot_j6m_ws/log/
J6M:    /map/autolabor_runtime/logs/dual_host/
```

## 运动安全与运动门交付状态

本项目的正常交付状态为 `MOTION_ENABLED=true`。诊断、部署、停机或排障过程中可以按需
临时改为 `false`，但任务结束前必须恢复为 `true`，同步到 J6M，并核对实际运行的
`nvidia_gateway.launch` 参数也是 `motion_enabled:=true`。除非用户明确要求，禁止把
`MOTION_ENABLED=false` 作为最终状态遗留。`FOD_MOTION_ENABLED` 是独立功能门，不得因
恢复主底盘运动门而擅自联动修改。

`runtime/motion_authorized.ok` 是独立的启动安全门：用户已确认车辆架空、人员远离车轮、
实体急停可用且 CAN 端口已确认后，可以创建并保留；不得在部署、重启或任务收尾时静默
删除。若现场条件未确认或标记缺失，不得代替用户虚构确认，应先询问用户。

即使主运动门已经恢复，除非用户在当前任务中明确授权运动测试，并且现场同时满足车辆
架空、人员远离车轮、实体急停可用、CAN 端口逐个确认、速度限制不高于 `0.3 m/s`，否则：

- 不发布导航目标、非零 `/cmd_vel` 或会恢复旧目标执行的控制指令；
- 不把“启动成功”“`/cmd_vel` 非零”或“定位为 LOCALIZED”当作底盘已经安全执行；
- 诊断控制链时只允许观察、健康检查和零速验证。

只有用户明确要求撤销运动授权时，才执行：

```bash
./scripts/authorize_motion.sh --revoke
```

MID360/IMU 缺失、静态定位未完成或退化、CAN 未确认、指令过期、节点所有权异常时，
现有安全门应保持零速。修改相关代码时必须保留这些 fail-closed 行为，并为安全边界添加
或更新测试。

## J6M chroot 和持久数据

- J6M rootfs：`/map/autolabor_runtime/rootfs`，Ubuntu 20.04 ARM64 用户态，使用 J6M
  自身内核。
- `/dev`、`/proc`、`/sys`、`/run`、`/tmp` 及持久配置/地图/日志目录由脚本 bind mount。
- 不要把地图、日志、FAST-LIO PCD、ROS home 或其他运行数据写进 overlay 根目录；使用
  `/map/autolabor_runtime/{config,maps,fast_lio,ros-home,logs}` 对应持久目录。
- 不要直接修改某个历史 release。通过新部署创建新 release，失败时保持 `current`
  不变；回滚前必须先停止 J6M 主链。

## 验证和交付

根据改动风险选择验证，不能只说“应该可以”：

- Shell 修改至少运行 `bash -n` 和 `git diff --check`；
- Python/ROS 包运行对应单元测试或 rostest；
- 通用静态检查使用 `./scripts/health_check.sh --static`；
- 网络修改使用 `./scripts/health_check.sh --network` 或 `scripts/network_check.sh`，并区分
  J6M 与 MID360 的结果；
- 部署后运行 J6M 的
  `/map/autolabor_runtime/dual_host/bin/health_check.sh`；
- 主链启动后才运行 `./scripts/health_check.sh --runtime`；
- 改动两端消息、launch 或控制链时，验证节点实际运行主机、topic 发布者/订阅者、消息
  MD5、频率、时间新鲜度和双向网络；
- 未经明确要求不要为验证重启整机、部署、启动实车主链或连接运动授权。

最终交付必须说明：改了哪些文件、验证了什么、是否部署到 J6M、J6M `current` 指向
哪个 release，以及仍受哪些离线硬件或安全条件限制。不要把本机构建成功描述成远端
部署成功，也不要把静态检查描述成实机运行验收。
