#include <autolabor_operator_gui/main_window.h>
#include <autolabor_operator_gui/full_bag_panel.h>
#include <autolabor_operator_gui/pickup_notice.h>
#include <autolabor_operator_gui/platform_message_panel.h>
#include <autolabor_operator_gui/platform_task_view.h>
#include <autolabor_operator_gui/sweep_panel.h>
#include <autolabor_operator_gui/zed_camera_panel.h>

#include <hikrobot_mvs_camera/GetImagingControls.h>
#include <hikrobot_mvs_camera/SetImagingControls.h>
#include <rviz/visualization_frame.h>
#include <rviz/visualization_manager.h>
#include <tf2_ros/buffer.h>
#include <autolabor_operator_gui/overview_map.h>
#include <autolabor_operator_gui/gps_map_panel.h>
#include <autolabor_gps_keepout/KeepoutCommand.h>

#include <geometry_msgs/Twist.h>
#include <ros/master.h>
#include <ros/package.h>
#include <sensor_msgs/image_encodings.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QPainter>
#include <QCloseEvent>
#include <QDateTime>
#include <QDockWidget>
#include <QDir>
#include <QEventLoop>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QFuture>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QProcessEnvironment>
#include <QPushButton>
#include <QScrollArea>
#include <QSizePolicy>
#include <QSplitter>
#include <QStatusBar>
#include <QTabWidget>
#include <QTabBar>
#include <QTextBrowser>
#include <QPixmap>
#include <QtConcurrent/QtConcurrentRun>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace autolabor_operator_gui
{
namespace
{
constexpr double kEarthRadiusMetres = 6378137.0;
constexpr double kPi = 3.14159265358979323846;
constexpr double kFreshCameraSeconds = 1.5;
constexpr double kFreshDetectionSeconds = 1.5;
constexpr double kFreshModeSeconds = 2.0;

const char* const kCameraGetControlsService =
    "/fod_camera/driver/get_imaging_controls";
const char* const kCameraSetControlsService =
    "/fod_camera/driver/set_imaging_controls";
const char* const kImageQualityControlService =
    "/fod_image_quality_controller/set_enabled";
const char* const kFodModeService =
    "/fod_navigation_mode/set_fod_enabled";
const char* const kDirectFodModeService =
    "/fod_navigation_mode/set_direct_fod_enabled";

struct ModeStatusView
{
  QJsonObject details;
  bool valid = false;
  bool gps_paused = false;
  bool remote_paused = false;
  bool move_base_goals_allowed = false;
  bool retain_gps_route = true;
  bool direct_recovery_supported = false;
  bool direct_recovery = false;
  bool recovery_armed = false;
  bool sweep_start_requested = false;
  bool recovery_sweep_ready = false;
  bool sweep_cleanup_pending = false;
  bool fod_target_available = false;
  bool gps_fallback_enabled = false;
  QString fod_gps_reason;
  QJsonObject fod_gps_point;
  QJsonObject verification;
  double final_goal_distance_m = -1.0;
  double recovery_radius_m = 10.0;
  QString state;
  QString visual_state;
  QString reason;
  QString command_source;
  QString sweep_status;
};

QString numberOrDash(double value, int precision = 3)
{
  return std::isfinite(value) ? QString::number(value, 'f', precision) : QStringLiteral("--");
}

QString statusColor(MainWindow::Health health)
{
  switch (health)
  {
    case MainWindow::Health::Good:
      return QStringLiteral("#20b47a");
    case MainWindow::Health::Warning:
      return QStringLiteral("#e5a93d");
    case MainWindow::Health::Limited:
      return QStringLiteral("#ff9248");
    case MainWindow::Health::Bad:
      return QStringLiteral("#e45b61");
    case MainWindow::Health::Idle:
    default:
      return QStringLiteral("#778293");
  }
}

QString statusBackground(MainWindow::Health health)
{
  switch (health)
  {
    case MainWindow::Health::Good:
      return QStringLiteral("#173e36");
    case MainWindow::Health::Warning:
      return QStringLiteral("#473c27");
    case MainWindow::Health::Limited:
      return QStringLiteral("#4b3124");
    case MainWindow::Health::Bad:
      return QStringLiteral("#4a2d34");
    case MainWindow::Health::Idle:
    default:
      return QStringLiteral("#2b3442");
  }
}

QString modeDisplayName(const QString& state)
{
  if (state == QStringLiteral("GPS_ACTIVE"))
    return QStringLiteral("路径导航");
  if (state == QStringLiteral("ENTERING_FOD"))
    return QStringLiteral("正在切入视觉");
  if (state == QStringLiteral("FOD_ACTIVE"))
    return QStringLiteral("视觉控制");
  if (state == QStringLiteral("FOD_COMPLETE_STOP"))
    return QStringLiteral("回收行程完成停车");
  if (state == QStringLiteral("FOD_VERIFY"))
    return QStringLiteral("垃圾回收判定 / 倒退复查");
  if (state == QStringLiteral("ENTERING_GPS_RECOVERY"))
    return QStringLiteral("丢框转 GPS 回收");
  if (state == QStringLiteral("GPS_FOD_RECOVERY"))
    return QStringLiteral("GPS 穿越回收");
  if (state == QStringLiteral("RETURNING_GPS"))
    return QStringLiteral("正在恢复导航");
  if (state == QStringLiteral("FOD_ABORTED"))
    return QStringLiteral("视觉中止停车");
  if (state == QStringLiteral("FAULT_STOP"))
    return QStringLiteral("故障停车");
  return state.isEmpty() ? QStringLiteral("未知") : state;
}

ModeStatusView parseModeStatus(const std::string& json)
{
  ModeStatusView result;
  QJsonParseError error;
  const QJsonDocument document =
      QJsonDocument::fromJson(QByteArray::fromStdString(json), &error);
  if (error.error != QJsonParseError::NoError || !document.isObject())
    return result;
  const QJsonObject object = document.object();
  result.details = object;
  result.valid = true;
  result.gps_paused = object.value(QStringLiteral("gps_paused")).toBool(false);
  result.remote_paused = object.value(QStringLiteral("remote_paused")).toBool(false);
  result.move_base_goals_allowed =
      object.value(QStringLiteral("move_base_goals_allowed")).toBool(false);
  result.state = object.value(QStringLiteral("state")).toString();
  result.visual_state = object.value(QStringLiteral("visual_state")).toString();
  result.reason = object.value(QStringLiteral("reason")).toString();
  result.command_source = object.value(QStringLiteral("command_source")).toString();
  result.retain_gps_route = object.value(QStringLiteral("retain_gps_route")).toBool(true);
  result.direct_recovery_supported = object.value(QStringLiteral("direct_recovery_supported")).toBool(false);
  result.direct_recovery = object.value(QStringLiteral("direct_recovery")).toBool(false);
  result.recovery_armed = object.value(QStringLiteral("recovery_armed")).toBool(false);
  result.sweep_start_requested = object.value(QStringLiteral("sweep_start_requested")).toBool(false);
  result.recovery_sweep_ready = object.value(QStringLiteral("recovery_sweep_ready")).toBool(false);
  result.sweep_cleanup_pending = object.value(QStringLiteral("sweep_cleanup_pending")).toBool(false);
  result.sweep_status = object.value(QStringLiteral("sweep_status")).toString();
  result.fod_target_available = object.value(QStringLiteral("fod_target_available")).toBool(false);
  result.gps_fallback_enabled = object.value(QStringLiteral("gps_fallback_enabled")).toBool(false);
  result.fod_gps_reason = object.value(QStringLiteral("fod_gps_reason")).toString();
  result.fod_gps_point = object.value(QStringLiteral("fod_gps_point")).toObject();
  result.verification = object.value(QStringLiteral("verification")).toObject();
  result.final_goal_distance_m = object.value(QStringLiteral("final_goal_distance_m")).toDouble(-1.0);
  result.recovery_radius_m = object.value(QStringLiteral("recovery_radius_m")).toDouble(10.0);
  return result;
}

QString diagnosticValue(const DiagnosticSnapshot& diagnostic, const std::string& key,
                        const QString& fallback = QStringLiteral("--"))
{
  const auto found = diagnostic.values.find(key);
  return found == diagnostic.values.end() ? fallback
                                           : QString::fromStdString(found->second);
}

bool textIsTrue(const QString& value)
{
  return value.compare(QStringLiteral("true"), Qt::CaseInsensitive) == 0 ||
         value == QStringLiteral("1");
}

}  // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent)
{
  direct_panel_only_ = QApplication::arguments().contains(QStringLiteral("--camera-recovery-panel"));
  platform_panel_only_ = QApplication::arguments().contains(QStringLiteral("--platform-task-panel"));
  buildUi();
  if (QApplication::arguments().contains(QStringLiteral("--communication-demo")))
  {
    setWindowTitle(QStringLiteral("回收车 · 通信模拟（主控离车）"));
    tabs_->setCurrentIndex(4);
  }

  connect(&ui_refresh_timer_, &QTimer::timeout, this, &MainWindow::refreshUi);
  ui_refresh_timer_.start(250);
  connect(&camera_preview_timer_, &QTimer::timeout, this, &MainWindow::refreshCameraPreview);
  camera_preview_timer_.start(33);

  connect(&master_probe_timer_, &QTimer::timeout, this, &MainWindow::requestMasterProbe);
  connect(&master_probe_watcher_, &QFutureWatcher<MasterProbeResult>::finished, this,
          &MainWindow::handleMasterProbeFinished);
  master_probe_timer_.start(1500);

  connect(&recorder_,
          QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
          &MainWindow::handleRecorderFinished);
  connect(&recorder_, &QProcess::errorOccurred, this, &MainWindow::handleRecorderError);
  connect(&recorder_, &QProcess::readyReadStandardOutput, this, [this]() {
    const QString output = QString::fromLocal8Bit(recorder_.readAllStandardOutput()).trimmed();
    if (!output.isEmpty())
      appendEvent(output);
  });
  connect(&recorder_, &QProcess::readyReadStandardError, this, [this]() {
    const QString output = QString::fromLocal8Bit(recorder_.readAllStandardError()).trimmed();
    if (!output.isEmpty())
      appendEvent(output, true);
  });

  appendEvent(QStringLiteral("操作台界面已启动；正在后台探测 ROS master。"));
  requestMasterProbe();
}

MainWindow::~MainWindow()
{
  master_probe_timer_.stop();
  ui_refresh_timer_.stop();
  camera_preview_timer_.stop();
  if (recorder_.state() != QProcess::NotRunning)
  {
    recorder_.terminate();
    if (!recorder_.waitForFinished(1500))
      recorder_.kill();
  }
  shutdownRosInterfaces();
  if (spinner_)
    spinner_->stop();
}

void MainWindow::closeEvent(QCloseEvent* event)
{
  if (full_bag_->busy())
  {
    // Keep the event loop alive while the recorder drains its buffer and closes the index.
    event->ignore();
    close_after_recording_ = true;
    full_bag_->stop();
    return;
  }
  if (recorder_.state() != QProcess::NotRunning)
  {
    recorder_.terminate();
    if (!recorder_.waitForFinished(1500))
      recorder_.kill();
  }
  ros::shutdown();
  event->accept();
}

void MainWindow::buildUi()
{
  setWindowTitle(platform_panel_only_ ? QStringLiteral("FOD-102 平台任务") :
                 direct_panel_only_ ? QStringLiteral("Autolabor 独立相机回收")
                                   : QStringLiteral("Autolabor 无人车操作与诊断台"));
  resize(1680, 1000);
  setMinimumSize(1100, 700);

  setStyleSheet(QStringLiteral(R"(
    QMainWindow, QWidget { background: #101721; color: #e7edf5; font-family: "Noto Sans CJK SC", "Microsoft YaHei", sans-serif; font-size: 13pt; }
    QFrame#topBar { background: #17212e; border-bottom: 1px solid #334154; }
    QLabel#appTitle { font-size: 21pt; font-weight: 700; color: #f3f7fb; }
    QLabel#appSubtitle { color: #8fa0b5; font-size: 11pt; }
    QFrame.statusCard { border-radius: 8px; border: 1px solid #405067; }
    QLabel.statusTitle { color: #aeb9c8; font-size: 11pt; font-weight: 600; }
    QLabel.statusState { font-size: 15pt; font-weight: 700; }
    QLabel.statusDetail { color: #aab5c3; font-size: 10pt; }
    QTabWidget::pane { border: 0; background: #101721; }
    QTabBar::tab { background: #17212e; color: #aeb9c8; min-width: 92px; min-height: 40px; padding: 7px 16px; border-right: 1px solid #263346; font-size: 13pt; }
    QTabBar::tab:selected { background: #243349; color: #ffffff; border-bottom: 4px solid #34a8ff; }
    QTabBar::tab:hover { background: #202d3e; }
    QGroupBox { background: #17212e; border: 1px solid #2b3a4e; border-radius: 8px; margin-top: 22px; padding: 19px 12px 12px 12px; font-size: 14pt; font-weight: 700; color: #dce5f0; }
    QGroupBox::title { subcontrol-origin: margin; left: 14px; padding: 0 6px; }
    QLabel.metricName { color: #8fa0b5; font-size: 12pt; }
    QLabel.metricValue { color: #f1f5f9; font-size: 15pt; font-weight: 650; }
    QPushButton { background: #245d87; color: white; border: 1px solid #347bb0; border-radius: 6px; min-height: 44px; padding: 4px 16px; font-size: 13pt; font-weight: 650; }
    QPushButton:hover { background: #2d72a5; }
    QPushButton:pressed { background: #1d4d71; }
    QPushButton:disabled { background: #293442; color: #6f7b8a; border-color: #3a4655; }
    QPushButton#dangerButton { background: #813a42; border-color: #b34d57; }
    QPushButton#cancelCurrentFod:enabled { background: #813a42; border-color: #b34d57; }
    QPushButton#cancelCurrentFod:pressed { background: #67262f; }
    QPushButton#visionButton { background: #94621f; border-color: #c98a32; }
    QPushButton#recordButton { background: #74425d; border-color: #a25b80; }
    QDoubleSpinBox, QLineEdit { background: #0d141d; color: #edf3fa; border: 1px solid #405067; border-radius: 5px; min-height: 38px; padding: 2px 8px; font-size: 12pt; }
    QDoubleSpinBox:disabled, QLineEdit:disabled { color: #6f7b8a; background: #202a37; }
    QCheckBox { color: #c7d2df; spacing: 8px; min-height: 34px; font-size: 12pt; }
    QPlainTextEdit, QTextBrowser { background: #0d141d; border: 1px solid #2c394a; border-radius: 6px; color: #c8d2df; selection-background-color: #245d87; font-size: 12pt; }
    QScrollArea { border: 0; }
    QSplitter::handle { background: #263346; width: 5px; height: 5px; }
  )"));

  auto* central = new QWidget(this);
  auto* root = new QVBoxLayout(central);
  root->setContentsMargins(0, 0, 0, 0);
  root->setSpacing(0);

  auto* top_bar = new QFrame(central);
  top_bar->setObjectName(QStringLiteral("topBar"));
  auto* top_layout = new QVBoxLayout(top_bar);
  top_layout->setContentsMargins(20, 10, 20, 12);
  top_layout->setSpacing(8);

  auto* title_box = new QWidget(top_bar);
  auto* title_layout = new QHBoxLayout(title_box);
  title_layout->setContentsMargins(0, 0, 0, 0);
  title_layout->setSpacing(20);
  auto* title = new QLabel(QStringLiteral("AUTOLABOR  操作与诊断台"), title_box);
  title->setObjectName(QStringLiteral("appTitle"));
  title_layout->addWidget(title);
  // Reuse the existing title row so live diagnostics do not shrink the camera preview.
  auto* pickup = new QLabel(title_box);
  values_["pickup_notice"] = pickup;
  pickup->setObjectName(QStringLiteral("appSubtitle"));
  pickup->setTextFormat(Qt::PlainText);
  pickup->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  pickup->setAccessibleName(QStringLiteral("相机回收提示"));
  if (!platform_panel_only_ && !direct_panel_only_)
    title_layout->addWidget(pickup, 1);
  else
    title_layout->addStretch();
  auto* steering = new QLabel(QStringLiteral("转向自检 · 等待数据"), title_box);
  steering->setTextFormat(Qt::PlainText);
  steering->setAccessibleName(QStringLiteral("转向自检"));
  values_["steering_check"] = steering;
  title_layout->addWidget(steering);
  top_layout->addWidget(title_box);

  auto* cards_layout = new QHBoxLayout();
  cards_layout->setContentsMargins(0, 0, 0, 0);
  cards_layout->setSpacing(10);
  const std::pair<const char*, const char*> cards[] = {
    { "ros", "ROS" },       { "can", "CAN" },       { "gnss", "GNSS" },
    { "heading", "航向" }, { "scan", "雷达" },     { "nav", "导航" },
    { "mode", "控制模式" }, { "camera", "相机" },   { "yolo", "YOLO11" },
    { "sweep", "清扫" }, { "rabbit", "RabbitMQ" }, { "record", "录包" }
  };
  for (const auto& card : cards)
    cards_layout->addWidget(createStatusCard(QString::fromLatin1(card.first),
                                             QString::fromUtf8(card.second)), 1);
  top_layout->addLayout(cards_layout);

  root->addWidget(top_bar);
  if (platform_panel_only_ || direct_panel_only_)
  {
    root->addWidget(pickup);
    pickup->hide();
  }

  tabs_ = new QTabWidget(central);
  tabs_->setTabPosition(QTabWidget::North);
  tabs_->setDocumentMode(true);
  tabs_->addTab(buildOverviewPage(), QStringLiteral("综合"));
  tabs_->addTab(buildGpsPage(), QStringLiteral("GPS"));
  fod_targets_panel_ = new FodTargetsPanel(tabs_);
  keepout_panel_ = new KeepoutPanel(tabs_);
  tabs_->addTab(fod_targets_panel_, QStringLiteral("FOD 目标点"));
  tabs_->addTab(keepout_panel_, QStringLiteral("GPS 禁入区"));
  connect(fod_targets_panel_, &FodTargetsPanel::operationEvent, this, &MainWindow::appendEvent);
  connect(keepout_panel_, &KeepoutPanel::operationEvent, this, &MainWindow::appendEvent);
  connect(fod_targets_panel_, &FodTargetsPanel::showNavigationMap, this, [this]() { tabs_->setCurrentIndex(0); });
  connect(fod_targets_panel_, &FodTargetsPanel::recoveryRequested, this,
          [this](const QString& name, double latitude, double longitude) {
    requestFodGroup(QStringLiteral("start_target"),
                    QJsonObject{{"name", name}, {"latitude", latitude}, {"longitude", longitude}});
  });
  tabs_->addTab(buildRabbitPage(), QStringLiteral("远程"));
  tabs_->addTab(buildTestPage(), QStringLiteral("测试"));
  tabs_->addTab(buildVisionPage(), QStringLiteral("视觉"));
  const QDir package_dir(QString::fromStdString(ros::package::getPath("autolabor_operator_gui")));
  auto* sweep = new SweepPanel(QDir::cleanPath(package_dir.filePath("../../../scripts/sweep_test.py")), tabs_);
  connect(sweep, &SweepPanel::stateChanged, this,
          [this](int state, const QString& detail, bool error) {
    setStatus(QStringLiteral("sweep"), error ? Health::Bad : Health::Good,
              state == 1 ? QStringLiteral("已开启") :
              state == 0 ? QStringLiteral("已关闭") : QStringLiteral("未确认"), detail);
  });
  connect(sweep, &SweepPanel::operationEvent, this, &MainWindow::appendEvent);
  tabs_->addTab(sweep, QStringLiteral("清扫"));
  if (!direct_panel_only_ && !platform_panel_only_ &&
      !QApplication::arguments().contains(QStringLiteral("--communication-demo")))
    QTimer::singleShot(1000, sweep, &SweepPanel::queryStatus);
  tabs_->addTab(buildLogPage(), QStringLiteral("日志"));
  root->addWidget(tabs_, 1);
  if (direct_panel_only_)
  {
    tabs_->setCurrentIndex(6);  // Same vision page and service buttons as the full console.
    tabs_->tabBar()->hide();
    top_bar->hide();
  }
  if (platform_panel_only_)
  {
    tabs_->setCurrentIndex(4);
    tabs_->tabBar()->hide();
    top_bar->hide();
    resize(1200, 950);
  }

  setCentralWidget(central);
}

QFrame* MainWindow::createStatusCard(const QString& key, const QString& title)
{
  auto* frame = new QFrame(this);
  frame->setProperty("class", QStringLiteral("statusCard"));
  frame->setMinimumSize(78, 82);
  auto* layout = new QVBoxLayout(frame);
  layout->setContentsMargins(12, 7, 12, 7);
  layout->setSpacing(1);
  auto* heading = new QLabel(title, frame);
  heading->setProperty("class", QStringLiteral("statusTitle"));
  auto* state = new QLabel(QStringLiteral("未连接"), frame);
  state->setProperty("class", QStringLiteral("statusState"));
  auto* detail = new QLabel(QStringLiteral("等待数据"), frame);
  detail->setProperty("class", QStringLiteral("statusDetail"));
  detail->setTextInteractionFlags(Qt::TextSelectableByMouse);
  layout->addWidget(heading);
  layout->addWidget(state);
  layout->addWidget(detail);
  status_cards_[key] = { frame, state, detail };
  setStatus(key, Health::Idle, QStringLiteral("未连接"), QStringLiteral("等待数据"));
  // Reserve space for both lines before the first message, so a change of fix
  // quality or link state never truncates the unit or shifts adjacent cards.
  if (key == "gnss" || key == "rabbit")
  {
    state->ensurePolished();
    detail->ensurePolished();
    const bool gnss = key == "gnss";
    const int labelWidth = state->fontMetrics().horizontalAdvance(
        gnss ? QStringLiteral("RTK 浮点解") : QStringLiteral("状态过期"));
    const int detailWidth = detail->fontMetrics().horizontalAdvance(
        gnss ? QStringLiteral("99星 · 差分999.9 s") : QStringLiteral("102 · 上报中"));
    frame->setMinimumWidth(std::max(labelWidth, detailWidth) + 32);
  }
  return frame;
}

QLabel* MainWindow::createValueLabel(const QString& initial)
{
  auto* label = new QLabel(initial, this);
  label->setProperty("class", QStringLiteral("metricValue"));
  label->setTextInteractionFlags(Qt::TextSelectableByMouse);
  label->setWordWrap(true);
  label->setMinimumWidth(0);
  label->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
  label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  return label;
}

QWidget* MainWindow::createMetricRow(const QString& label, QLabel** value_out,
                                     const QString& unit)
{
  auto* row = new QWidget(this);
  row->setMinimumHeight(44);
  auto* layout = new QHBoxLayout(row);
  layout->setContentsMargins(0, 4, 0, 4);
  layout->setSpacing(8);
  auto* name = new QLabel(label, row);
  name->setProperty("class", QStringLiteral("metricName"));
  auto* value = createValueLabel();
  layout->addWidget(name);
  layout->addWidget(value, 1);
  if (!unit.isEmpty())
  {
    auto* unit_label = new QLabel(unit, row);
    unit_label->setProperty("class", QStringLiteral("metricName"));
    layout->addWidget(unit_label);
  }
  *value_out = value;
  return row;
}

QWidget* MainWindow::buildOverviewPage()
{
  auto* page = new QWidget(this);
  auto* layout = new QVBoxLayout(page);
  layout->setContentsMargins(16, 12, 16, 12);
  layout->setSpacing(0);

  auto* splitter = new QSplitter(Qt::Horizontal, page);
  rviz_host_ = new QWidget(splitter);
  rviz_layout_ = new QVBoxLayout(rviz_host_);
  rviz_layout_->setContentsMargins(0, 0, 0, 0);
  rviz_placeholder_ = new QLabel(
      QStringLiteral("RViz 将在 ROS master 可用后加载\n未启动导航节点时，其他页面仍可正常使用"),
      rviz_host_);
  rviz_placeholder_->setAlignment(Qt::AlignCenter);
  rviz_placeholder_->setStyleSheet(
      QStringLiteral("background:#0b1119;border:1px solid #2b3a4e;border-radius:8px;"
                     "color:#718096;font-size:14pt;"));
  rviz_layout_->addWidget(rviz_placeholder_,1);
  map_key_=new QWidget(rviz_host_);
  auto* key_layout=new QHBoxLayout(map_key_);
  key_layout->setContentsMargins(10,5,10,5);
  map_key_->setStyleSheet(QStringLiteral(
      "QWidget {background:#111e2c;color:#c9d6e4;font-size:11pt;}"
      "QCheckBox::indicator {width:14px;height:14px;border:1px solid #7291ad;border-radius:3px;}"
      "QCheckBox::indicator:checked {background:#36dfc6;border-color:#8cffef;}"));
  map_caption_=new QLabel(map_key_);
  map_caption_->setTextFormat(Qt::RichText);
  map_caption_->setWordWrap(true);
  map_caption_->setMinimumWidth(0);
  map_caption_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
  key_layout->addWidget(map_caption_,1);
  show_library_=new QCheckBox(QStringLiteral("点库"),map_key_);
  show_library_->setToolTip(QStringLiteral("叠加已保存的 FOD 坐标，灰色小点仅供参考"));
  key_layout->addWidget(show_library_);
  rviz_layout_->addWidget(map_key_);
  map_key_->hide();
  rviz_host_->setMinimumWidth(600);
  splitter->addWidget(rviz_host_);

  auto* side = new QScrollArea(splitter);
  side->setWidgetResizable(true);
  side->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  side->setMinimumWidth(360);
  side->setMaximumWidth(520);
  auto* side_content = new QWidget(side);
  auto* side_layout = new QVBoxLayout(side_content);
  side_layout->setContentsMargins(10, 0, 10, 8);
  side_layout->setSpacing(14);

  auto* camera = new QGroupBox(QStringLiteral("相机 / YOLO11 实时画面"), side_content);
  auto* camera_layout = new QVBoxLayout(camera);
  overview_camera_preview_ = new QLabel(
      QStringLiteral("等待 /fod_camera/image_raw\n或 /fod/debug/image"), camera);
  overview_camera_preview_->setAlignment(Qt::AlignCenter);
  overview_camera_preview_->setMinimumHeight(210);
  overview_camera_preview_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  overview_camera_preview_->setStyleSheet(
      QStringLiteral("background:#080d13;border:1px solid #334154;border-radius:6px;"
                     "color:#718096;font-size:11pt;"));
  camera_layout->addWidget(overview_camera_preview_, 1);
  auto* open_vision = new QPushButton(QStringLiteral("打开视觉识别与相机控制"), camera);
  connect(open_vision, &QPushButton::clicked, this, [this]() { tabs_->setCurrentIndex(4); });
  camera_layout->addWidget(open_vision);
  side_layout->addWidget(camera);

  auto* vehicle = new QGroupBox(QStringLiteral("车辆状态"), side_content);
  auto* vehicle_layout = new QVBoxLayout(vehicle);
  vehicle_layout->addWidget(createMetricRow(QStringLiteral("GPS"), &values_["overview_gps"]));
  vehicle_layout->addWidget(createMetricRow(QStringLiteral("航向（北 0°，顺时针）"),
                                            &values_["overview_heading"],
                                            QStringLiteral("°")));
  values_["overview_heading"]->setStyleSheet(
      QStringLiteral("font-size:22pt;font-weight:750;color:#69d3ff;"));
  vehicle_layout->addWidget(createMetricRow(QStringLiteral("局部坐标"), &values_["overview_xy"]));
  vehicle_layout->addWidget(createMetricRow(QStringLiteral("速度"), &values_["overview_speed"],
                                            QStringLiteral("m/s")));
  side_layout->addWidget(vehicle);

  auto* gps_goal = new QGroupBox(QStringLiteral("输入 GPS 导航目标"), side_content);
  auto* gps_goal_layout = new QGridLayout(gps_goal);
  gps_goal_layout->setHorizontalSpacing(8);
  gps_goal_layout->setVerticalSpacing(8);
  auto* latitude_label = new QLabel(QStringLiteral("纬度"), gps_goal);
  auto* longitude_label = new QLabel(QStringLiteral("经度"), gps_goal);
  latitude_label->setProperty("class", QStringLiteral("metricName"));
  longitude_label->setProperty("class", QStringLiteral("metricName"));
  gps_latitude_input_ = new QDoubleSpinBox(gps_goal);
  gps_latitude_input_->setDecimals(9);
  gps_latitude_input_->setRange(-90.0, 90.0);
  gps_latitude_input_->setSingleStep(0.000001);
  gps_latitude_input_->setKeyboardTracking(false);
  gps_longitude_input_ = new QDoubleSpinBox(gps_goal);
  gps_longitude_input_->setDecimals(9);
  gps_longitude_input_->setRange(-180.0, 180.0);
  gps_longitude_input_->setSingleStep(0.000001);
  gps_longitude_input_->setKeyboardTracking(false);
  auto* use_current = new QPushButton(QStringLiteral("填入当前位置"), gps_goal);
  manual_goal_button_ = new QPushButton(QStringLiteral("发送 GPS 目标点"), gps_goal);
  connect(use_current, &QPushButton::clicked, this, &MainWindow::useCurrentGpsForGoal);
  connect(manual_goal_button_, &QPushButton::clicked, this, &MainWindow::sendManualGpsGoal);
  gps_goal_layout->addWidget(latitude_label, 0, 0);
  gps_goal_layout->addWidget(gps_latitude_input_, 0, 1);
  gps_goal_layout->addWidget(longitude_label, 1, 0);
  gps_goal_layout->addWidget(gps_longitude_input_, 1, 1);
  gps_goal_layout->addWidget(use_current, 2, 0);
  gps_goal_layout->addWidget(manual_goal_button_, 2, 1);
  gps_goal_layout->addWidget(
      createMetricRow(QStringLiteral("入口状态"), &values_["manual_goal_hint"]), 3, 0, 1, 2);
  side_layout->addWidget(gps_goal);
  side_layout->addWidget(buildDirectRecoveryPanel(side_content, true));

  auto* control_mode = new QGroupBox(QStringLiteral("导航 / 视觉控制模式"), side_content);
  auto* control_mode_layout = new QVBoxLayout(control_mode);
  control_mode_layout->addWidget(
      createMetricRow(QStringLiteral("当前模式"), &values_["overview_mode"]));
  control_mode_layout->addWidget(
      createMetricRow(QStringLiteral("路径导航"), &values_["overview_gps_paused"]));
  overview_fod_start_button_ = new QPushButton(QStringLiteral("启动相机控制回收"), control_mode);
  overview_fod_start_button_->setObjectName(QStringLiteral("visionButton"));
  overview_fod_stop_button_ =
      new QPushButton(QStringLiteral("取消相机回收 / 恢复导航"), control_mode);
  overview_fod_stop_button_->setObjectName(QStringLiteral("dangerButton"));
  connect(overview_fod_start_button_, &QPushButton::clicked, this, &MainWindow::startFodMode);
  connect(overview_fod_stop_button_, &QPushButton::clicked, this, &MainWindow::stopFodMode);
  control_mode_layout->addWidget(overview_fod_start_button_);
  control_mode_layout->addWidget(overview_fod_stop_button_);
  auto* mode_note = new QLabel(
      QStringLiteral("开启回收后，距最终目标小于 10 米即升出液压杆 3 秒并启动清扫。无有效 FOD 时继续 GPS 导航并等待，"
                     "ZED 按实测距离锁定最近一个 FOD，回收速度 0.6 m/s。"
                     "只回收一个，完成后停车、停止清扫并回收液压杆 3 秒；点击恢复导航才继续 GPS 路线。"),
      control_mode);
  mode_note->setWordWrap(true);
  mode_note->setStyleSheet(QStringLiteral("color:#d8b46a;font-size:10pt;padding:4px;"));
  control_mode_layout->addWidget(mode_note);
  side_layout->addWidget(control_mode);

  auto* mission = new QGroupBox(QStringLiteral("当前任务"), side_content);
  auto* mission_layout = new QVBoxLayout(mission);
  mission_layout->addWidget(createMetricRow(QStringLiteral("导航状态"), &values_["overview_nav"]));
  mission_layout->addWidget(createMetricRow(QStringLiteral("远程目标"), &values_["overview_target"]));
  mission_layout->addWidget(createMetricRow(QStringLiteral("定位漂移"), &values_["overview_error"],
                                            QStringLiteral("m")));
  auto* open_test = new QPushButton(QStringLiteral("打开测试控制页"), mission);
  connect(open_test, &QPushButton::clicked, this, [this]() { tabs_->setCurrentIndex(3); });
  mission_layout->addWidget(open_test);
  rviz_panels_button_ = new QPushButton(QStringLiteral("显示 RViz 调试面板"), mission);
  rviz_panels_button_->setEnabled(false);
  connect(rviz_panels_button_, &QPushButton::clicked, this, &MainWindow::toggleRvizPanels);
  mission_layout->addWidget(rviz_panels_button_);
  side_layout->addWidget(mission);

  auto* note = new QLabel(
      QStringLiteral("界面为旁路操作台：不会发布 /cmd_vel。原有 bringup、终端测试和 RabbitMQ "
                     "流程均可独立运行。"),
      side_content);
  note->setWordWrap(true);
  note->setStyleSheet(QStringLiteral("color:#8fa0b5;padding:8px;"));
  side_layout->addWidget(note);
  side_layout->addStretch();
  side->setWidget(side_content);
  splitter->addWidget(side);
  splitter->setCollapsible(0, false);
  splitter->setCollapsible(1, false);
  splitter->setStretchFactor(0, 3);
  splitter->setStretchFactor(1, 1);
  splitter->setSizes({ 1100, 420 });

  overview_events_ = new QPlainTextEdit(page);
  overview_events_->setReadOnly(true);
  overview_events_->setMaximumBlockCount(300);
  overview_events_->setPlaceholderText(QStringLiteral("运行事件与告警"));
  overview_events_->setMinimumHeight(100);

  auto* vertical_splitter = new QSplitter(Qt::Vertical, page);
  vertical_splitter->addWidget(splitter);
  vertical_splitter->addWidget(overview_events_);
  vertical_splitter->setCollapsible(0, false);
  vertical_splitter->setCollapsible(1, false);
  vertical_splitter->setStretchFactor(0, 8);
  vertical_splitter->setStretchFactor(1, 1);
  vertical_splitter->setSizes({ 780, 140 });
  layout->addWidget(vertical_splitter, 1);
  return page;
}

QWidget* MainWindow::buildGpsPage()
{
  auto* page = new QWidget(this);
  auto* root = new QVBoxLayout(page);
  root->setContentsMargins(20, 16, 20, 18);
  root->setSpacing(16);

  auto* grid = new QGridLayout();
  grid->setHorizontalSpacing(16);
  grid->setVerticalSpacing(16);
  auto* position = new QGroupBox(QStringLiteral("GNSS 位置"), page);
  auto* position_layout = new QVBoxLayout(position);
  position_layout->addWidget(createMetricRow(QStringLiteral("纬度"), &values_["gps_lat"]));
  position_layout->addWidget(createMetricRow(QStringLiteral("经度"), &values_["gps_lon"]));
  position_layout->addWidget(createMetricRow(QStringLiteral("海拔"), &values_["gps_alt"],
                                             QStringLiteral("m")));
  position_layout->addWidget(createMetricRow(QStringLiteral("定位状态"), &values_["gps_fix_status"]));
  position_layout->addWidget(createMetricRow(QStringLiteral("参与解算卫星"), &values_["gps_satellites"]));
  position_layout->addWidget(createMetricRow(QStringLiteral("差分龄期"), &values_["gps_correction_age"]));
  position_layout->addWidget(createMetricRow(QStringLiteral("协方差水平 σ"), &values_["gps_sigma"],
                                             QStringLiteral("m")));
  position_layout->addWidget(createMetricRow(QStringLiteral("消息年龄"), &values_["gps_age"]));
  grid->addWidget(position, 0, 0);

  auto* pose = new QGroupBox(QStringLiteral("局部姿态与运动"), page);
  auto* pose_layout = new QVBoxLayout(pose);
  pose_layout->addWidget(createMetricRow(QStringLiteral("局部 X"), &values_["gps_x"], QStringLiteral("m")));
  pose_layout->addWidget(createMetricRow(QStringLiteral("局部 Y"), &values_["gps_y"], QStringLiteral("m")));
  pose_layout->addWidget(createMetricRow(QStringLiteral("双天线航向（北 0°，顺时针）"),
                                         &values_["gps_heading"], QStringLiteral("°")));
  values_["gps_heading"]->setStyleSheet(
      QStringLiteral("font-size:24pt;font-weight:750;color:#69d3ff;"));
  pose_layout->addWidget(createMetricRow(QStringLiteral("里程计 yaw"), &values_["gps_yaw"],
                                         QStringLiteral("°")));
  pose_layout->addWidget(createMetricRow(QStringLiteral("线速度"), &values_["gps_linear"],
                                         QStringLiteral("m/s")));
  pose_layout->addWidget(createMetricRow(QStringLiteral("角速度"), &values_["gps_angular"],
                                         QStringLiteral("rad/s")));
  grid->addWidget(pose, 0, 1);

  auto* error = new QGroupBox(QStringLiteral("静态重复精度（最近窗口）"), page);
  auto* error_layout = new QVBoxLayout(error);
  error_layout->addWidget(createMetricRow(QStringLiteral("当前漂移"), &values_["error_current"],
                                          QStringLiteral("m")));
  error_layout->addWidget(createMetricRow(QStringLiteral("RMS"), &values_["error_rms"],
                                          QStringLiteral("m")));
  error_layout->addWidget(createMetricRow(QStringLiteral("最大漂移"), &values_["error_max"],
                                          QStringLiteral("m")));
  error_layout->addWidget(createMetricRow(QStringLiteral("X 标准差"), &values_["error_std_x"],
                                          QStringLiteral("m")));
  error_layout->addWidget(createMetricRow(QStringLiteral("Y 标准差"), &values_["error_std_y"],
                                          QStringLiteral("m")));
  auto* reset = new QPushButton(QStringLiteral("重置静态误差参考点"), error);
  connect(reset, &QPushButton::clicked, this, &MainWindow::resetStaticError);
  error_layout->addWidget(reset);
  grid->addWidget(error, 1, 0);

  auto* explanation = new QGroupBox(QStringLiteral("精度说明"), page);
  auto* explanation_layout = new QVBoxLayout(explanation);
  auto* text = new QLabel(
      QStringLiteral("此处的漂移、RMS 和标准差来自 /gps/static_error/*，表示车辆静止时的重复精度。"
                     "它不是相对测绘真值的绝对定位误差；要评估绝对准确度，需要录入已知参考坐标。"),
      explanation);
  text->setWordWrap(true);
  text->setStyleSheet(QStringLiteral("color:#b7c4d4;font-size:12pt;"));
  explanation_layout->addWidget(text);
  explanation_layout->addWidget(createMetricRow(QStringLiteral("统计摘要"), &values_["error_summary"]));
  explanation_layout->addStretch();
  grid->addWidget(explanation, 1, 1);
  grid->setColumnStretch(0, 1);
  grid->setColumnStretch(1, 1);
  grid->setRowStretch(0, 1);
  grid->setRowStretch(1, 1);
  root->addLayout(grid, 1);

  auto* scroll = new QScrollArea(this);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setWidgetResizable(true);
  scroll->setWidget(page);
  return scroll;
}

QWidget* MainWindow::buildRabbitPage()
{
  auto* tab = new QTabWidget(this);
  auto* recovery = new QWidget(tab);
  auto* recovery_layout = new QVBoxLayout(recovery);
  auto* diagnostics = new QWidget(tab);
  auto* diagnostic_layout = new QVBoxLayout(diagnostics);
  auto* page = new QWidget(this);
  auto* root = new QVBoxLayout(page);
  root->setContentsMargins(20, 16, 20, 18);
  root->setSpacing(16);
  auto* platform = new QGroupBox(QStringLiteral("分组回收"), page);
  auto* platform_layout = new QVBoxLayout(platform);
  diagnostic_layout->addWidget(createMetricRow(QStringLiteral("平台连接 / 接收方式"), &values_["platform_connection"]));
  diagnostic_layout->addWidget(createMetricRow(QStringLiteral("位置上报 / 消息接收"), &values_["platform_counts"]));
  diagnostic_layout->addWidget(createMetricRow(QStringLiteral("任务编号"), &values_["platform_mission"]));
  diagnostic_layout->addWidget(createMetricRow(QStringLiteral("执行状态 / 点位进度"), &values_["platform_progress"]));
  diagnostic_layout->addWidget(createMetricRow(QStringLiteral("处理情况"), &values_["platform_reason"]));
  platform_points_ = new QPlainTextEdit(diagnostics);
  platform_points_->setReadOnly(true);
  platform_points_->setFocusPolicy(Qt::ClickFocus);
  platform_points_->setPlaceholderText(QStringLiteral("远端 FOD 坐标自动拆分保存；在 FOD 目标点页选择并发送。"));
  platform_points_->setMinimumHeight(110);
  platform_points_->setMaximumHeight(180);
  diagnostic_layout->addWidget(platform_points_);
  platform_cancel_ = new QPushButton(QStringLiteral("查看已保存 FOD 目标点"), platform);
  platform_cancel_->setObjectName(QStringLiteral("viewFodTargetsButton"));
  platform_cancel_->setEnabled(false);
  connect(platform_cancel_, &QPushButton::clicked, this, [this]() {
    if (tabs_) tabs_->setCurrentIndex(2);
  });
  platform_groups_ = new QComboBox(platform);
  platform_groups_->setObjectName(QStringLiteral("remoteFodGroupSelector"));
  platform_groups_->setToolTip(QStringLiteral("显示平台最近一次派给 FOD-102 的全部分组"));
  platform_layout->addWidget(createMetricRow(QStringLiteral("最新派给 102 的 FOD"), &values_["platform_latest_fod"]));
  platform_layout->addWidget(platform_groups_);
  auto* group_buttons = new QHBoxLayout();
  platform_group_start_ = new QPushButton(QStringLiteral("启动本组相机回收"), platform);
  platform_group_start_->setObjectName(QStringLiteral("startFodGroupButton"));
  platform_group_start_->setStyleSheet(QStringLiteral(
      "QPushButton {font-weight:bold;padding:10px;}"
      "QPushButton:enabled {background:#16805c;color:white;}"
      "QPushButton:disabled {background:#293443;color:#8a9aaa;}"));
  platform_group_sync_start_ = new QPushButton(QStringLiteral("同步启动本组相机回收"), platform);
  platform_group_sync_start_->setObjectName(QStringLiteral("startSynchronizedFodGroupButton"));
  platform_group_sync_start_->setToolTip(QStringLiteral("先导航到记录的同步点，到达后开始本组相机回收"));
  platform_group_stop_ = new QPushButton(QStringLiteral("停止本组"), platform);
  platform_group_stop_->setObjectName(QStringLiteral("stopFodGroupButton"));
  platform_group_start_->setEnabled(false);
  platform_group_sync_start_->setEnabled(false);
  platform_group_stop_->setEnabled(false);
  connect(platform_group_start_, &QPushButton::clicked, this, [this]() { requestFodGroup(QStringLiteral("start")); });
  connect(platform_group_sync_start_, &QPushButton::clicked, this, [this]() { requestFodGroup(QStringLiteral("start_sync")); });
  connect(platform_group_stop_, &QPushButton::clicked, this, [this]() { requestFodGroup(QStringLiteral("cancel")); });
  group_buttons->addWidget(platform_group_start_);
  group_buttons->addWidget(platform_group_sync_start_);
  group_buttons->addWidget(platform_group_stop_);
  platform_layout->addLayout(group_buttons);
  platform_layout->addWidget(createMetricRow(QStringLiteral("分组任务 / 成功与失败"), &values_["platform_group_status"]));
  platform_group_points_ = new QPlainTextEdit(platform);
  platform_group_points_->setReadOnly(true);
  platform_group_points_->setMaximumHeight(160);
  platform_layout->addWidget(platform_group_points_);
  platform_layout->addWidget(platform_cancel_);
  auto* platform_note = new QLabel(QStringLiteral("手动分组回收完成后返航。"), platform);
  platform_note->setWordWrap(true);
  platform_layout->addWidget(platform_note);
  auto* route_box = new QGroupBox(QStringLiteral("路线引导"), page);
  auto* route_layout = new QVBoxLayout(route_box);
  platform_routes_ = new QComboBox(route_box);
  platform_routes_->setObjectName(QStringLiteral("remoteRouteSelector"));
  route_layout->addWidget(platform_routes_);
  auto* route_buttons = new QHBoxLayout();
  platform_route_start_ = new QPushButton(QStringLiteral("启动路由测试"), route_box);
  platform_route_start_->setObjectName(QStringLiteral("startRouteTestButton"));
  platform_route_start_->setStyleSheet(QStringLiteral("QPushButton {font-weight:bold;padding:10px;} QPushButton:enabled {background:#176aab;color:white;}"));
  platform_route_stop_ = new QPushButton(QStringLiteral("停止路由测试"), route_box);
  platform_route_stop_->setObjectName(QStringLiteral("stopRouteTestButton"));
  platform_route_start_->setEnabled(false);
  platform_route_stop_->setEnabled(false);
  connect(platform_route_start_, &QPushButton::clicked, this, [this]() { requestRouteTest(true); });
  connect(platform_route_stop_, &QPushButton::clicked, this, [this]() { requestRouteTest(false); });
  route_buttons->addWidget(platform_route_start_);
  route_buttons->addWidget(platform_route_stop_);
  route_layout->addLayout(route_buttons);
  route_layout->addWidget(createMetricRow(QStringLiteral("路由任务进度"), &values_["platform_route_status"]));
  platform_route_points_ = new QPlainTextEdit(route_box);
  platform_route_points_->setObjectName(QStringLiteral("remoteRoutePoints"));
  platform_route_points_->setReadOnly(true);
  platform_route_points_->setMaximumHeight(160);
  platform_route_points_->setPlaceholderText(QStringLiteral("等待本次打开后收到的新路线。"));
  route_layout->addWidget(platform_route_points_);
  auto* route_note = new QLabel(QStringLiteral("中间 stop 到点后等 next。末点 stop 到点后，下一条路线可直接启动。"
      "首次收到全 go 或末点 park 的普通路线时，点击启动。"), route_box);
  route_note->setWordWrap(true);
  route_layout->addWidget(route_note);
  root->addWidget(platform);
  root->addWidget(route_box);
  root->addStretch();
  auto* grid = new QGridLayout();
  grid->setHorizontalSpacing(16);
  grid->setVerticalSpacing(16);

  auto* connection = new QGroupBox(QStringLiteral("旧版 RabbitMQ 目标桥接（可选）"), diagnostics);
  auto* connection_layout = new QVBoxLayout(connection);
  connection_layout->addWidget(createMetricRow(QStringLiteral("连接状态"), &values_["rabbit_state"]));
  connection_layout->addWidget(createMetricRow(QStringLiteral("Broker"), &values_["rabbit_broker"]));
  connection_layout->addWidget(createMetricRow(QStringLiteral("虚拟主机"), &values_["rabbit_vhost"]));
  connection_layout->addWidget(createMetricRow(QStringLiteral("队列"), &values_["rabbit_queue"]));
  connection_layout->addWidget(createMetricRow(QStringLiteral("Routing key"), &values_["rabbit_routing"]));
  connection_layout->addWidget(
      createMetricRow(QStringLiteral("Ready 快照 / Consumer"), &values_["rabbit_counts"]));
  connection_layout->addWidget(createMetricRow(QStringLiteral("最后错误"), &values_["rabbit_error"]));
  grid->addWidget(connection, 0, 0);

  auto* statistics = new QGroupBox(QStringLiteral("消息统计"), diagnostics);
  auto* statistics_layout = new QVBoxLayout(statistics);
  statistics_layout->addWidget(createMetricRow(QStringLiteral("累计接收"), &values_["rabbit_received"]));
  statistics_layout->addWidget(createMetricRow(QStringLiteral("已 ACK 消息"), &values_["rabbit_accepted"]));
  statistics_layout->addWidget(createMetricRow(QStringLiteral("拒绝 / 解析失败"), &values_["rabbit_rejected"]));
  statistics_layout->addWidget(createMetricRow(QStringLiteral("最后消息"), &values_["rabbit_last_message"]));
  statistics_layout->addWidget(createMetricRow(QStringLiteral("缓存状态"), &values_["rabbit_cache"]));
  grid->addWidget(statistics, 0, 1);

  auto* target = new QGroupBox(QStringLiteral("最新远程目标"), diagnostics);
  auto* target_layout = new QVBoxLayout(target);
  target_layout->addWidget(createMetricRow(QStringLiteral("可用"), &values_["target_available"]));
  target_layout->addWidget(createMetricRow(QStringLiteral("命令 / 设备"), &values_["target_command"]));
  target_layout->addWidget(createMetricRow(QStringLiteral("类型"), &values_["target_type"]));
  target_layout->addWidget(createMetricRow(QStringLiteral("纬度"), &values_["target_lat"]));
  target_layout->addWidget(createMetricRow(QStringLiteral("经度"), &values_["target_lon"]));
  target_layout->addWidget(createMetricRow(QStringLiteral("来源时间"), &values_["target_source_time"]));
  target_layout->addWidget(createMetricRow(QStringLiteral("URL"), &values_["target_url"]));
  auto* buttons = new QHBoxLayout();
  rabbit_publish_button_ = new QPushButton(QStringLiteral("确认发送缓存目标"), target);
  rabbit_clear_button_ = new QPushButton(QStringLiteral("清空缓存"), target);
  rabbit_clear_button_->setObjectName(QStringLiteral("dangerButton"));
  connect(rabbit_publish_button_, &QPushButton::clicked, this, &MainWindow::publishRabbitTarget);
  connect(rabbit_clear_button_, &QPushButton::clicked, this, &MainWindow::clearRabbitTarget);
  buttons->addWidget(rabbit_publish_button_);
  buttons->addWidget(rabbit_clear_button_);
  target_layout->addLayout(buttons);
  grid->addWidget(target, 1, 0, 1, 2);
  grid->setColumnStretch(0, 1);
  grid->setColumnStretch(1, 1);
  grid->setRowStretch(0, 1);
  grid->setRowStretch(1, 1);
  diagnostic_layout->addLayout(grid);
  platform_messages_ = new PlatformMessagePanel(platform_session_start_ns_, diagnostics);
  diagnostic_layout->insertWidget(0, platform_messages_);
  auto* detector_controls = new QHBoxLayout();
  platform_first_start_ = new QPushButton(QStringLiteral("启动首个回收任务"), tab);
  platform_first_start_->setObjectName(QStringLiteral("startFirstPlatformRecovery"));
  platform_first_start_->setToolTip(QStringLiteral("启动队首显示的目标，此后本轮派单按顺序自动回收。"));
  platform_first_start_->setEnabled(false);
  connect(platform_first_start_, &QPushButton::clicked, this, [this]() {
    requestFodGroup(QStringLiteral("start_first"),
                    QJsonObject{{"report_id", QJsonValue::fromVariant(platform_first_start_->property("reportId"))}});
  });
  detector_controls->addWidget(platform_first_start_);
  platform_queue_edit_ = new QPushButton(QStringLiteral("调整待收队列"), recovery);
  platform_queue_edit_->setObjectName(QStringLiteral("editPendingRecoveryQueue"));
  platform_queue_edit_->setEnabled(false);
  connect(platform_queue_edit_, &QPushButton::clicked, this, [this]() {
    const auto selection = platform_work_->editPendingQueue();
    if (!selection.isEmpty()) requestFodGroup(QStringLiteral("edit_pending"), selection);
  });
  detector_controls->addWidget(platform_queue_edit_);
  platform_detector_toggle_ = new QPushButton(QStringLiteral("开启联调"), tab);
  platform_detector_toggle_->setObjectName(QStringLiteral("detectorRecoveryToggle"));
  platform_detector_toggle_->setToolTip(QStringLiteral("开启后接收平台派单，首个任务由你启动。关闭会清空待收队列，当前点继续完成。"));
  platform_detector_toggle_->setEnabled(false);
  connect(platform_detector_toggle_, &QPushButton::clicked, this, [this]() {
    requestFodGroup(platform_detector_toggle_->property("enabledForReports").toBool() ?
                    QStringLiteral("detector_off") : QStringLiteral("detector_on"));
  });
  detector_controls->addWidget(platform_detector_toggle_);
  detector_controls->addWidget(createMetricRow(QStringLiteral("平台 → FOD-102"), &values_["platform_detector_queue"]), 1);
  recovery_layout->addLayout(detector_controls);
  platform_cancel_fod_ = new CancelFodRow(recovery);
  connect(platform_cancel_fod_->button(), &QPushButton::clicked, this, [this]() {
    const auto selection = platform_cancel_fod_->takeSelection();
    if (!selection.isEmpty()) requestFodGroup(QStringLiteral("cancel_fod"), selection);
  });
  recovery_layout->addWidget(platform_cancel_fod_);
  platform_return_home_ = new ReturnHomeRow(recovery);
  connect(platform_return_home_->button(), &QPushButton::clicked, this, [this]() {
    requestFodGroup(QStringLiteral("return_home"));
  });
  recovery_layout->addWidget(platform_return_home_);
  platform_work_ = new PlatformTaskView(QStringLiteral("等待 102 的任务队列"), recovery);
  recovery_layout->addWidget(platform_work_, 1);
  diagnostic_layout->addWidget(createMetricRow(QStringLiteral("目标距当前位置（直线）"), &values_["platform_target_distance"]));
  diagnostic_layout->addWidget(createMetricRow(QStringLiteral("心跳上报（MQ 已确认）"), &values_["platform_fod_heartbeat"]));
  detector_reports_ = new PlatformTaskView(QStringLiteral("等待检测车 100 向平台上报 FOD"), tab);
  tab->addTab(recovery, QStringLiteral("102 回收任务"));
  tab->addTab(detector_reports_, QStringLiteral("100 检测上报"));
  auto* scroll = new QScrollArea(tab);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setWidgetResizable(true);
  scroll->setWidget(page);
  tab->addTab(scroll, QStringLiteral("分组与路线操作"));
  auto* diagnostic_scroll = new QScrollArea(tab);
  diagnostic_scroll->setWidgetResizable(true);
  diagnostic_scroll->setFrameShape(QFrame::NoFrame);
  diagnostic_scroll->setWidget(diagnostics);
  tab->addTab(diagnostic_scroll, QStringLiteral("通信详情"));
  return tab;
}

QWidget* MainWindow::buildTestPage()
{
  auto* page = new QWidget(this);
  auto* root = new QVBoxLayout(page);
  root->setContentsMargins(20, 16, 20, 18);
  root->setSpacing(16);

  auto* readiness = new QGroupBox(QStringLiteral("测试前置状态"), page);
  auto* readiness_layout = new QVBoxLayout(readiness);
  readiness_layout->addWidget(createMetricRow(QStringLiteral("ROS master"), &values_["test_ros"]));
  readiness_layout->addWidget(createMetricRow(QStringLiteral("GPS 原点"), &values_["test_origin"]));
  readiness_layout->addWidget(createMetricRow(QStringLiteral("/gps/odom"), &values_["test_odom"]));
  readiness_layout->addWidget(createMetricRow(QStringLiteral("目标转换订阅者"), &values_["test_goal_subscribers"]));

  auto* controls = new QGroupBox(QStringLiteral("基础现场测试"), page);
  auto* controls_layout = new QGridLayout(controls);
  controls_layout->setHorizontalSpacing(14);
  controls_layout->setVerticalSpacing(14);
  forward_goal_button_ = new QPushButton(QStringLiteral("发送车头正前方 8 m GPS 目标"), controls);
  forward_goal_button_->setMinimumHeight(58);
  auto* cancel = new QPushButton(QStringLiteral("取消当前导航目标"), controls);
  cancel->setObjectName(QStringLiteral("dangerButton"));
  cancel->setMinimumHeight(58);
  record_button_ = new QPushButton(QStringLiteral("开始 mode1 录包"), controls);
  record_button_->setObjectName(QStringLiteral("recordButton"));
  record_button_->setMinimumHeight(58);
  connect(forward_goal_button_, &QPushButton::clicked, this, &MainWindow::sendForwardGoal);
  connect(cancel, &QPushButton::clicked, this, &MainWindow::cancelNavigation);
  connect(record_button_, &QPushButton::clicked, this, &MainWindow::toggleRecording);
  controls_layout->addWidget(forward_goal_button_, 0, 0);
  controls_layout->addWidget(cancel, 0, 1);
  controls_layout->addWidget(record_button_, 0, 2);

  auto* roadmap = new QGroupBox(QStringLiteral("后续测试中心"), page);
  auto* roadmap_layout = new QVBoxLayout(roadmap);
  auto* roadmap_text = new QLabel(
      QStringLiteral("本版先提供安全的 8 m 目标、GoalID 取消和一键录包入口。T01～T08、电子围栏、"
                     "随机目标、通过/失败记录与自动报告将在测试管理节点结构化后接入。"),
      roadmap);
  roadmap_text->setWordWrap(true);
  roadmap_text->setStyleSheet(QStringLiteral("color:#b7c4d4;font-size:12pt;"));
  roadmap_layout->addWidget(roadmap_text);

  auto* dashboard = new QGridLayout();
  dashboard->setHorizontalSpacing(16);
  dashboard->setVerticalSpacing(16);
  dashboard->addWidget(readiness, 0, 0, 2, 1);
  dashboard->addWidget(controls, 0, 1);
  dashboard->addWidget(roadmap, 1, 1);
  dashboard->setColumnStretch(0, 1);
  dashboard->setColumnStretch(1, 2);
  root->addLayout(dashboard);
  root->addStretch();

  auto* scroll = new QScrollArea(this);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setWidgetResizable(true);
  scroll->setWidget(page);
  return scroll;
}

QWidget* MainWindow::buildVisionPage()
{
  auto* page = new QWidget(this);
  auto* root = new QVBoxLayout(page);
  root->setContentsMargins(16, 12, 16, 14);
  root->setSpacing(10);

  auto* splitter = new QSplitter(Qt::Horizontal, page);
  auto* image_panel = new QWidget(splitter);
  auto* image_layout = new QVBoxLayout(image_panel);
  image_layout->setContentsMargins(0, 0, 8, 0);
  image_layout->setSpacing(8);
  auto* image_title = new QLabel(QStringLiteral("YOLO11 标注画面（识别未就绪时回退到相机原图）"),
                                 image_panel);
  image_title->setStyleSheet(
      QStringLiteral("font-size:15pt;font-weight:700;color:#dce7f4;padding:4px;"));
  image_layout->addWidget(image_title);
  vision_camera_preview_ = new QLabel(
      QStringLiteral("等待 /fod/debug/image 或 /fod_camera/image_raw"), image_panel);
  vision_camera_preview_->setAlignment(Qt::AlignCenter);
  vision_camera_preview_->setMinimumSize(640, 480);
  vision_camera_preview_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  vision_camera_preview_->setStyleSheet(
      QStringLiteral("background:#080d13;border:1px solid #334154;border-radius:8px;"
                     "color:#718096;font-size:14pt;"));
  image_layout->addWidget(vision_camera_preview_, 1);
  image_layout->addWidget(
      createMetricRow(QStringLiteral("当前画面来源"), &values_["vision_image_source"]));

  auto* detections_group = new QGroupBox(QStringLiteral("当前检测目标"), image_panel);
  auto* detections_layout = new QVBoxLayout(detections_group);
  vision_detections_ = new QPlainTextEdit(detections_group);
  vision_detections_->setReadOnly(true);
  vision_detections_->setMaximumBlockCount(100);
  vision_detections_->setMinimumHeight(150);
  vision_detections_->setPlaceholderText(QStringLiteral("尚未收到 /fod/detections"));
  detections_layout->addWidget(vision_detections_);
  image_layout->addWidget(detections_group);
  splitter->addWidget(image_panel);

  auto* controls_scroll = new QScrollArea(splitter);
  controls_scroll->setWidgetResizable(true);
  controls_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  controls_scroll->setMinimumWidth(430);
  controls_scroll->setMaximumWidth(580);
  auto* controls = new QWidget(controls_scroll);
  auto* controls_layout = new QVBoxLayout(controls);
  controls_layout->setContentsMargins(8, 0, 8, 8);
  controls_layout->setSpacing(14);
  controls_layout->addWidget(buildDirectRecoveryPanel(controls, false));

  auto* health = new QGroupBox(QStringLiteral("相机与 YOLO11 状态"), controls);
  auto* health_layout = new QVBoxLayout(health);
  health_layout->addWidget(
      createMetricRow(QStringLiteral("相机流"), &values_["vision_camera_status"]));
  health_layout->addWidget(
      createMetricRow(QStringLiteral("分辨率 / 编码"), &values_["vision_camera_format"]));
  health_layout->addWidget(
      createMetricRow(QStringLiteral("YOLO 状态"), &values_["vision_yolo_status"]));
  health_layout->addWidget(
      createMetricRow(QStringLiteral("模型"), &values_["vision_model"]));
  health_layout->addWidget(
      createMetricRow(QStringLiteral("推理耗时"), &values_["vision_inference"],
                      QStringLiteral("ms")));
  health_layout->addWidget(
      createMetricRow(QStringLiteral("消息频率"), &values_["vision_fps"],
                      QStringLiteral("Hz")));
  health_layout->addWidget(
      createMetricRow(QStringLiteral("目标数"), &values_["vision_detection_count"]));
  controls_layout->addWidget(health);

  camera_controls_tabs_ = new QTabWidget(controls);
  zed_camera_panel_ = new ZedCameraPanel("/zed2/zed_node", camera_controls_tabs_);
  connect(zed_camera_panel_, &ZedCameraPanel::operationEvent, this,
          [this](const QString& message, bool error) { appendEvent(message, error); });
  camera_controls_tabs_->addTab(zed_camera_panel_, QStringLiteral("ZED 原生参数"));
  auto* hik_controls = new QWidget(camera_controls_tabs_);
  auto* hik_layout = new QVBoxLayout(hik_controls);
  auto* imaging = new QGroupBox(QStringLiteral("海康相机曝光 / 增益"), hik_controls);
  auto* imaging_layout = new QGridLayout(imaging);
  imaging_layout->setHorizontalSpacing(10);
  imaging_layout->setVerticalSpacing(9);
  exposure_auto_checkbox_ = new QCheckBox(QStringLiteral("连续自动曝光"), imaging);
  exposure_auto_checkbox_->setChecked(true);
  exposure_input_ = new QDoubleSpinBox(imaging);
  exposure_input_->setDecimals(1);
  exposure_input_->setRange(1.0, 1000000.0);
  exposure_input_->setSingleStep(100.0);
  exposure_input_->setSuffix(QStringLiteral(" μs"));
  exposure_input_->setKeyboardTracking(false);
  gain_auto_checkbox_ = new QCheckBox(QStringLiteral("连续自动增益"), imaging);
  gain_auto_checkbox_->setChecked(true);
  gain_input_ = new QDoubleSpinBox(imaging);
  gain_input_->setDecimals(2);
  gain_input_->setRange(0.0, 48.0);
  gain_input_->setSingleStep(0.5);
  gain_input_->setKeyboardTracking(false);
  camera_query_button_ = new QPushButton(QStringLiteral("读取相机参数"), imaging);
  camera_apply_button_ = new QPushButton(QStringLiteral("应用曝光 / 增益"), imaging);
  connect(camera_query_button_, &QPushButton::clicked, this, &MainWindow::queryCameraControls);
  connect(camera_apply_button_, &QPushButton::clicked, this, &MainWindow::applyCameraControls);
  connect(exposure_auto_checkbox_, &QCheckBox::toggled, exposure_input_,
          [this](bool automatic) { exposure_input_->setEnabled(!automatic); });
  connect(gain_auto_checkbox_, &QCheckBox::toggled, gain_input_,
          [this](bool automatic) { gain_input_->setEnabled(!automatic); });
  exposure_input_->setEnabled(false);
  gain_input_->setEnabled(false);
  imaging_layout->addWidget(exposure_auto_checkbox_, 0, 0);
  imaging_layout->addWidget(exposure_input_, 0, 1);
  imaging_layout->addWidget(gain_auto_checkbox_, 1, 0);
  imaging_layout->addWidget(gain_input_, 1, 1);
  imaging_layout->addWidget(camera_query_button_, 2, 0);
  imaging_layout->addWidget(camera_apply_button_, 2, 1);
  hik_layout->addWidget(imaging);

  auto* quality = new QGroupBox(QStringLiteral("路面 ROI 图像质量控制"), hik_controls);
  auto* quality_layout = new QVBoxLayout(quality);
  quality_layout->addWidget(
      createMetricRow(QStringLiteral("控制状态"), &values_["quality_state"]));
  quality_layout->addWidget(
      createMetricRow(QStringLiteral("亮度中位数"), &values_["quality_median"]));
  quality_layout->addWidget(
      createMetricRow(QStringLiteral("清晰度"), &values_["quality_sharpness"]));
  quality_layout->addWidget(
      createMetricRow(QStringLiteral("当前曝光"), &values_["quality_exposure"],
                      QStringLiteral("μs")));
  quality_layout->addWidget(
      createMetricRow(QStringLiteral("当前增益"), &values_["quality_gain"]));
  quality_layout->addWidget(
      createMetricRow(QStringLiteral("最近动作"), &values_["quality_action"]));
  auto* quality_buttons = new QHBoxLayout();
  image_quality_enable_button_ = new QPushButton(QStringLiteral("启用智能控制"), quality);
  image_quality_disable_button_ = new QPushButton(QStringLiteral("停用并恢复相机自动"), quality);
  connect(image_quality_enable_button_, &QPushButton::clicked, this,
          &MainWindow::enableImageQualityControl);
  connect(image_quality_disable_button_, &QPushButton::clicked, this,
          &MainWindow::disableImageQualityControl);
  quality_buttons->addWidget(image_quality_enable_button_);
  quality_buttons->addWidget(image_quality_disable_button_);
  quality_layout->addLayout(quality_buttons);
  hik_layout->addWidget(quality);
  camera_controls_tabs_->addTab(hik_controls, QStringLiteral("海康参数"));
  controls_layout->addWidget(camera_controls_tabs_);

  auto* mode = new QGroupBox(QStringLiteral("视觉行驶模式（可选）"), controls);
  auto* mode_layout = new QVBoxLayout(mode);
  mode_layout->addWidget(
      createMetricRow(QStringLiteral("安全仲裁状态"), &values_["vision_mode_state"]));
  mode_layout->addWidget(
      createMetricRow(QStringLiteral("路径导航"), &values_["vision_gps_paused"]));
  mode_layout->addWidget(
      createMetricRow(QStringLiteral("视觉控制器"), &values_["vision_servo_state"]));
  mode_layout->addWidget(
      createMetricRow(QStringLiteral("本次单个目标"), &values_["vision_selected_target"]));
  mode_layout->addWidget(
      createMetricRow(QStringLiteral("状态原因"), &values_["vision_mode_reason"]));
  auto* verification_note = new QLabel(QStringLiteral("分组回收倒退 1 m，普通回收倒退 1.5 m，停车复查 1 秒"), mode);
  verification_note->setObjectName(QStringLiteral("recoveryVerification"));
  verification_note->setWordWrap(true);
  verification_note->setToolTip(QStringLiteral("停清扫并收杆后倒退，停车观察 1 秒。分组复查时，黄色实线标出中央区域，浅蓝虚线标出两侧提示范围。"
      "同一 FOD 连续至少 5 帧且持续至少 0.3 秒才计稳定检测。复查结果不能代替实物入仓确认。"));
  mode_layout->addWidget(verification_note);
  fod_start_button_ = new QPushButton(QStringLiteral("启动相机控制回收"), mode);
  fod_start_button_->setObjectName(QStringLiteral("visionButton"));
  fod_start_button_->setMinimumHeight(58);
  fod_stop_button_ = new QPushButton(QStringLiteral("取消相机回收 / 恢复导航"), mode);
  fod_stop_button_->setObjectName(QStringLiteral("dangerButton"));
  fod_stop_button_->setMinimumHeight(52);
  connect(fod_start_button_, &QPushButton::clicked, this, &MainWindow::startFodMode);
  connect(fod_stop_button_, &QPushButton::clicked, this, &MainWindow::stopFodMode);
  mode_layout->addWidget(fod_start_button_);
  mode_layout->addWidget(fod_stop_button_);
  auto* safety = new QLabel(
      QStringLiteral("可提前开启回收，距最终目标小于 10 米即升出液压杆 3 秒并启动清扫，"
                     "不依赖 FOD 检测；没有有效 FOD 时继续按 GPS 回收，"
                     "ZED 只锁定有有效深度的最近一个目标，完成后停车、停止清扫并回收液压杆 3 秒，"
                     "随后自动倒退 1.5 米并复查。"),
      mode);
  safety->setWordWrap(true);
  safety->setStyleSheet(
      QStringLiteral("background:#3d3222;color:#f0cf8a;border:1px solid #8e6a2d;"
                     "border-radius:6px;padding:10px;font-size:10pt;"));
  mode_layout->addWidget(safety);
  controls_layout->addWidget(mode);
  if (direct_panel_only_)
    mode->hide();
  controls_layout->addStretch();
  controls_scroll->setWidget(controls);
  splitter->addWidget(controls_scroll);
  splitter->setCollapsible(0, false);
  splitter->setCollapsible(1, false);
  splitter->setStretchFactor(0, 3);
  splitter->setStretchFactor(1, 1);
  splitter->setSizes({ 1120, 500 });
  root->addWidget(splitter, 1);
  return page;
}

QWidget* MainWindow::buildDirectRecoveryPanel(QWidget* parent, bool overview)
{
  auto* panel = new QGroupBox(QStringLiteral("独立相机回收"), parent);
  panel->setObjectName(QStringLiteral("directRecoveryPanel"));
  auto* layout = new QVBoxLayout(panel);
  auto* start = new QPushButton(QStringLiteral("一键启动相机直接回收"), panel);
  start->setObjectName(QStringLiteral("visionButton"));
  start->setMinimumHeight(48);
  auto* stop = new QPushButton(QStringLiteral("停止回收并保持停车"), panel);
  stop->setObjectName(QStringLiteral("dangerButton"));
  stop->setMinimumHeight(42);
  start->setEnabled(false);
  stop->setEnabled(false);
  connect(start, &QPushButton::clicked, this, [this]() { requestFodMode(true, true); });
  connect(stop, &QPushButton::clicked, this, [this]() { requestFodMode(false, true); });
  if (overview)
  {
    overview_direct_start_button_ = start;
    overview_direct_stop_button_ = stop;
  }
  else
  {
    direct_start_button_ = start;
    direct_stop_button_ = stop;
  }
  layout->addWidget(start);
  layout->addWidget(stop);
  layout->addWidget(createMetricRow(QStringLiteral("状态"),
      &values_[overview ? "overview_direct_status" : "vision_direct_status"]));
  auto* note = new QLabel(QStringLiteral(
      "无需发送 GPS 目标。点击即升杆 3 秒并启动清扫，选择下半画面最近的有效 FOD，"
      "以 0.6 m/s 靠近；无目标时停车等待。完成穿越后停清扫、收杆，自动倒退 1.5 米复查。"
      "请留出车后空间；停止或完成后保持停车。"), panel);
  note->setWordWrap(true);
  note->setStyleSheet(QStringLiteral("color:#d8b46a;font-size:10pt;padding:4px;"));
  layout->addWidget(note);
  return panel;
}

QWidget* MainWindow::buildPlaceholderPage(const QString& title, const QString& subtitle,
                                           const QStringList& planned_items)
{
  auto* page = new QWidget(this);
  auto* root = new QVBoxLayout(page);
  root->setContentsMargins(42, 34, 42, 34);
  auto* heading = new QLabel(title, page);
  heading->setStyleSheet(QStringLiteral("font-size:24pt;font-weight:700;color:#f1f5f9;"));
  auto* subheading = new QLabel(subtitle, page);
  subheading->setStyleSheet(QStringLiteral("font-size:12pt;color:#8fa0b5;"));
  root->addWidget(heading);
  root->addWidget(subheading);
  root->addSpacing(22);
  auto* group = new QGroupBox(QStringLiteral("预留接口与显示区域"), page);
  auto* group_layout = new QVBoxLayout(group);
  for (const QString& item : planned_items)
  {
    auto* row = new QLabel(QStringLiteral("●  ") + item, group);
    row->setStyleSheet(QStringLiteral("font-size:12pt;color:#c3cfdd;padding:10px;"));
    group_layout->addWidget(row);
  }
  root->addWidget(group);
  root->addStretch();
  return page;
}

QWidget* MainWindow::buildLogPage()
{
  auto* page = new QWidget(this);
  auto* root = new QVBoxLayout(page);
  root->setContentsMargins(18, 14, 18, 14);
  full_bag_ = new FullBagPanel(page);
  root->addWidget(full_bag_);
  root->addWidget(createMetricRow(QStringLiteral("转向自检"), &values_["steering_detail"]));
  connect(full_bag_, &FullBagPanel::operationEvent, this, &MainWindow::appendEvent);
  connect(full_bag_, &FullBagPanel::settled, this, [this]() {
    recorder_error_ = false;  // An older mode1 error must not mask this recording's result.
    if (close_after_recording_)
      QTimer::singleShot(0, this, &QWidget::close);
  });
  auto* explanation = new QTextBrowser(page);
  explanation->setHtml(QStringLiteral(
      "<h2>操作台运行原则</h2>"
      "<p>界面整合 RViz、GPS、相机、YOLO11 与安全模式控制；导航和底盘安全链仍由"
      "现有 ROS 节点执行。</p>"
      "<ul><li>ROS master 或任何业务节点缺失时，界面仍会打开并显示离线状态。</li>"
      "<li>界面发布导航目标、取消 GoalID 和误差重置，但从不发布 <code>/cmd_vel</code>。</li>"
      "<li>视觉行驶调用原 GPS 配合回收或独立相机回收服务；GPS 暂停、"
      "停车确认与恢复均由安全仲裁器完成。</li>"
      "<li>内嵌 RViz 的 2D Nav Goal 是局部地图目标；经纬度目标使用综合页输入框。</li>"
      "</ul>"));
  explanation->setMaximumHeight(220);
  root->addWidget(explanation);
  log_events_ = new QPlainTextEdit(page);
  log_events_->setReadOnly(true);
  log_events_->setMaximumBlockCount(1000);
  log_events_->setPlaceholderText(QStringLiteral("操作台事件日志"));
  root->addWidget(log_events_, 1);
  return page;
}

void MainWindow::setStatus(const QString& key, Health health, const QString& state,
                           const QString& detail)
{
  auto it = status_cards_.find(key);
  if (it == status_cards_.end())
    return;
  const QString accent = statusColor(health);
  const QString background = statusBackground(health);
  it->second.frame->setStyleSheet(
      QStringLiteral("QFrame { background:%1; border:1px solid %2; border-radius:7px; }")
          .arg(background, accent));
  it->second.state->setStyleSheet(QStringLiteral("color:%1;border:0;background:transparent;")
                                      .arg(accent));
  it->second.detail->setStyleSheet(QStringLiteral("color:#aab5c3;border:0;background:transparent;"));
  it->second.state->setText(state);
  it->second.detail->setText(detail);
  it->second.frame->setToolTip(state + QStringLiteral(" · ") + detail);
}

void MainWindow::appendEvent(const QString& text, bool warning)
{
  const QString prefix = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss")) +
                         (warning ? QStringLiteral("  [警告] ") : QStringLiteral("  "));
  const QString line = prefix + text;
  if (overview_events_)
    overview_events_->appendPlainText(line);
  if (log_events_)
    log_events_->appendPlainText(line);
}

void MainWindow::requestMasterProbe()
{
  if (master_probe_watcher_.isRunning() || !ros::ok())
    return;
  master_probe_watcher_.setFuture(QtConcurrent::run([]() {
    MasterProbeResult result;
    result.online = ros::master::check();
    if (!result.online)
      return result;
    double latitude = 0.0;
    double longitude = 0.0;
    if (ros::param::get("/gps/origin_lat", latitude) &&
        ros::param::get("/gps/origin_lon", longitude) && std::isfinite(latitude) &&
        std::isfinite(longitude))
    {
      result.has_origin = true;
      result.origin_latitude = latitude;
      result.origin_longitude = longitude;
      double yaw = 0., degrees = 0.;
      ros::param::get("/gps_long_range_goal_manager/yaw_offset",yaw);
      ros::param::get("/gps_long_range_goal_manager/yaw_offset_deg",degrees);
      result.map_yaw = yaw + degrees*kPi/180.;
    }
    return result;
  }));
}

void MainWindow::handleMasterProbeFinished()
{
  const MasterProbeResult result = master_probe_watcher_.result();
  const bool restored = result.online && !previous_probe_online_;
  const bool lost = !result.online && previous_probe_online_;
  // RViz initialization processes Qt events. Record this transition first so
  // another master probe cannot re-enter it and create a second RViz frame.
  previous_probe_online_ = result.online;
  master_online_ = result.online;
  has_origin_ = result.has_origin;
  origin_latitude_ = result.origin_latitude;
  origin_longitude_ = result.origin_longitude;
  map_yaw_ = result.map_yaw;

  if (restored)
  {
    // A restarted ROS master invalidates RViz's old topic registrations. Rebuild
    // the embedded frame after connectivity returns so its displays subscribe
    // against the new master instead of remaining on a frozen last frame.
    if (rviz_initialized_ && rviz_frame_)
    {
      if (rviz_panels_button_)
        rviz_panels_button_->setEnabled(false);
      rviz_layout_->removeWidget(rviz_frame_);
      delete rviz_frame_;
      rviz_frame_ = nullptr;
      rviz_initialized_ = false;
      rviz_placeholder_ = new QLabel(
          QStringLiteral("ROS master 已恢复，正在重新加载 RViz……"), rviz_host_);
      rviz_placeholder_->setAlignment(Qt::AlignCenter);
      rviz_placeholder_->setStyleSheet(
          QStringLiteral("background:#0b1119;border:1px solid #2b3a4e;border-radius:8px;"
                         "color:#718096;font-size:14pt;"));
      rviz_layout_->insertWidget(0,rviz_placeholder_,1);
    }
    appendEvent(QStringLiteral("ROS master 已连接，正在注册界面订阅与发布接口。"));
    setupRosInterfaces();
  }
  else if (lost)
  {
    appendEvent(QStringLiteral("ROS master 连接中断；界面继续运行并保留最后一次数据。"), true);
  }
}

void MainWindow::setupRosInterfaces()
{
  if (!master_online_ || !ros::ok())
    return;
  // Starting a spinner calls ros::start(), which registers /rosout. Delay it until the
  // master is reachable; otherwise that registration retries forever before the Qt
  // window can become interactive.
  if (!spinner_)
  {
    // RViz uses the global callback queue for GUI-thread scene updates.
    // Spinning that queue here lets a background thread delete Ogre objects
    // while the GUI is rendering them. Keep telemetry on its own queue.
    spinner_.reset(new ros::AsyncSpinner(2, &telemetry_callback_queue_));
    spinner_->start();
  }
  shutdownRosInterfaces();
  node_.reset(new ros::NodeHandle("~"));
  node_->setCallbackQueue(&telemetry_callback_queue_);
  node_->param("enable_rviz", enable_rviz_, true);
  std::string camera_driver;
  node_->param<std::string>("camera_driver", camera_driver, "zed");
  camera_controls_tabs_->setCurrentIndex(camera_driver == "hikrobot" ? 1 : 0);
  const std::string default_rviz =
      ros::package::getPath("autolabor_operator_gui") + "/config/operator_navigation.rviz";
  node_->param<std::string>("rviz_config", rviz_config_path_, default_rviz);

  fix_subscriber_ = node_->subscribe("/gps/fix", 10, &MainWindow::fixCallback, this);
  gga_subscriber_ = node_->subscribe<std_msgs::String>(
      "/gps/gga_quality", 1, [this](const std_msgs::String::ConstPtr& msg) {
        const auto quality = QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        telemetry_.gga_quality = quality;
        telemetry_.gga_received_at = ros::WallTime::now();
      });
  heading_subscriber_ = node_->subscribe("/gps/heading", 10, &MainWindow::headingCallback, this);
  odom_subscriber_ = node_->subscribe("/gps/odom", 20, &MainWindow::odomCallback, this);
  error_current_subscriber_ =
      node_->subscribe("/gps/static_error/current", 10, &MainWindow::errorCurrentCallback, this);
  error_rms_subscriber_ =
      node_->subscribe("/gps/static_error/rms", 10, &MainWindow::errorRmsCallback, this);
  error_max_subscriber_ =
      node_->subscribe("/gps/static_error/max", 10, &MainWindow::errorMaxCallback, this);
  error_std_x_subscriber_ =
      node_->subscribe("/gps/static_error/std_x", 10, &MainWindow::errorStdXCallback, this);
  error_std_y_subscriber_ =
      node_->subscribe("/gps/static_error/std_y", 10, &MainWindow::errorStdYCallback, this);
  error_summary_subscriber_ =
      node_->subscribe("/gps/static_error/summary", 10, &MainWindow::errorSummaryCallback, this);
  can_subscriber_ = node_->subscribe("/canbus_msg", 100, &MainWindow::canCallback, this);
  const auto subscribeWheel = [this](const char* topic, SteeringSample SteeringInput::*field,
                                     double scale) {
    return node_->subscribe<std_msgs::Float64>(topic, 1,
        [this, field, scale](const std_msgs::Float64::ConstPtr& msg) {
          std::lock_guard<std::mutex> lock(snapshot_mutex_);
          telemetry_.steering.*field = {msg->data * scale, ros::SteadyTime::now().toSec()};
        });
  };
  steering_angle_subscriber_ = subscribeWheel("/m2_driver/wheel_angle", &SteeringInput::angle, 180.0 / kPi);
  steering_left_subscriber_ = subscribeWheel("/m2_driver/left_wheel_vel", &SteeringInput::left, 1.0);
  steering_right_subscriber_ = subscribeWheel("/m2_driver/right_wheel_vel", &SteeringInput::right, 1.0);
  steering_command_subscriber_ = node_->subscribe<geometry_msgs::Twist>(
      "/cmd_vel", 1, [this](const geometry_msgs::Twist::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        telemetry_.steering.linear = {msg->linear.x, ros::SteadyTime::now().toSec()};
        telemetry_.steering.angular = msg->angular.z;
      });
  scan_subscriber_ = node_->subscribe("/scan", 10, &MainWindow::scanCallback, this);
  navigation_subscriber_ =
      node_->subscribe("/move_base/status", 10, &MainWindow::navigationCallback, this);
  rabbit_status_subscriber_ = node_->subscribe(
      "/rabbitmq_bridge/status", 10, &MainWindow::rabbitStatusCallback, this);
  platform_status_subscriber_ = node_->subscribe(
      "/fod_platform/status", 10, &MainWindow::platformStatusCallback, this);
  platform_inbox_subscriber_ = node_->subscribe(
      "/fod_platform/inbox", 100, &MainWindow::platformInboxCallback, this);
  remote_target_subscriber_ = node_->subscribe(
      "/rabbitmq_bridge/latest_target", 10, &MainWindow::remoteTargetCallback, this);
  camera_image_subscriber_ =
      node_->subscribe("/fod_camera/image_raw", 1, &MainWindow::cameraImageCallback, this);
  debug_image_subscriber_ =
      node_->subscribe("/fod/debug/image", 1, &MainWindow::debugImageCallback, this);
  detections_subscriber_ =
      node_->subscribe("/fod/detections", 2, &MainWindow::detectionsCallback, this);
  mode_state_subscriber_ = node_->subscribe(
      "/fod_navigation_mode/state", 10, &MainWindow::modeStateCallback, this);
  mode_status_subscriber_ = node_->subscribe(
      "/fod_navigation_mode/status", 10, &MainWindow::modeStatusCallback, this);
  visual_state_subscriber_ = node_->subscribe(
      "/fod_visual_servo/state", 10, &MainWindow::visualStateCallback, this);
  visual_status_subscriber_ = node_->subscribe(
      "/fod_visual_servo/status", 10, &MainWindow::visualStatusCallback, this);
  diagnostics_subscriber_ =
      node_->subscribe("/diagnostics", 30, &MainWindow::diagnosticsCallback, this);

  if (enable_rviz_ && !platform_panel_only_ && !direct_panel_only_ &&
      rviz_config_path_.find("operator_indoor.rviz")==std::string::npos) {
    camera_info_subscriber_ = node_->subscribe<sensor_msgs::CameraInfo>(
        "/fod_camera/camera_info",1,[this](const sensor_msgs::CameraInfo::ConstPtr& info) {
          std::lock_guard<std::mutex> lock(snapshot_mutex_);
          telemetry_.camera_info=info;
        });
    overview_publisher_=node_->advertise<visualization_msgs::MarkerArray>("/fod_overview/markers",1);
  }
  goal_publisher_ = node_->advertise<sensor_msgs::NavSatFix>("/gps/goal_fix", 10, false);
  cancel_publisher_ = node_->advertise<actionlib_msgs::GoalID>("/move_base/cancel", 10, false);
  error_reset_publisher_ = node_->advertise<std_msgs::Empty>("/gps/static_error/reset", 1, false);
  ros_interfaces_ready_ = true;
  appendEvent(QStringLiteral("ROS 接口已注册；缺失业务节点不会阻塞界面。"));
  setupEmbeddedRviz();
}

void MainWindow::setupEmbeddedRviz()
{
  if (rviz_initialized_ || !rviz_layout_)
    return;
  if (!enable_rviz_)
  {
    if (rviz_placeholder_)
      rviz_placeholder_->setText(QStringLiteral("已通过 enable_rviz:=false 禁用嵌入式 RViz"));
    return;
  }
  // A tab can be selected while ROS startup is still in progress. Showing a
  // child of a hidden tab does not map an X11 window; defer Ogre until the
  // final host is actually on screen.
  if (!rviz_host_->isVisible())
  {
    QTimer::singleShot(250, this, &MainWindow::setupEmbeddedRviz);
    return;
  }
  try
  {
    if (rviz_placeholder_)
    {
      rviz_layout_->removeWidget(rviz_placeholder_);
      delete rviz_placeholder_;
      rviz_placeholder_ = nullptr;
    }
    rviz_host_->setAttribute(Qt::WA_NativeWindow);
    (void)rviz_host_->winId();
    rviz_frame_ = new rviz::VisualizationFrame(rviz_host_);
    rviz_frame_->setWindowFlags(Qt::Widget);
    rviz_frame_->setAttribute(Qt::WA_NativeWindow);
    rviz_frame_->setSplashPath(QString());
    rviz_frame_->setShowChooseNewMaster(false);
    // Attach and expose the final host before Ogre captures its native X11
    // window. Initializing a hidden, unattached frame can leave the embedded
    // viewport black even though standalone RViz and the ROS data work.
    rviz_layout_->insertWidget(0,rviz_frame_,1);
    rviz_frame_->show();
    rviz_initialized_ = true;  // initialize() processes Qt events.
    rviz_layout_->activate();
    (void)rviz_frame_->winId();
    QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
    rviz_frame_->initialize(QString::fromStdString(rviz_config_path_));
    if (rviz_frame_->getManager())
      overview_tf_=rviz_frame_->getManager()->getTF2BufferPtr();
    bool found_left_dock = false;
    for (QDockWidget* dock : rviz_frame_->findChildren<QDockWidget*>())
    {
      if (rviz_frame_->dockWidgetArea(dock) == Qt::LeftDockWidgetArea)
      {
        dock->hide();
        found_left_dock = true;
      }
    }
    rviz_frame_->setHideButtonVisibility(false);
    if (rviz_panels_button_)
    {
      rviz_panels_button_->setEnabled(found_left_dock);
      rviz_panels_button_->setText(QStringLiteral("显示 RViz 调试面板"));
    }
    if (rviz_frame_->menuBar())
      rviz_frame_->menuBar()->hide();
    if (rviz_frame_->statusBar())
      rviz_frame_->statusBar()->hide();
    if (rviz_placeholder_)
    {
      rviz_layout_->removeWidget(rviz_placeholder_);
      rviz_placeholder_->deleteLater();
      rviz_placeholder_ = nullptr;
    }
    appendEvent(QStringLiteral("嵌入式 RViz 已加载：") + QString::fromStdString(rviz_config_path_));
  }
  catch (const std::exception& error)
  {
    rviz_initialized_ = false;
    appendEvent(QStringLiteral("RViz 加载失败：") + QString::fromLocal8Bit(error.what()), true);
    if (rviz_frame_)
    {
      rviz_frame_->deleteLater();
      rviz_frame_ = nullptr;
    }
    if (rviz_placeholder_)
      rviz_placeholder_->setText(QStringLiteral("RViz 加载失败；其他功能仍可使用"));
  }
}

void MainWindow::toggleRvizPanels()
{
  if (!rviz_frame_)
    return;
  QList<QDockWidget*> left_docks;
  bool any_visible = false;
  for (QDockWidget* dock : rviz_frame_->findChildren<QDockWidget*>())
  {
    if (rviz_frame_->dockWidgetArea(dock) != Qt::LeftDockWidgetArea)
      continue;
    left_docks.push_back(dock);
    any_visible = any_visible || dock->isVisible();
  }
  const bool show = !any_visible;
  for (QDockWidget* dock : left_docks)
    dock->setVisible(show);
  if (rviz_panels_button_)
    rviz_panels_button_->setText(show ? QStringLiteral("隐藏 RViz 调试面板")
                                      : QStringLiteral("显示 RViz 调试面板"));
}

void MainWindow::shutdownRosInterfaces()
{
  ros_interfaces_ready_ = false;
  fix_subscriber_.shutdown();
  gga_subscriber_.shutdown();
  heading_subscriber_.shutdown();
  odom_subscriber_.shutdown();
  error_current_subscriber_.shutdown();
  error_rms_subscriber_.shutdown();
  error_max_subscriber_.shutdown();
  error_std_x_subscriber_.shutdown();
  error_std_y_subscriber_.shutdown();
  error_summary_subscriber_.shutdown();
  can_subscriber_.shutdown();
  steering_angle_subscriber_.shutdown();
  steering_left_subscriber_.shutdown();
  steering_right_subscriber_.shutdown();
  steering_command_subscriber_.shutdown();
  steering_check_ = SteeringCheck();
  scan_subscriber_.shutdown();
  navigation_subscriber_.shutdown();
  rabbit_status_subscriber_.shutdown();
  platform_status_subscriber_.shutdown();
  platform_inbox_subscriber_.shutdown();
  remote_target_subscriber_.shutdown();
  overview_publisher_.shutdown();
  overview_tf_.reset();
  previous_markers_.clear();
  camera_info_subscriber_.shutdown();
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    telemetry_.steering = {};
    telemetry_.camera_info.reset();
    telemetry_.gga_quality = {};
    telemetry_.gga_received_at = ros::WallTime();
  }
  camera_image_subscriber_.shutdown();
  debug_image_subscriber_.shutdown();
  detections_subscriber_.shutdown();
  mode_state_subscriber_.shutdown();
  mode_status_subscriber_.shutdown();
  visual_state_subscriber_.shutdown();
  visual_status_subscriber_.shutdown();
  diagnostics_subscriber_.shutdown();
  goal_publisher_.shutdown();
  cancel_publisher_.shutdown();
  error_reset_publisher_.shutdown();
  node_.reset();
}

void MainWindow::fixCallback(const sensor_msgs::NavSatFix::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.fix_received = true;
  telemetry_.fix = *msg;
  telemetry_.fix_received_at = ros::WallTime::now();
}

void MainWindow::headingCallback(const std_msgs::Float64::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.heading = { true, msg->data, ros::WallTime::now() };
}

void MainWindow::odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.odom_received = true;
  telemetry_.odom = *msg;
  telemetry_.odom_received_at = ros::WallTime::now();
}

void MainWindow::errorCurrentCallback(const std_msgs::Float64::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.error_current = { true, msg->data, ros::WallTime::now() };
}

void MainWindow::errorRmsCallback(const std_msgs::Float64::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.error_rms = { true, msg->data, ros::WallTime::now() };
}

void MainWindow::errorMaxCallback(const std_msgs::Float64::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.error_max = { true, msg->data, ros::WallTime::now() };
}

void MainWindow::errorStdXCallback(const std_msgs::Float64::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.error_std_x = { true, msg->data, ros::WallTime::now() };
}

void MainWindow::errorStdYCallback(const std_msgs::Float64::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.error_std_y = { true, msg->data, ros::WallTime::now() };
}

void MainWindow::errorSummaryCallback(const std_msgs::String::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.error_summary = msg->data;
  telemetry_.error_summary_received_at = ros::WallTime::now();
}

void MainWindow::canCallback(const autolabor_canbus_driver::CanBusMessage::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.can_received = true;
  telemetry_.can = *msg;
  telemetry_.can_received_at = ros::WallTime::now();
}

void MainWindow::scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.scan_received = true;
  telemetry_.scan_sample_count = msg->ranges.size();
  telemetry_.scan_received_at = ros::WallTime::now();
}

void MainWindow::navigationCallback(const actionlib_msgs::GoalStatusArray::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.navigation_received = true;
  telemetry_.navigation = *msg;
  telemetry_.navigation_received_at = ros::WallTime::now();
}

void MainWindow::platformInboxCallback(const std_msgs::String::ConstPtr& msg)
{
  const QJsonObject packet = QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
  QMetaObject::invokeMethod(this, [this, packet]() {
    platform_messages_->receive(packet);
    platform_work_->receiveRecoveryMessage(packet, platform_session_start_ns_);
    detector_reports_->receiveDetectorReport(packet, platform_session_start_ns_);
  }, Qt::QueuedConnection);
}

void MainWindow::platformStatusCallback(const std_msgs::String::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.platform_status_received = true;
  telemetry_.platform_status = msg->data;
  telemetry_.platform_status_received_at = ros::WallTime::now();
}

void MainWindow::rabbitStatusCallback(
    const autolabor_operator_msgs::RabbitMqStatus::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.rabbit_status_received = true;
  telemetry_.rabbit_status = *msg;
  telemetry_.rabbit_status_received_at = ros::WallTime::now();
}

void MainWindow::remoteTargetCallback(
    const autolabor_operator_msgs::RemoteTarget::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.remote_target_received = true;
  telemetry_.remote_target = *msg;
  telemetry_.remote_target_received_at = ros::WallTime::now();
}

void MainWindow::cameraImageCallback(const sensor_msgs::Image::ConstPtr& msg)
{
  const ros::WallTime now = ros::WallTime::now();
  bool convert_preview = false;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    telemetry_.camera_received = true;
    telemetry_.camera_width = msg->width;
    telemetry_.camera_height = msg->height;
    telemetry_.camera_encoding = msg->encoding;
    telemetry_.camera_received_at = now;
    const bool debug_is_fresh = telemetry_.debug_image_received &&
                                !telemetry_.debug_image.isNull() &&
                                wallAge(telemetry_.debug_image_received_at) <= 1.0;
    const bool review = !telemetry_.raw_review_started_at.isZero() &&
                        wallAge(telemetry_.mode_status_received_at) <= kFreshModeSeconds;
    if ((!debug_is_fresh || review) &&
        (last_raw_preview_conversion_.isZero() ||
         (now - last_raw_preview_conversion_).toSec() >= (debug_is_fresh ? 0.10 : 0.03)))
    {
      last_raw_preview_conversion_ = now;
      convert_preview = true;
    }
  }
  if (!convert_preview)
    return;
  QImage preview;
  if (!imageMessageToQImage(*msg, &preview))
    return;
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.raw_preview = preview;
  telemetry_.raw_preview_received_at = now;
}

void MainWindow::debugImageCallback(const sensor_msgs::Image::ConstPtr& msg)
{
  const ros::WallTime now = ros::WallTime::now();
  bool convert_preview = false;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    if (last_debug_preview_conversion_.isZero() ||
        (now - last_debug_preview_conversion_).toSec() >= 0.03)
    {
      last_debug_preview_conversion_ = now;
      convert_preview = true;
    }
  }
  if (!convert_preview)
    return;
  QImage preview;
  if (!imageMessageToQImage(*msg, &preview))
    return;
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.debug_image = preview;
  telemetry_.debug_image_received = true;
  telemetry_.debug_image_received_at = now;
}

void MainWindow::detectionsCallback(
    const autolabor_fod_msgs::FodDetectionArray::ConstPtr& msg)
{
  const ros::WallTime now = ros::WallTime::now();
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  if (telemetry_.detections_received)
  {
    const double interval = (now - telemetry_.detections_received_at).toSec();
    if (interval > 0.001 && interval < 5.0)
    {
      const double sample_fps = 1.0 / interval;
      const double filtered_fps = telemetry_.detection_fps.received
                                      ? 0.80 * telemetry_.detection_fps.value +
                                            0.20 * sample_fps
                                      : sample_fps;
      telemetry_.detection_fps = { true, filtered_fps, now };
    }
  }
  telemetry_.detections_received = true;
  telemetry_.detections = *msg;
  telemetry_.detections_received_at = now;
}

void MainWindow::modeStateCallback(const std_msgs::String::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.mode_state_received = true;
  telemetry_.mode_state = msg->data;
  telemetry_.mode_state_received_at = ros::WallTime::now();
}

void MainWindow::modeStatusCallback(const std_msgs::String::ConstPtr& msg)
{
  const bool review = needsRawReview(QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object());
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  const auto now = ros::WallTime::now();
  if (!review)
    telemetry_.raw_review_started_at = ros::WallTime();
  else if (telemetry_.raw_review_started_at.isZero() ||
           wallAge(telemetry_.mode_status_received_at) > kFreshModeSeconds)
    telemetry_.raw_review_started_at = now;
  telemetry_.mode_status_received = true;
  telemetry_.mode_status = msg->data;
  telemetry_.mode_status_received_at = now;
}

void MainWindow::visualStateCallback(const std_msgs::String::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.visual_state_received = true;
  telemetry_.visual_state = msg->data;
  telemetry_.visual_state_received_at = ros::WallTime::now();
}

void MainWindow::visualStatusCallback(const std_msgs::String::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  telemetry_.visual_status_received = true;
  telemetry_.visual_status = msg->data;
  telemetry_.visual_status_received_at = ros::WallTime::now();
}

void MainWindow::diagnosticsCallback(const diagnostic_msgs::DiagnosticArray::ConstPtr& msg)
{
  const ros::WallTime now = ros::WallTime::now();
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  for (const auto& status : msg->status)
  {
    DiagnosticSnapshot* output = nullptr;
    if (status.name.find("fod_vision/detector") != std::string::npos)
      output = &telemetry_.detector_diagnostic;
    else if (status.name.find("fod_vision/image_quality_controller") !=
             std::string::npos)
      output = &telemetry_.image_quality_diagnostic;
    if (!output)
      continue;
    output->received = true;
    output->level = status.level;
    output->message = status.message;
    output->values.clear();
    for (const auto& value : status.values)
      output->values[value.key] = value.value;
    output->received_at = now;
  }
}

TelemetrySnapshot MainWindow::snapshot() const
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  return telemetry_;
}

double MainWindow::wallAge(const ros::WallTime& stamp)
{
  if (stamp.isZero())
    return std::numeric_limits<double>::infinity();
  return std::max(0.0, (ros::WallTime::now() - stamp).toSec());
}

double MainWindow::yawFromQuaternion(const geometry_msgs::Quaternion& q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

QString MainWindow::navigationState(const actionlib_msgs::GoalStatusArray& status)
{
  if (status.status_list.empty())
    return QStringLiteral("空闲");
  const auto& last = status.status_list.back();
  switch (last.status)
  {
    case actionlib_msgs::GoalStatus::PENDING:
      return QStringLiteral("等待执行");
    case actionlib_msgs::GoalStatus::ACTIVE:
      return QStringLiteral("执行中");
    case actionlib_msgs::GoalStatus::PREEMPTED:
      return QStringLiteral("已取消");
    case actionlib_msgs::GoalStatus::SUCCEEDED:
      return QStringLiteral("已到达");
    case actionlib_msgs::GoalStatus::ABORTED:
      return QStringLiteral("已中止");
    case actionlib_msgs::GoalStatus::REJECTED:
      return QStringLiteral("已拒绝");
    case actionlib_msgs::GoalStatus::PREEMPTING:
      return QStringLiteral("取消中");
    case actionlib_msgs::GoalStatus::RECALLING:
      return QStringLiteral("召回中");
    case actionlib_msgs::GoalStatus::RECALLED:
      return QStringLiteral("已召回");
    case actionlib_msgs::GoalStatus::LOST:
      return QStringLiteral("状态丢失");
    default:
      return QStringLiteral("未知");
  }
}

QString MainWindow::ageText(double age_seconds)
{
  if (!std::isfinite(age_seconds))
    return QStringLiteral("未收到");
  if (age_seconds < 1.0)
    return QStringLiteral("%1 ms").arg(age_seconds * 1000.0, 0, 'f', 0);
  return QStringLiteral("%1 s").arg(age_seconds, 0, 'f', 1);
}

bool MainWindow::imageMessageToQImage(const sensor_msgs::Image& message, QImage* image)
{
  if (!image || message.width == 0 || message.height == 0 || message.step == 0 ||
      message.width > static_cast<unsigned int>(std::numeric_limits<int>::max()) ||
      message.height > static_cast<unsigned int>(std::numeric_limits<int>::max()) ||
      message.step > static_cast<unsigned int>(std::numeric_limits<int>::max()))
    return false;
  if (message.height > std::numeric_limits<std::size_t>::max() / message.step ||
      message.data.size() < static_cast<std::size_t>(message.height) * message.step)
    return false;

  const int width = static_cast<int>(message.width);
  const int height = static_cast<int>(message.height);
  const int step = static_cast<int>(message.step);
  if (message.encoding == sensor_msgs::image_encodings::BGR8)
  {
    if (static_cast<std::size_t>(message.step) <
        static_cast<std::size_t>(message.width) * 3U)
      return false;
    const QImage wrapped(message.data.data(), width, height, step, QImage::Format_RGB888);
    *image = wrapped.rgbSwapped();
    return !image->isNull();
  }
  if (message.encoding == sensor_msgs::image_encodings::RGB8)
  {
    if (static_cast<std::size_t>(message.step) <
        static_cast<std::size_t>(message.width) * 3U)
      return false;
    const QImage wrapped(message.data.data(), width, height, step, QImage::Format_RGB888);
    *image = wrapped.copy();
    return !image->isNull();
  }
  if (message.encoding == sensor_msgs::image_encodings::MONO8)
  {
    if (message.step < message.width)
      return false;
    const QImage wrapped(message.data.data(), width, height, step, QImage::Format_Grayscale8);
    *image = wrapped.copy();
    return !image->isNull();
  }
  return false;
}

void MainWindow::refreshCameraPreview()
{
  TelemetrySnapshot data;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    data.debug_image = telemetry_.debug_image;
    data.debug_image_received_at = telemetry_.debug_image_received_at;
    data.raw_preview = telemetry_.raw_preview;
    data.raw_preview_received_at = telemetry_.raw_preview_received_at;
    data.mode_status = telemetry_.mode_status;
    data.mode_status_received_at = telemetry_.mode_status_received_at;
    data.raw_review_started_at = telemetry_.raw_review_started_at;
  }
  const bool debug_preview_fresh = !data.debug_image.isNull() &&
                                   wallAge(data.debug_image_received_at) <=
                                       kFreshDetectionSeconds;
  const bool raw_preview_fresh = !data.raw_preview.isNull() &&
                                 wallAge(data.raw_preview_received_at) <=
                                     kFreshCameraSeconds;
  QImage selected_preview;
  QString preview_source = QStringLiteral("无新鲜画面");
  if (debug_preview_fresh)
  {
    selected_preview = data.debug_image;
    preview_source = QStringLiteral("YOLO11 标注 /fod/debug/image");
  }
  else if (raw_preview_fresh)
  {
    selected_preview = data.raw_preview;
    preview_source = QStringLiteral("相机原图 /fod_camera/image_raw");
  }
  const bool fresh_mode = wallAge(data.mode_status_received_at) <= kFreshModeSeconds;
  const QJsonObject recovery = QJsonDocument::fromJson(QByteArray::fromStdString(data.mode_status)).object();
  const QJsonArray inspection_roi = recovery.value("verification_roi").toArray();
  const auto draw_boundaries = [&]() {
    if (selected_preview.isNull() || !fresh_mode || !recovery.value("group_profile").toBool() ||
        inspection_roi.size() != 4)
      return;
    selected_preview = selected_preview.copy();
    QPainter painter(&selected_preview);
    painter.setPen(QPen(QColor(255, 215, 30), 3));
    const double x = inspection_roi[0].toDouble()*selected_preview.width();
    const double y = inspection_roi[1].toDouble()*selected_preview.height();
    painter.drawRect(QRectF(x, y, (inspection_roi[2].toDouble()-inspection_roi[0].toDouble())*selected_preview.width(),
                          (inspection_roi[3].toDouble()-inspection_roi[1].toDouble())*selected_preview.height()));
    painter.drawText(QPointF(x+5, y-8), QStringLiteral("中央复查区"));
    const auto side = recovery.value("verification_side_roi").toArray();
    if (side.size() == 4 && side[0].toDouble(-1.) >= 0. && side[2].toDouble(2.) <= 1. &&
        side[0].toDouble() < inspection_roi[0].toDouble() && side[2].toDouble() > inspection_roi[2].toDouble())
    {
      painter.setPen(QPen(QColor(117, 224, 255), 2, Qt::DashLine));
      painter.drawRect(QRectF(side[0].toDouble()*selected_preview.width(), side[1].toDouble()*selected_preview.height(),
                              (side[2].toDouble()-side[0].toDouble())*selected_preview.width(),
                              (side[3].toDouble()-side[1].toDouble())*selected_preview.height()));
    }
  };
  const bool review = fresh_mode && !data.raw_review_started_at.isZero();
  if (!review || overview_camera_preview_->isVisible())
    draw_boundaries();
  updateImageLabel(overview_camera_preview_, selected_preview,
                   QStringLiteral("等待相机或 YOLO11 新鲜画面"));
  if (review)
  {
    const auto frame = reviewPreview(data.raw_preview, wallAge(data.raw_preview_received_at),
                                     data.debug_image, wallAge(data.debug_image_received_at),
                                     wallAge(data.raw_review_started_at));
    selected_preview = frame.image;
    preview_source = frame.source;
    if (vision_camera_preview_->isVisible())
      draw_boundaries();
  }
  updateImageLabel(vision_camera_preview_, selected_preview,
                   review ? preview_source : QStringLiteral("等待 /fod/debug/image 或 /fod_camera/image_raw"));
  values_["vision_image_source"]->setText(preview_source);

}

void MainWindow::refreshOverviewMap(const TelemetrySnapshot& data, const QJsonObject& platform,
                                    const QJsonObject& selectedGroup)
{
  auto tf=overview_tf_.lock();
  const bool enabled=master_online_ && ros_interfaces_ready_ && overview_publisher_ &&
                     rviz_initialized_ && tf;
  map_key_->setVisible(enabled);
  if (!enabled) return;
  OverviewInput input;
  input.haveOrigin=has_origin_;
  input.latitude=origin_latitude_;
  input.longitude=origin_longitude_;
  input.mapYaw=map_yaw_;
  if (data.odom_received && wallAge(data.odom_received_at)<1.) input.odom=&data.odom;
  input.camera=data.camera_info.get();
  geometry_msgs::TransformStamped mount;
  if (input.camera && !input.camera->header.frame_id.empty()) {
    try {
      // Reuse RViz's TF cache. This lookup never waits on a ROS callback.
      mount=tf->lookupTransform("base_link",input.camera->header.frame_id,ros::Time(0));
      input.lens=&mount.transform;
    } catch (const tf2::TransformException&) {
      // Show GPS points while the lens TF is unavailable.
    }
    input.imageLive=data.camera_received && wallAge(data.camera_received_at)<=kFreshCameraSeconds &&
                    data.camera_width==input.camera->width && data.camera_height==input.camera->height;
  }
  input.targets=overviewTargets(platform,selectedGroup,fod_targets_panel_->selectedTarget());
  if (show_library_->isChecked()) input.library=fod_targets_panel_->savedTargets();
  auto scene=makeOverview(input);
  scene.removeExpired(previous_markers_);
  if (map_caption_->text()!=scene.caption) map_caption_->setText(scene.caption);
  map_caption_->setToolTip(scene.detail);
  overview_publisher_.publish(scene.markers);
}

void MainWindow::refreshSteering(const SteeringInput& input)
{
  const auto result = steering_check_.evaluate(input, ros::SteadyTime::now().toSec());
  auto* badge = values_["steering_check"];
  const auto style = QStringLiteral("QLabel {background:%1; color:%2; border:1px solid %2;"
                                    "padding:2px 10px; border-radius:6px; font-weight:600;}")
                         .arg(statusBackground(result.health), statusColor(result.health));
  if (badge->styleSheet() != style)
    badge->setStyleSheet(style);
  badge->setText(QStringLiteral("转向自检 · ") + result.title);
  badge->setToolTip(result.detail);
  badge->setAccessibleDescription(result.detail);
  values_["steering_detail"]->setText(result.detail);
  if (result.logEvent)
    appendEvent(QStringLiteral("转向自检 · ") + result.detail, result.health != Health::Good);
}

void MainWindow::refreshUi()
{
  // RViz normally pumps the global queue on the GUI thread. Keep optional
  // panels responsive in the no-RViz console too, using the same GUI thread.
  if (ros_interfaces_ready_ && !rviz_initialized_)
    ros::getGlobalCallbackQueue()->callAvailable(ros::WallDuration(0));
  const TelemetrySnapshot data = snapshot();
  refreshSteering(master_online_ && ros_interfaces_ready_ ? data.steering : SteeringInput{});
  const ModeStatusView mode_status =
      data.mode_status_received ? parseModeStatus(data.mode_status) : ModeStatusView();
  const QString mode_state = mode_status.valid && !mode_status.state.isEmpty()
                                 ? mode_status.state
                                 : QString::fromStdString(data.mode_state);
  const double mode_age = data.mode_status_received
                              ? wallAge(data.mode_status_received_at)
                              : wallAge(data.mode_state_received_at);
  const bool visual_fresh = data.visual_status_received &&
                            wallAge(data.visual_status_received_at) <= kFreshModeSeconds;
  const QJsonObject visual_status = visual_fresh ? QJsonDocument::fromJson(
      QByteArray::fromStdString(data.visual_status)).object() : QJsonObject();
  const QJsonObject platform = QJsonDocument::fromJson(
      QByteArray::fromStdString(data.platform_status)).object();
  const bool platform_fresh = data.platform_status_received && wallAge(data.platform_status_received_at) <= 5.0;
  const QJsonObject batch = platform.value("group_task").toObject();
  const PickupNotice pickup = pickupNotice(
      mode_age <= kFreshModeSeconds ? mode_status.details : QJsonObject(), visual_status,
      platform_fresh ? batch : QJsonObject());
  auto* banner = values_["pickup_notice"];
  const bool compact_panel = platform_panel_only_ || direct_panel_only_;
  const QString banner_text = pickup.text.isEmpty() ? QStringLiteral("GPS NAVIGATION · FIELD TEST CONSOLE")
                                                    : pickup.text;
  const QString style = pickup.review ? QStringLiteral("color:#ffadaf; font-weight:700;") :
                        pickup.attention ? QStringLiteral("color:#ffd27e; font-weight:600;") :
                        pickup.text.isEmpty() ? QString() : QStringLiteral("color:#90e7db;");
  if (banner->styleSheet() != style)
    banner->setStyleSheet(style);
  banner->setVisible(!compact_panel || !pickup.text.isEmpty());
  banner->setText(banner->fontMetrics().elidedText(banner_text, Qt::ElideRight, banner->contentsRect().width()));
  banner->setToolTip(pickup.text.toHtmlEscaped());
  banner->setAccessibleDescription(pickup.text);
  setStatus("ros", master_online_ ? Health::Good : Health::Bad,
            master_online_ ? QStringLiteral("在线") : QStringLiteral("离线"),
            master_online_ ? QStringLiteral("master 可达") : QStringLiteral("后台重试"));

  const double can_age = wallAge(data.can_received_at);
  if (!data.can_received)
    setStatus("can", Health::Idle, QStringLiteral("无数据"), QStringLiteral("/canbus_msg"));
  else if (can_age <= 1.0)
    setStatus("can", Health::Good, QStringLiteral("正常"), ageText(can_age));
  else
    setStatus("can", Health::Bad, QStringLiteral("超时"), ageText(can_age));

  const double fix_age = wallAge(data.fix_received_at);
  const double now = ros_interfaces_ready_ ? ros::Time::now().toSec() : 0.;
  const bool fix_current = master_online_ && data.fix_received && fix_age <= 2.0 &&
      !data.fix.header.stamp.isZero() && std::abs(now - data.fix.header.stamp.toSec()) <= 2.0;
  const auto gnss = gnssStatus(data.gga_quality, wallAge(data.gga_received_at), now,
                               data.fix_received, fix_current,
                               data.fix.status.status >= sensor_msgs::NavSatStatus::STATUS_FIX);
  setStatus("gnss", gnss.health, gnss.state, gnss.detail);

  const double heading_age = wallAge(data.heading.received_at);
  if (!data.heading.received)
    setStatus("heading", Health::Idle, QStringLiteral("无数据"), QStringLiteral("/gps/heading"));
  else if (heading_age <= 2.0)
    setStatus("heading", Health::Good, numberOrDash(data.heading.value, 1) + QStringLiteral("°"),
              ageText(heading_age));
  else
    setStatus("heading", Health::Bad, QStringLiteral("超时"), ageText(heading_age));

  const double scan_age = wallAge(data.scan_received_at);
  if (!data.scan_received)
    setStatus("scan", Health::Idle, QStringLiteral("无数据"), QStringLiteral("/scan"));
  else if (scan_age <= 1.5)
    setStatus("scan", Health::Good, QStringLiteral("正常"),
              QStringLiteral("%1 点").arg(data.scan_sample_count));
  else
    setStatus("scan", Health::Bad, QStringLiteral("超时"), ageText(scan_age));

  const double nav_age = wallAge(data.navigation_received_at);
  const QString nav_state = navigationState(data.navigation);
  if (!data.navigation_received)
    setStatus("nav", Health::Idle, QStringLiteral("未启动"), QStringLiteral("move_base"));
  else if (nav_age > 2.0)
    setStatus("nav", Health::Bad, QStringLiteral("超时"), ageText(nav_age));
  else
    setStatus("nav", Health::Good, nav_state, ageText(nav_age));

  if (!data.mode_state_received && !data.mode_status_received)
    setStatus("mode", Health::Idle, QStringLiteral("未启动"),
              QStringLiteral("视觉模式可选"));
  else if (mode_age > kFreshModeSeconds)
    setStatus("mode", Health::Bad, QStringLiteral("状态超时"), ageText(mode_age));
  else if (pickup.review)
    setStatus("mode", Health::Bad, QStringLiteral("待复核"), QStringLiteral("请现场确认"));
  else if (mode_status.sweep_cleanup_pending)
    setStatus("mode", Health::Warning, QStringLiteral("机构收尾"), mode_status.sweep_status);
  else if (mode_state == QStringLiteral("GPS_ACTIVE"))
    setStatus("mode", Health::Good, QStringLiteral("导航"),
              mode_status.recovery_armed
                  ? (mode_status.recovery_sweep_ready ? QStringLiteral("GPS 清扫中 / 等待 FOD")
                                                     : QStringLiteral("相机回收等待中"))
                  : QStringLiteral("视觉待机"));
  else if (mode_state == QStringLiteral("FOD_ACTIVE"))
    setStatus("mode", Health::Warning, QStringLiteral("视觉"), QStringLiteral("导航休眠"));
  else if (mode_state == QStringLiteral("FOD_VERIFY"))
    setStatus("mode", Health::Warning, QStringLiteral("倒退复查"), mode_status.reason);
  else if (mode_state == QStringLiteral("FOD_COMPLETE_STOP") &&
           !mode_status.verification.value(QStringLiteral("result")).toString().isEmpty())
  {
    const QString result = mode_status.verification.value(QStringLiteral("result")).toString();
    setStatus("mode", result == QStringLiteral("PASSED") ? Health::Good : Health::Warning,
              result == QStringLiteral("PASSED") ? QStringLiteral("复查通过") :
              result == QStringLiteral("FOD_REMAINS") ? QStringLiteral("仍有残留") : QStringLiteral("未判定"),
              mode_status.reason);
  }
  else if (mode_state == QStringLiteral("FOD_ABORTED") ||
           mode_state == QStringLiteral("FAULT_STOP"))
    setStatus("mode", Health::Bad, QStringLiteral("停车"), modeDisplayName(mode_state));
  else
    setStatus("mode", Health::Warning, QStringLiteral("切换中"), modeDisplayName(mode_state));

  const double camera_age = wallAge(data.camera_received_at);
  if (!data.camera_received)
    setStatus("camera", Health::Idle, QStringLiteral("未启动"), QStringLiteral("可选模块"));
  else if (camera_age > kFreshCameraSeconds)
    setStatus("camera", Health::Bad, QStringLiteral("断流"), ageText(camera_age));
  else
    setStatus("camera", Health::Good, QStringLiteral("在线"),
              QStringLiteral("%1×%2").arg(data.camera_width).arg(data.camera_height));

  const double detections_age = wallAge(data.detections_received_at);
  if (!data.detections_received)
    setStatus("yolo", Health::Idle, QStringLiteral("未启动"), QStringLiteral("YOLO11"));
  else if (detections_age > kFreshDetectionSeconds)
    setStatus("yolo", Health::Bad, QStringLiteral("超时"), ageText(detections_age));
  else
    setStatus("yolo", Health::Good,
              QStringLiteral("%1 目标").arg(data.detections.detections.size()),
              QStringLiteral("%1 ms").arg(data.detections.inference_ms, 0, 'f', 1));

  const double rabbit_age = wallAge(data.rabbit_status_received_at);
  const auto is_session_receipt = [this](const QJsonObject& item, const char* field) {
    return item.value(field).toDouble() >= platform_session_start_ns_;
  };
  const bool inbox_mode = platform.value("message_mode").toString() == QStringLiteral("targets_and_control");
  QJsonObject task = platform.value(inbox_mode ? "link" : "task").toObject();
  if (inbox_mode && !is_session_receipt(task, "received_ns")) task = QJsonObject();
  const QString task_state = task.value("state").toString();
  const std::map<QString, QString> task_labels = {
    {"QUEUED", QStringLiteral("等待执行")}, {"RUNNING", QStringLiteral("执行中")},
    {"COMPLETED", QStringLiteral("流程完成")}, {"FAILED", QStringLiteral("执行失败")},
    {"CANCELED", QStringLiteral("已取消")}, {"CANCELING", QStringLiteral("停车收尾中")},
    {"INTERRUPTED", QStringLiteral("已中断")}, {"READY", QStringLiteral("待接收")},
    {"PENDING", QStringLiteral("待保存")}, {"SAVED", QStringLiteral("已保存目标")},
    {"PROCESSING", QStringLiteral("处理中")}, {"PAUSED", QStringLiteral("当前任务已暂停")},
    {"RESUMED", QStringLiteral("已继续当前任务")}, {"GUIDANCE_SENT", QStringLiteral("引导已启动")},
    {"RELEASED", QStringLiteral("停车点已放行")}
  };
  const auto task_label = task_labels.find(task_state);
  values_["platform_connection"]->setText(
      QStringLiteral("%1 · %2").arg(!platform_fresh ? QStringLiteral("未连接或状态过期") :
          platform.value("connected").toBool() ? QStringLiteral("已连接") : QStringLiteral("正在连接"))
          .arg(inbox_mode ? QStringLiteral("实时接收引导和 FOD 点") : QStringLiteral("旧任务模式")));
  const bool gps_reporting = platform.value("position_publishing").toBool();
  const bool platform_simulation = platform.value("simulation").toBool();
  values_["platform_counts"]->setText(QStringLiteral("已上报 %1 条 · 收到 %2 条 · %3")
      .arg(platform.value("published_count").toInt()).arg(platform.value("received_count").toInt())
      .arg(!platform_fresh ? QStringLiteral("等待通信状态") : gps_reporting ?
           (platform_simulation ? QStringLiteral("回收车 · 模拟位置上报中") : QStringLiteral("位置上报中")) :
           platform.value("gps_available").toBool() ? QStringLiteral("上报暂停") : QStringLiteral("等待有效实时 GPS")));
  values_["platform_mission"]->setText(task.value(inbox_mode ? "identifier" : "mission_id").toString(QStringLiteral("暂无消息编号")));
  values_["platform_progress"]->setText(inbox_mode ? QStringLiteral("%1 · 本条消息 %2 个%3点")
      .arg(task_label == task_labels.end() ? QStringLiteral("待接收") : task_label->second)
      .arg(task.value("points").toArray().size()).arg(task.value("kind").toString() == QStringLiteral("route") ? QStringLiteral("路由") : QStringLiteral(" FOD ")) : QStringLiteral("%1 · 第 %2 / %3 点 · 等待 %4 个任务")
      .arg(task_label == task_labels.end() ? QStringLiteral("待任务") : task_label->second)
      .arg(task.value("point_index").toInt()).arg(task.value("point_count").toInt()).arg(task.value("pending_count").toInt()));
  values_["platform_reason"]->setText((platform_simulation ? QStringLiteral("模拟位置；启停只记录。") : QString()) +
                                      (platform.value("navigation").toObject().value("remote_paused").toBool() ? QStringLiteral("车辆暂停中，目标保留。") : QString()) +
                                      task.value("reason").toString(QStringLiteral("等待 FOD 点或启停命令")));
  QStringList platform_rows;
  int platform_index = 0;
  for (const QJsonValue& value : task.value("points").toArray())
  {
    const QJsonObject point = value.toObject();
    platform_rows << QStringLiteral("%1  纬度 %2  经度 %3  · %4")
        .arg(++platform_index).arg(point.value("latitude").toDouble(), 0, 'f', 8)
        .arg(point.value("longitude").toDouble(), 0, 'f', 8)
        .arg(inbox_mode ? point.value("name").toString() : task.value("recovery").toBool() ? QStringLiteral("导航并回收") : QStringLiteral("GPS 导航"));
  }
  const QString platform_text = platform_rows.join('\n');
  if (platform_points_->toPlainText() != platform_text)
    platform_points_->setPlainText(platform_text);
  platform_cancel_->setEnabled(true);
  QJsonObject latest_fod = platform.value("latest_fod").toObject();
  if (!is_session_receipt(latest_fod, "received_ns")) latest_fod = QJsonObject();
  const QJsonArray groups = latest_fod.isEmpty() ? QJsonArray() : platform.value("groups").toArray();
  values_["platform_latest_fod"]->setText(latest_fod.isEmpty() ? QStringLiteral("等待平台向 FOD-102 下发目标") :
      QStringLiteral("%1 · %2 · %3 组 / %4 点 · %5")
          .arg(QDateTime::fromMSecsSinceEpoch(static_cast<qint64>(latest_fod.value("received_ns").toDouble() / 1e6))
                   .toString(QStringLiteral("HH:mm:ss.zzz")))
          .arg(latest_fod.value("source").toString() == QStringLiteral("local_cache") ?
               QStringLiteral("最近本地数据已恢复，监听更新") : QStringLiteral("最新收到的数据"))
          .arg(latest_fod.value("group_count").toInt()).arg(latest_fod.value("point_count").toInt())
          .arg(latest_fod.value("state").toString() == QStringLiteral("SAVED") ?
               QStringLiteral("已保存") : latest_fod.value("reason").toString()));
  const QString group_signature = QString::fromUtf8(QJsonDocument(groups).toJson(QJsonDocument::Compact));
  if (group_signature != platform_groups_signature_)
  {
    const QString previous = platform_groups_->currentData().toString();
    platform_groups_->clear();
    for (const QJsonValue& value : groups)
    {
      const QJsonObject group = value.toObject();
      platform_groups_->addItem(QStringLiteral("%1 · 第 %2 组 · %3 个 FOD")
          .arg(group.value("identifier").toVariant().toString()).arg(group.value("group").toInt()+1)
          .arg(group.value("points").toArray().size()), group.value("key").toString());
    }
    const int selected = platform_groups_->findData(previous);
    if (selected >= 0) platform_groups_->setCurrentIndex(selected);
    platform_groups_signature_ = group_signature;
  }
  const bool batch_active = batch.value("active").toBool();
  const QJsonObject running_group = batch.value("group").toObject();
  if (running_group.value("source").toString() == QStringLiteral("qt_fod_target") &&
      (batch_active || is_session_receipt(batch, "started_ns")))
    fod_targets_panel_->showRecoveryStatus(running_group.value("identifier").toString() +
                                           QStringLiteral(" · ") + batch.value("reason").toString());
  const QJsonObject route_task = platform.value("route_task").toObject();
  const bool route_active = route_task.value("active").toBool();
  const QJsonObject detector = platform.value("detector_queue").toObject();
  const bool detector_enabled = detector.value("enabled").toBool();
  const bool listening = detector.value("listening").toBool();
  const int pending = detector.value("pending").toInt();
  const QJsonValue first_id = detector.value("next_id");
  const auto home = platform.value("return_home").toObject();
  const bool manual_return_task = running_group.value("source").toString() == QStringLiteral("manual_return");
  const bool manual_return = home.value("active").toBool() || (batch_active && manual_return_task);
  const bool canceling_fod = batch_active && batch.value("cancel_fod_requested").toBool();
  platform_cancel_fod_->refresh(platform, platform_fresh, platform_group_request_pending_ || platform_route_request_pending_,
                                platform_session_start_ns_);
  const bool can_request = platform_fresh && !platform_simulation && detector.contains("listening") && !platform_group_request_pending_;
  platform_first_start_->setProperty("reportId", first_id.toVariant());
  platform_first_start_->setEnabled(can_request && !manual_return && !canceling_fod && listening && !detector_enabled && first_id.isDouble());
  platform_queue_edit_->setEnabled(can_request && !detector.value("pending_order").toArray().isEmpty());
  platform_detector_toggle_->setProperty("enabledForReports", listening);
  platform_detector_toggle_->setText(listening ? QStringLiteral("关闭联调") : QStringLiteral("开启联调"));
  platform_detector_toggle_->setEnabled(can_request);
  const bool detector_running = batch_active && running_group.value("source").toString() == QStringLiteral("platform_assignment");
  QStringList detector_status{platform.value("connected").toBool() ? QStringLiteral("平台在线") : QStringLiteral("平台离线")};
  if (manual_return && listening) detector_status << QStringLiteral("新派单排队，返航后手动启动");
  else if (canceling_fod) detector_status << QStringLiteral("取消中，等待停车收尾");
  else if (detector_enabled) detector_status << QStringLiteral("后续自动回收");
  else if (!listening) detector_status << QStringLiteral("联调已关闭");
  else if (pending) detector_status << QStringLiteral("待手动启动 %1（队列 #%2）")
      .arg(platformFodLabel(detector.value("next_point").toObject())).arg(first_id.toInt());
  else detector_status << QStringLiteral("等待首个派单");
  if (platform.value("navigation").toObject().value("remote_paused").toBool()) detector_status << QStringLiteral("远端制动中");
  values_["platform_detector_queue"]->setText(!platform_fresh || !detector.contains("listening") ?
      QStringLiteral("等待联调服务") : detector_status.join(QStringLiteral(" · ")));
  const auto heartbeat = platform.value("confirmed_heartbeat").toObject();
  const auto last_result = platform.value("last_fod_result").toObject();
  QString heartbeat_text = platformHeartbeatText(heartbeat);
  if (!last_result.isEmpty() && (heartbeat.value("fod_id") != last_result.value("fod_id") ||
      heartbeat.value("status") != last_result.value("status") || heartbeat.value("error_code") != last_result.value("error_code")))
    heartbeat_text += QStringLiteral("　上一结果：") + platformHeartbeatText(last_result);
  values_["platform_fod_heartbeat"]->setText(platform_fresh ? heartbeat_text : QStringLiteral("等待平台状态"));
  platform_groups_->setEnabled(!batch_active);
  const bool can_start_group = pending == 0 && platform_fresh && platform.value("group_execution_available").toBool() &&
      !platform_simulation && !batch_active && !route_active && !platform_group_request_pending_ && platform_groups_->currentIndex() >= 0;
  platform_group_start_->setEnabled(can_start_group);
  platform_group_sync_start_->setEnabled(can_start_group && platform.value("group_sync_waypoint").isObject());
  platform_group_start_->setText(platform_simulation ? QStringLiteral("离车通信演示 · 不执行回收") : QStringLiteral("启动本组相机回收"));
  platform_group_stop_->setEnabled(platform_fresh && batch_active && !platform_group_request_pending_);
  platform_group_stop_->setText(manual_return ? QStringLiteral("停止返航") : QStringLiteral("停止本组"));
  const bool batch_matches_selection = !manual_return_task && running_group.value("key").toString() ==
      platform_groups_->currentData().toString();
  values_["platform_group_status"]->setText(manual_return ? QStringLiteral("正在返回首个远程回收任务出发点") :
      batch.isEmpty() || (!batch_active && !batch_matches_selection) ?
      (pending ? QStringLiteral("平台派单已排队，当前队首见上方联调区") : QStringLiteral("选择最新消息中的一组，点击后开始")) :
      QStringLiteral("%1 · 第 %2/%3 点 · 成功 %4，失败 %5")
      .arg(batch.value("reason").toString()).arg(batch.value("point_index").toInt()).arg(batch.value("point_count").toInt())
      .arg(batch.value("success_count").toInt()).arg(batch.value("failed_count").toInt()));
  QJsonObject selected_group;
  for (const QJsonValue& value : groups)
    if (value.toObject().value("key").toString() == platform_groups_->currentData().toString()) selected_group = value.toObject();
  refreshOverviewMap(data, platform_fresh && !platform_simulation ? platform : QJsonObject(),
                     platform_fresh && !platform_simulation ? selected_group : QJsonObject());
  const QJsonArray latest_points = selected_group.value("points").toArray();
  const bool fresh_fix = data.fix_received && fix_age <= 2.0 && !data.fix.header.stamp.isZero() &&
      data.fix.status.status >= sensor_msgs::NavSatStatus::STATUS_FIX &&
      std::abs((ros::Time::now() - data.fix.header.stamp).toSec()) <= 2.0;
  platform_work_->showRecovery(platform, platform_fresh);
  platform_work_->setPosition(fresh_fix, data.fix.latitude, data.fix.longitude);
  detector_reports_->setPosition(fresh_fix, data.fix.latitude, data.fix.longitude);
  const auto distance = [&](const QJsonObject& p) {
    return platformTargetDistance(p, fresh_fix, data.fix.latitude, data.fix.longitude);
  };
  platform_return_home_->refresh(platform, platform_fresh, platform_group_request_pending_ || platform_route_request_pending_,
                                 distance(home));
  // A new inbox message changes the next selection, not the running task's
  // immutable point list or its displayed execution results.
  if (batch_active) selected_group = batch.value("group").toObject();
  const bool showing_run = selected_group.value("key") == batch.value("group").toObject().value("key");
  const QJsonArray group_points = selected_group.value("points").toArray();
  QJsonArray order = showing_run ? batch.value("plan").toObject().value("order").toArray() : QJsonArray();
  if (order.isEmpty()) for (int i=0; i<group_points.size(); ++i) order.append(i);
  QStringList group_rows;
  if (manual_return) group_rows << QStringLiteral("返航点 · %1").arg(distance(home));
  else if (batch_active) group_rows << (detector_enabled ? QStringLiteral("正在回收当前目标，平台后续派单按序排队") :
                                                     QStringLiteral("当前执行组已锁定；新收到的数据留待下一次启动"));
  if (showing_run && batch.value("return_to_origin").toBool(true) && !batch.value("plan").toObject().isEmpty())
  {
    const QJsonObject plan = batch.value("plan").toObject();
    group_rows << (plan.value("exact").toBool() ? QStringLiteral("按当前地图计算最短闭合顺序（含返航）") :
                                                   QStringLiteral("优化访问顺序；实际路线由导航规划"));
  }
  for (int i=0; i<order.size(); ++i)
  {
    const int original = order[i].toInt();
    if (original < 0 || original >= group_points.size()) continue;
    const QJsonObject point = group_points[original].toObject();
    QString result = QStringLiteral("待执行");
    if (showing_run)
    {
      for (const QJsonValue& value : batch.value("results").toArray())
        if (value.toObject().value("original_index").toInt() == original)
          result = value.toObject().value("success").toBool() ? QStringLiteral("复查通过") : QStringLiteral("两次失败，已跳过");
      if (batch.value("pickup_review_required").toBool() && batch.value("original_index").toInt(-1) == original)
        result = platform_fresh && batch.value("owns_status").toBool()
                     ? QStringLiteral("停车待现场确认") : QStringLiteral("回收结果未确认");
    }
    const QString label = platformFodLabel(point);
    group_rows << QStringLiteral("%1 → 原序 %2  %3经度 %4  纬度 %5  · %6  [%7]").arg(i+1).arg(original+1)
        .arg(label.isEmpty() ? QString() : label + QStringLiteral("  "))
        .arg(point.value("longitude").toDouble(),0,'f',8).arg(point.value("latitude").toDouble(),0,'f',8)
        .arg(distance(point)).arg(result);
  }
  if (platform_group_points_->toPlainText() != group_rows.join('\n'))
    platform_group_points_->setPlainText(group_rows.join('\n'));
  QJsonObject latest_route;
  for (const QJsonValue& value : platform.value("routes").toArray())
  {
    const QJsonObject route = value.toObject();
    if (is_session_receipt(route, "received_ns")) latest_route = route;
  }
  // The latest receipt is selectable, while a running route stays visible
  // independently of when this console opened.
  const QJsonArray routes = latest_route.isEmpty() ? QJsonArray() : QJsonArray{latest_route};
  const QString route_signature = QString::fromUtf8(QJsonDocument(routes).toJson(QJsonDocument::Compact));
  if (route_signature != platform_routes_signature_)
  {
    const QString previous = platform_routes_->currentData().toString();
    platform_routes_->clear();
    for (const QJsonValue& value : routes)
    {
      const QJsonObject route = value.toObject();
      platform_routes_->addItem(QStringLiteral("%1 · %2 个路由点")
          .arg(route.value("identifier").toVariant().toString()).arg(route.value("points").toArray().size()),
          route.value("key").toString());
    }
    const int selected = platform_routes_->findData(previous);
    if (selected >= 0) platform_routes_->setCurrentIndex(selected);
    platform_routes_signature_ = route_signature;
  }
  platform_routes_->setEnabled(!route_active);
  platform_route_start_->setEnabled(platform_fresh && platform.value("route_execution_available").toBool() &&
      !platform_simulation && !route_active && !batch_active && !platform_route_request_pending_ && platform_routes_->currentIndex() >= 0);
  platform_route_stop_->setEnabled(platform_fresh && route_active && !platform_route_request_pending_);
  const QJsonObject running_route = route_task.value("route").toObject();
  const bool show_route_task = route_active || is_session_receipt(route_task, "started_ns");
  values_["platform_route_status"]->setText(!show_route_task ? QStringLiteral("等待新路线消息") :
      QStringLiteral("%1 · 第 %2/%3 点").arg(route_task.value("reason").toString())
      .arg(route_task.value("point_index").toInt()).arg(route_task.value("point_count").toInt()));
  QJsonObject selected_route;
  for (const QJsonValue& value : routes)
    if (value.toObject().value("key").toString() == platform_routes_->currentData().toString()) selected_route = value.toObject();
  if (route_active) selected_route = running_route;
  const bool route_is_run = show_route_task && selected_route.value("key") == running_route.value("key");
  QStringList route_rows;
  const QJsonArray route_points = selected_route.value("points").toArray();
  QStringList distances;
  if (batch_active) {
    const bool returning = batch.value("state").toString() == QStringLiteral("RETURNING");
    QJsonObject point = manual_return ? home : batch.value(returning ? "origin" : "current_point").toObject();
    if (point.isEmpty()) point = batch.value("sync_waypoint").toObject();
    if (point.isEmpty() && !order.isEmpty()) point = group_points.at(order.first().toInt()).toObject();
    const QString label = returning ? QStringLiteral("返航点") :
        (detector_running ? running_group.value("identifier").toString() : QStringLiteral("当前目标"));
    if (!point.isEmpty()) distances << label + " " + distance(point);
  } else if (route_active && !route_points.isEmpty()) {
    QJsonObject point = route_task.value("current_point").toObject();
    if (point.isEmpty()) point = route_points.first().toObject();
    distances << QStringLiteral("当前路由点 ") + distance(point);
  }
  if (detector.value("next_point").isObject()) {
    const auto next = detector.value("next_point").toObject();
    distances << QStringLiteral("%1 %2（队列 #%3） %4")
        .arg(!manual_return && !canceling_fod && listening && !detector_enabled ? QStringLiteral("待启动首点") : QStringLiteral("待收"), platformFodLabel(next))
        .arg(first_id.toInt()).arg(distance(next));
  }
  const QJsonObject detector_latest = detector.value("latest").toObject();
  if (is_session_receipt(detector_latest, "received_ns") &&
      detector_latest.value("received_ns").toDouble() >= latest_fod.value("received_ns").toDouble())
    distances << QStringLiteral("最新派单 %1（队列 #%2） %3").arg(platformFodLabel(detector_latest.value("point").toObject()))
        .arg(detector_latest.value("id").toInt())
        .arg(distance(detector_latest.value("point").toObject()));
  else if (!latest_points.isEmpty())
    distances << (latest_points.size() == 1 ? QStringLiteral("最新 FOD ") : QStringLiteral("最新所选组首点 ")) +
        distance(latest_points.first().toObject());
  else if (distances.isEmpty() && !route_points.isEmpty())
    distances << QStringLiteral("路由首点 ") + distance(route_points.first().toObject());
  values_["platform_target_distance"]->setText(!platform_fresh ? QStringLiteral("等待平台状态") :
      distances.isEmpty() ? QStringLiteral("等待目标") : distances.join(QStringLiteral("  ·  ")));
  for (int i=0; i<route_points.size(); ++i)
  {
    const QJsonObject point = route_points[i].toObject();
    QString state = QStringLiteral("待执行");
    if (route_is_run)
    {
      if (i < route_task.value("results").toArray().size()) state = QStringLiteral("已到达");
      else if (route_active && i+1 == route_task.value("point_index").toInt()) state = QStringLiteral("正在前往");
    }
    route_rows << QStringLiteral("%1 → 经度 %2  纬度 %3  · %4  [%5]").arg(i+1)
        .arg(point.value("longitude").toDouble(),0,'f',8).arg(point.value("latitude").toDouble(),0,'f',8)
        .arg(point.value("action").toString(QStringLiteral("go"))).arg(state);
  }
  if (platform_route_points_->toPlainText() != route_rows.join('\n')) platform_route_points_->setPlainText(route_rows.join('\n'));
  const auto rabbit = rabbitStatus(platform, data.platform_status_received, master_online_ && platform_fresh,
                                   data.rabbit_status_received, master_online_ && rabbit_age <= 5.0,
                                   data.rabbit_status.connected, QDateTime::currentMSecsSinceEpoch());
  setStatus("rabbit", rabbit.health, rabbit.state, rabbit.detail);

  const bool mode1_busy = recorder_.state() != QProcess::NotRunning;
  full_bag_->refresh(master_online_ && ros_interfaces_ready_, mode1_busy);
  record_button_->setEnabled(!full_bag_->busy());
  if (mode1_busy)
    setStatus("record", Health::Good, QStringLiteral("录制中"), QStringLiteral("mode1"));
  else if (recorder_error_ && !full_bag_->busy())
    setStatus("record", Health::Bad, QStringLiteral("异常"), QStringLiteral("查看日志"));
  else
  {
    const auto bag = full_bag_->status();
    setStatus("record", bag.health, bag.state, bag.detail);
  }

  const QString gps_pair = data.fix_received
                               ? QStringLiteral("%1, %2")
                                     .arg(data.fix.latitude, 0, 'f', 7)
                                     .arg(data.fix.longitude, 0, 'f', 7)
                               : QStringLiteral("--");
  values_["overview_gps"]->setText(gps_pair);
  values_["overview_heading"]->setText(data.heading.received ? numberOrDash(data.heading.value, 1)
                                                              : QStringLiteral("--"));
  if (data.odom_received)
  {
    values_["overview_xy"]->setText(
        QStringLiteral("%1, %2 m")
            .arg(data.odom.pose.pose.position.x, 0, 'f', 2)
            .arg(data.odom.pose.pose.position.y, 0, 'f', 2));
    values_["overview_speed"]->setText(numberOrDash(data.odom.twist.twist.linear.x, 2));
  }
  else
  {
    values_["overview_xy"]->setText(QStringLiteral("--"));
    values_["overview_speed"]->setText(QStringLiteral("--"));
  }
  values_["overview_nav"]->setText(data.navigation_received ? nav_state : QStringLiteral("未启动"));
  values_["overview_target"]->setText(
      data.remote_target_received && data.remote_target.available
          ? QStringLiteral("%1, %2")
                .arg(data.remote_target.latitude, 0, 'f', 7)
                .arg(data.remote_target.longitude, 0, 'f', 7)
          : QStringLiteral("无缓存目标"));
  values_["overview_error"]->setText(data.error_current.received
                                          ? numberOrDash(data.error_current.value, 3)
                                          : QStringLiteral("--"));

  const bool mode_is_available = data.mode_state_received || data.mode_status_received;
  const bool mode_is_fresh = mode_is_available && mode_age <= kFreshModeSeconds;
  const bool gps_paused = mode_status.valid
                              ? mode_status.gps_paused
                              : (mode_is_available && mode_state != QStringLiteral("GPS_ACTIVE"));
  const QString mode_name = pickup.review ? QStringLiteral("停车待现场复核")
                           : mode_status.recovery_armed
                               ? QStringLiteral("GPS 导航 / 相机回收等待中")
                               : (mode_is_available ? modeDisplayName(mode_state)
                                                    : QStringLiteral("未启动（仅 GPS）"));
  values_["overview_mode"]->setText(mode_name);
  values_["overview_gps_paused"]->setText(
      gps_paused ? QStringLiteral("休眠 / 目标保留") : QStringLiteral("运行 / 可接收目标"));


  values_["vision_camera_status"]->setText(
      !data.camera_received
          ? QStringLiteral("未收到")
          : (camera_age <= kFreshCameraSeconds
                 ? QStringLiteral("在线 · %1").arg(ageText(camera_age))
                 : QStringLiteral("断流 · %1").arg(ageText(camera_age))));
  values_["vision_camera_format"]->setText(
      data.camera_received
          ? QStringLiteral("%1 × %2 / %3")
                .arg(data.camera_width)
                .arg(data.camera_height)
                .arg(QString::fromStdString(data.camera_encoding))
          : QStringLiteral("--"));
  values_["vision_yolo_status"]->setText(
      !data.detections_received
          ? QStringLiteral("未收到")
          : (detections_age <= kFreshDetectionSeconds
                 ? QStringLiteral("推理正常 · %1").arg(ageText(detections_age))
                 : QStringLiteral("推理超时 · %1").arg(ageText(detections_age))));
  values_["vision_model"]->setText(
      data.detections_received ? QString::fromStdString(data.detections.model_name)
                               : QStringLiteral("--"));
  values_["vision_inference"]->setText(
      data.detections_received ? numberOrDash(data.detections.inference_ms, 1)
                               : QStringLiteral("--"));
  values_["vision_fps"]->setText(
      data.detection_fps.received ? numberOrDash(data.detection_fps.value, 1)
                                  : QStringLiteral("--"));
  values_["vision_detection_count"]->setText(
      data.detections_received ? QString::number(data.detections.detections.size())
                               : QStringLiteral("--"));

  if (vision_detections_)
  {
    if (!data.detections_received)
    {
      vision_detections_->setPlainText(QStringLiteral("尚未收到 /fod/detections"));
    }
    else if (data.detections.detections.empty())
    {
      vision_detections_->setPlainText(
          QStringLiteral("当前帧未检测到目标\n模型：%1\n推理：%2 ms")
              .arg(QString::fromStdString(data.detections.model_name))
              .arg(data.detections.inference_ms, 0, 'f', 1));
    }
    else
    {
      QStringList lines;
      const std::size_t shown = std::min<std::size_t>(12, data.detections.detections.size());
      for (std::size_t index = 0; index < shown; ++index)
      {
        const auto& detection = data.detections.detections[index];
        const QString distance = detection.depth_valid && std::isfinite(detection.range_m)
                                     ? QStringLiteral("距相机 %1 m").arg(detection.range_m, 0, 'f', 2)
                                     : QStringLiteral("深度暂无");
        lines << QStringLiteral("%1. %2  置信度 %3%  框 [%4, %5, %6 × %7]  #%8  %9")
                     .arg(index + 1)
                     .arg(QString::fromStdString(detection.class_name))
                     .arg(detection.confidence * 100.0, 0, 'f', 1)
                     .arg(detection.bbox.x_offset)
                     .arg(detection.bbox.y_offset)
                     .arg(detection.bbox.width)
                     .arg(detection.bbox.height)
                     .arg(detection.track_id)
                     .arg(distance);
      }
      if (shown < data.detections.detections.size())
        lines << QStringLiteral("……另有 %1 个目标")
                     .arg(data.detections.detections.size() - shown);
      vision_detections_->setPlainText(lines.join(QLatin1Char('\n')));
    }
  }

  const QString visual_state = !mode_status.visual_state.isEmpty()
                                   ? mode_status.visual_state
                                   : QString::fromStdString(data.visual_state);
  values_["vision_mode_state"]->setText(mode_name);
  values_["vision_gps_paused"]->setText(
      gps_paused ? QStringLiteral("已休眠（最终目标保留）") : QStringLiteral("活动"));
  values_["vision_servo_state"]->setText(
      visual_state.isEmpty() ? QStringLiteral("--") : visual_state);
  QString selected_target = visual_fresh ? QStringLiteral("等待锁定 FOD") : QStringLiteral("等待视觉状态更新");
  if (visual_status.value(QStringLiteral("target_locked")).toBool(false))
  {
    const double range = visual_status.value(QStringLiteral("target_range_m")).toDouble(-1.0);
    selected_target = QStringLiteral("#%1 %2 · %3%4")
                          .arg(visual_status.value(QStringLiteral("target_track_id")).toInt())
                          .arg(visual_status.value(QStringLiteral("target_class")).toString())
                          .arg(range > 0 ? QStringLiteral("距相机 %1 m").arg(range, 0, 'f', 2)
                                         : QStringLiteral("深度暂无"))
                          .arg(visual_state == QStringLiteral("COMPLETE")
                                   ? QStringLiteral("（已完成，上次测距）") : QString());
  }
  values_["vision_selected_target"]->setText(selected_target);
  QString recovery_hint = mode_status.reason.isEmpty() ? QStringLiteral("--") : mode_status.reason;
  if (mode_status.state == QStringLiteral("FOD_COMPLETE_STOP"))
    recovery_hint = QStringLiteral("本次回收行程已完成并停车，请核实实物是否收进；可直接发送下一 GPS 目标，或点击“恢复导航”继续旧路线。");
  if (mode_status.recovery_armed)
  {
    const QString distance = mode_status.final_goal_distance_m < 0.0
                                 ? QStringLiteral("等待有效 GPS 目标和定位")
                                 : QStringLiteral("距最终目标 %1 m（接管范围 %2 m）")
                                       .arg(mode_status.final_goal_distance_m, 0, 'f', 2)
                                       .arg(mode_status.recovery_radius_m, 0, 'f', 1);
    recovery_hint = distance + (mode_status.fod_target_available
        ? QStringLiteral("；已发现有效 FOD") : QStringLiteral("；等待有效 FOD")) +
        (mode_status.recovery_sweep_ready
             ? QStringLiteral("；清扫已启动、液压指令已应答，继续 GPS 导航回收")
             : (mode_status.sweep_start_requested
                    ? QStringLiteral("；清扫与液压联动尚未确认：") + mode_status.sweep_status +
                          QStringLiteral("；GPS 导航继续")
                    : QStringLiteral("；进入小于 %1 米范围即升杆 3 秒并启动清扫，当前继续 GPS 导航")
                          .arg(mode_status.recovery_radius_m, 0, 'f', 1)));
  }
  if (mode_status.gps_fallback_enabled && mode_status.state != QStringLiteral("FOD_VERIFY"))
  {
    recovery_hint += QStringLiteral("；") + mode_status.fod_gps_reason;
    if (!mode_status.fod_gps_point.isEmpty())
      recovery_hint += QStringLiteral("；FOD #%1：%2, %3；终点前延 0.8 m")
          .arg(mode_status.fod_gps_point.value(QStringLiteral("track_id")).toInt())
          .arg(mode_status.fod_gps_point.value(QStringLiteral("fod_latitude")).toDouble(), 0, 'f', 8)
          .arg(mode_status.fod_gps_point.value(QStringLiteral("fod_longitude")).toDouble(), 0, 'f', 8);
  }
  const QString verification_phase = mode_status.verification.value(QStringLiteral("phase")).toString();
  if (!verification_phase.isEmpty() && verification_phase != QStringLiteral("IDLE"))
    recovery_hint = QStringLiteral("垃圾回收判定：%1；已倒退 %2 m；最长稳定检测 %3 s；连续最多 %4 帧；%5")
        .arg(verification_phase)
        .arg(mode_status.verification.value(QStringLiteral("reverse_progress_m")).toDouble(), 0, 'f', 2)
        .arg(mode_status.verification.value(QStringLiteral("max_stable_sec")).toDouble(), 0, 'f', 2)
        .arg(mode_status.verification.value(QStringLiteral("max_consecutive_frames")).toInt())
        .arg(mode_status.verification.value(QStringLiteral("reason")).toString());
  if (mode_age > kFreshModeSeconds)
    recovery_hint = QStringLiteral("等待控制模式更新");
  if (pickup.review)
    recovery_hint = pickup.text;
  if (mode_age <= kFreshModeSeconds && mode_status.sweep_cleanup_pending)
    recovery_hint += QStringLiteral("；清扫电机关闭／液压收杆尚未全部确认：") + mode_status.sweep_status;
  values_["vision_mode_reason"]->setText(recovery_hint);
  const QString direct_status = !mode_status.direct_recovery_supported
      ? QStringLiteral("等待独立回收模块")
      : (mode_status.direct_recovery ? mode_name + QStringLiteral(" · ") + recovery_hint
                                     : QStringLiteral("待命 · 无需 GPS 目标"));
  values_["overview_direct_status"]->setText(direct_status);
  values_["vision_direct_status"]->setText(direct_status);

  const DiagnosticSnapshot& quality = data.image_quality_diagnostic;
  const double quality_age = wallAge(quality.received_at);
  if (!quality.received)
  {
    values_["quality_state"]->setText(QStringLiteral("控制器未启动（可选）"));
  }
  else if (quality_age > 3.0)
  {
    values_["quality_state"]->setText(QStringLiteral("状态超时 · %1").arg(ageText(quality_age)));
  }
  else
  {
    const bool enabled = textIsTrue(diagnosticValue(quality, "enabled", QStringLiteral("false")));
    const bool monitor_only =
        textIsTrue(diagnosticValue(quality, "monitor_only", QStringLiteral("false")));
    values_["quality_state"]->setText(
        !enabled ? QStringLiteral("已停用 / 相机原生自动")
                 : (monitor_only ? QStringLiteral("仅监测") : QStringLiteral("智能控制中")));
  }
  values_["quality_median"]->setText(diagnosticValue(quality, "median"));
  values_["quality_sharpness"]->setText(diagnosticValue(quality, "sharpness"));
  values_["quality_exposure"]->setText(diagnosticValue(quality, "exposure_time_us"));
  values_["quality_gain"]->setText(diagnosticValue(quality, "gain"));
  values_["quality_action"]->setText(diagnosticValue(quality, "action"));

  if (!manual_goal_initialized_ && data.fix_received &&
      std::isfinite(data.fix.latitude) && std::isfinite(data.fix.longitude) &&
      data.fix.latitude >= -90.0 && data.fix.latitude <= 90.0 &&
      data.fix.longitude >= -180.0 && data.fix.longitude <= 180.0)
  {
    gps_latitude_input_->setValue(data.fix.latitude);
    gps_longitude_input_->setValue(data.fix.longitude);
    manual_goal_initialized_ = true;
  }

  values_["gps_lat"]->setText(data.fix_received ? numberOrDash(data.fix.latitude, 9) : QStringLiteral("--"));
  values_["gps_lon"]->setText(data.fix_received ? numberOrDash(data.fix.longitude, 9) : QStringLiteral("--"));
  values_["gps_alt"]->setText(data.fix_received ? numberOrDash(data.fix.altitude, 2) : QStringLiteral("--"));
  values_["gps_fix_status"]->setText(gnss.qualityCode >= 0
      ? QStringLiteral("%1  ·  GGA %2").arg(gnss.state).arg(gnss.qualityCode) : gnss.state);
  values_["gps_fix_status"]->setStyleSheet(QStringLiteral("color:%1;").arg(statusColor(gnss.health)));
  values_["gps_satellites"]->setText(gnss.satellites);
  values_["gps_correction_age"]->setText(gnss.correctionAge);
  double horizontal_sigma = std::numeric_limits<double>::quiet_NaN();
  if (data.fix_received && data.fix.position_covariance_type != sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN &&
      data.fix.position_covariance[0] >= 0.0 && data.fix.position_covariance[4] >= 0.0)
    horizontal_sigma = std::sqrt(data.fix.position_covariance[0] + data.fix.position_covariance[4]);
  values_["gps_sigma"]->setText(numberOrDash(horizontal_sigma, 3));
  values_["gps_age"]->setText(ageText(fix_age));
  values_["gps_heading"]->setText(data.heading.received ? numberOrDash(data.heading.value, 2)
                                                           : QStringLiteral("--"));
  if (data.odom_received)
  {
    values_["gps_x"]->setText(numberOrDash(data.odom.pose.pose.position.x, 3));
    values_["gps_y"]->setText(numberOrDash(data.odom.pose.pose.position.y, 3));
    values_["gps_yaw"]->setText(numberOrDash(yawFromQuaternion(data.odom.pose.pose.orientation) * 180.0 / kPi, 2));
    values_["gps_linear"]->setText(numberOrDash(data.odom.twist.twist.linear.x, 3));
    values_["gps_angular"]->setText(numberOrDash(data.odom.twist.twist.angular.z, 3));
  }
  else
  {
    values_["gps_x"]->setText(QStringLiteral("--"));
    values_["gps_y"]->setText(QStringLiteral("--"));
    values_["gps_yaw"]->setText(QStringLiteral("--"));
    values_["gps_linear"]->setText(QStringLiteral("--"));
    values_["gps_angular"]->setText(QStringLiteral("--"));
  }
  values_["error_current"]->setText(data.error_current.received ? numberOrDash(data.error_current.value, 4) : QStringLiteral("--"));
  values_["error_rms"]->setText(data.error_rms.received ? numberOrDash(data.error_rms.value, 4) : QStringLiteral("--"));
  values_["error_max"]->setText(data.error_max.received ? numberOrDash(data.error_max.value, 4) : QStringLiteral("--"));
  values_["error_std_x"]->setText(data.error_std_x.received ? numberOrDash(data.error_std_x.value, 4) : QStringLiteral("--"));
  values_["error_std_y"]->setText(data.error_std_y.received ? numberOrDash(data.error_std_y.value, 4) : QStringLiteral("--"));
  values_["error_summary"]->setText(data.error_summary.empty() ? QStringLiteral("--")
                                                                : QString::fromStdString(data.error_summary));

  if (data.rabbit_status_received)
  {
    const auto& r = data.rabbit_status;
    values_["rabbit_state"]->setText(QString::fromStdString(r.connection_state));
    values_["rabbit_broker"]->setText(
        QStringLiteral("%1:%2").arg(QString::fromStdString(r.broker_host)).arg(r.broker_port));
    values_["rabbit_vhost"]->setText(QString::fromStdString(r.virtual_host));
    values_["rabbit_queue"]->setText(QString::fromStdString(r.queue_name));
    values_["rabbit_routing"]->setText(QString::fromStdString(r.routing_key));
    values_["rabbit_counts"]->setText(QStringLiteral("%1 / %2").arg(r.ready_message_count).arg(r.consumer_count));
    values_["rabbit_error"]->setText(r.last_error.empty() ? QStringLiteral("无") : QString::fromStdString(r.last_error));
    values_["rabbit_received"]->setText(QString::number(r.received_message_count));
    values_["rabbit_accepted"]->setText(QString::number(r.accepted_message_count));
    values_["rabbit_rejected"]->setText(QString::number(r.rejected_message_count));
    values_["rabbit_last_message"]->setText(
        r.last_message_stamp.isZero()
            ? QStringLiteral("未收到")
            : QString::number(std::max(0.0, (ros::Time::now() - r.last_message_stamp).toSec()), 'f', 1) +
                  QStringLiteral(" s 前"));
    values_["rabbit_cache"]->setText(r.has_cached_target ? QStringLiteral("已有缓存") : QStringLiteral("空"));
  }
  else
  {
    const char* rabbit_keys[] = { "rabbit_state", "rabbit_broker", "rabbit_vhost", "rabbit_queue",
                                  "rabbit_routing", "rabbit_counts", "rabbit_error", "rabbit_received",
                                  "rabbit_accepted", "rabbit_rejected", "rabbit_last_message", "rabbit_cache" };
    for (const char* key : rabbit_keys)
      values_[key]->setText(QStringLiteral("--"));
  }

  if (data.remote_target_received && data.remote_target.available)
  {
    const auto& t = data.remote_target;
    values_["target_available"]->setText(QStringLiteral("是"));
    values_["target_command"]->setText(
        QStringLiteral("%1 / %2").arg(QString::fromStdString(t.command), QString::fromStdString(t.device)));
    values_["target_type"]->setText(QString::number(t.target_type));
    values_["target_lat"]->setText(numberOrDash(t.latitude, 9));
    values_["target_lon"]->setText(numberOrDash(t.longitude, 9));
    values_["target_source_time"]->setText(QString::fromStdString(t.source_time));
    values_["target_url"]->setText(QString::fromStdString(t.url));
  }
  else
  {
    values_["target_available"]->setText(data.remote_target_received ? QStringLiteral("否")
                                                                     : QStringLiteral("--"));
    const char* target_keys[] = { "target_command", "target_type", "target_lat", "target_lon",
                                  "target_source_time", "target_url" };
    for (const char* key : target_keys)
      values_[key]->setText(QStringLiteral("--"));
  }

  const double odom_age = wallAge(data.odom_received_at);
  values_["test_ros"]->setText(master_online_ ? QStringLiteral("在线") : QStringLiteral("离线"));
  values_["test_origin"]->setText(
      has_origin_ ? QStringLiteral("%1, %2").arg(origin_latitude_, 0, 'f', 8).arg(origin_longitude_, 0, 'f', 8)
                  : QStringLiteral("未设置"));
  values_["test_odom"]->setText(data.odom_received ? ageText(odom_age) : QStringLiteral("未收到"));
  values_["test_goal_subscribers"]->setText(
      ros_interfaces_ready_ ? QString::number(goal_publisher_.getNumSubscribers()) : QStringLiteral("--"));
  QString gps_goal_reason;
  const bool can_send_gps_goal = gpsGoalReady(data, &gps_goal_reason);
  forward_goal_button_->setEnabled(can_send_gps_goal);
  manual_goal_button_->setEnabled(can_send_gps_goal);
  values_["manual_goal_hint"]->setText(
      can_send_gps_goal ? QStringLiteral("就绪，可发送") : gps_goal_reason);
  rabbit_publish_button_->setEnabled(master_online_ && ros_interfaces_ready_ &&
                                     data.rabbit_status_received && rabbit_age <= 5.0 &&
                                     data.rabbit_status.has_cached_target &&
                                     (!mode_is_available ||
                                      (mode_is_fresh && mode_state == QStringLiteral("GPS_ACTIVE"))));
  rabbit_clear_button_->setEnabled(master_online_ && ros_interfaces_ready_ &&
                                   data.rabbit_status_received && rabbit_age <= 5.0);

  const bool visual_inputs_ready = data.camera_received &&
                                   camera_age <= kFreshCameraSeconds &&
                                   data.detections_received &&
                                   detections_age <= kFreshDetectionSeconds &&
                                   !data.detections.detections.empty();
  const bool can_start_fod = master_online_ && ros_interfaces_ready_ && mode_is_fresh &&
                             mode_state == QStringLiteral("GPS_ACTIVE") &&
                             !mode_status.recovery_armed &&
                             (mode_status.retain_gps_route || visual_inputs_ready) && !mode_request_pending_ && !direct_stop_pending_;
  const bool can_stop_fod = master_online_ && ros_interfaces_ready_ &&
                            mode_is_available &&
                            (mode_state != QStringLiteral("GPS_ACTIVE") || mode_status.recovery_armed) &&
                            !mode_request_pending_ && !direct_stop_pending_;
  for (QPushButton* button : { overview_fod_start_button_, fod_start_button_ })
  {
    if (!button)
      continue;
    button->setEnabled(can_start_fod);
    button->setToolTip(
        can_start_fod
            ? QStringLiteral("小于 %1 米即升杆 3 秒并启动清扫、等待目标，有有效 FOD 再切入视觉伺服")
                  .arg(mode_status.recovery_radius_m, 0, 'f', 1)
            : QStringLiteral("需要导航模式就绪；已开启回收时可点击取消"));
  }
  for (QPushButton* button : { overview_fod_stop_button_, fod_stop_button_ })
    if (button)
      button->setEnabled(can_stop_fod);

  const bool direct_available = master_online_ && ros_interfaces_ready_ && mode_is_fresh &&
                                mode_status.direct_recovery_supported;
  const bool direct_restart = mode_status.direct_recovery &&
      (mode_state == QStringLiteral("FOD_COMPLETE_STOP") || mode_state == QStringLiteral("FOD_ABORTED"));
  for (QPushButton* button : { overview_direct_start_button_, direct_start_button_ })
    if (button)
      button->setEnabled(direct_available && !mode_request_pending_ && !direct_stop_pending_ &&
                         !mode_status.recovery_armed &&
                         (mode_state == QStringLiteral("GPS_ACTIVE") || direct_restart));
  for (QPushButton* button : { overview_direct_stop_button_, direct_stop_button_ })
    if (button)
      button->setEnabled(direct_available && mode_status.direct_recovery && !direct_stop_pending_);

  const bool camera_controls_available = master_online_ && ros_interfaces_ready_ &&
                                         !camera_request_pending_;
  camera_query_button_->setEnabled(camera_controls_available);
  camera_apply_button_->setEnabled(camera_controls_available);
  zed_camera_panel_->setOnline(master_online_ && ros_interfaces_ready_);
  keepout_panel_->setOnline(master_online_ && ros_interfaces_ready_);
  fod_targets_panel_->setOnline(master_online_ && ros_interfaces_ready_);
  image_quality_enable_button_->setEnabled(master_online_ && ros_interfaces_ready_);
  image_quality_disable_button_->setEnabled(master_online_ && ros_interfaces_ready_);
  record_button_->setText(recorder_.state() == QProcess::NotRunning ? QStringLiteral("开始 mode1 录包")
                                                                    : QStringLiteral("停止录包"));
}

bool MainWindow::gpsGoalReady(const TelemetrySnapshot& data, QString* reason) const
{
  auto reject = [reason](const QString& text) {
    if (reason)
      *reason = text;
    return false;
  };
  if (!master_online_ || !ros_interfaces_ready_)
    return reject(QStringLiteral("ROS 未连接"));
  if (mode_request_pending_)
    return reject(QStringLiteral("正在切换控制模式"));
  if (!has_origin_ || !std::isfinite(origin_latitude_) || !std::isfinite(origin_longitude_))
    return reject(QStringLiteral("GPS 原点未设置"));
  if (!data.odom_received || wallAge(data.odom_received_at) > 2.0)
    return reject(QStringLiteral("/gps/odom 未就绪"));
  if (!data.navigation_received || wallAge(data.navigation_received_at) > 2.0)
    return reject(QStringLiteral("move_base 未就绪"));
  if (goal_publisher_.getNumSubscribers() == 0)
    return reject(QStringLiteral("/gps/goal_fix 无订阅者"));

  if (data.mode_state_received || data.mode_status_received)
  {
    const ModeStatusView parsed =
        data.mode_status_received ? parseModeStatus(data.mode_status) : ModeStatusView();
    const QString state = parsed.valid && !parsed.state.isEmpty()
                              ? parsed.state
                              : QString::fromStdString(data.mode_state);
    const double age = data.mode_status_received ? wallAge(data.mode_status_received_at)
                                                  : wallAge(data.mode_state_received_at);
    if (age > kFreshModeSeconds)
      return reject(QStringLiteral("控制模式状态超时"));
    if (state != QStringLiteral("GPS_ACTIVE") && state != QStringLiteral("FOD_COMPLETE_STOP"))
      return reject(QStringLiteral("GPS 正在休眠，暂不接收新目标"));
  }
  if (reason)
    *reason = QStringLiteral("就绪");
  return true;
}

void MainWindow::publishGpsGoal(double latitude, double longitude, double altitude,
                                const QString& source_description)
{
  const auto publish_goal = [this, latitude, longitude, altitude, source_description]() {
    sensor_msgs::NavSatFix goal;
    goal.header.stamp = ros::Time::now();
    goal.header.frame_id = "gps";
    goal.status.status = sensor_msgs::NavSatStatus::STATUS_FIX;
    goal.status.service = sensor_msgs::NavSatStatus::SERVICE_GPS;
    goal.latitude = latitude;
    goal.longitude = longitude;
    goal.altitude = std::isfinite(altitude) ? altitude : 0.0;
    goal_publisher_.publish(goal);
    appendEvent(QStringLiteral("已发布%1：lat=%2 lon=%3")
                    .arg(source_description)
                    .arg(goal.latitude, 0, 'f', 10)
                    .arg(goal.longitude, 0, 'f', 10));
  };
  const TelemetrySnapshot data = snapshot();
  const ModeStatusView mode = data.mode_status_received
                                 ? parseModeStatus(data.mode_status) : ModeStatusView();
  const QString state = mode.valid && !mode.state.isEmpty()
                            ? mode.state : QString::fromStdString(data.mode_state);
  if (state != QStringLiteral("FOD_COMPLETE_STOP") && !mode.remote_paused)
  {
    publish_goal();
    return;
  }

  // An explicit new target replaces the retained route. Resuming that route
  // first could send the vehicle towards the previous FOD before this goal.
  mode_request_pending_ = true;
  appendEvent(QStringLiteral("准备新目标，自动解除已有远端暂停……"));
  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this,
          [this, watcher, publish_goal]() {
    const QString result = watcher->result();
    const bool success = result.startsWith(QStringLiteral("OK|"));
    mode_request_pending_ = false;
    if (success)
      publish_goal();
    else
    {
      const QString message = result.section('|', 1, -1);
      appendEvent(QStringLiteral("新 GPS 目标尚未发送：") + message, true);
      QMessageBox::warning(this, QStringLiteral("恢复导航未完成"), message);
    }
    watcher->deleteLater();
  });
  watcher->setFuture(QtConcurrent::run([remote_paused = mode.remote_paused]() {
    ros::NodeHandle node;
    if (remote_paused)
    {
      ros::ServiceClient clear = node.serviceClient<std_srvs::Trigger>(
          "/gps/long_range/clear_route", false);
      std_srvs::Trigger request;
      if (!clear.waitForExistence(ros::Duration(1.0)) || !clear.call(request))
        return QStringLiteral("ERR|清除旧 GPS 路线失败");
      if (!request.response.success)
        return QStringLiteral("ERR|") + QString::fromStdString(request.response.message);
    }
    ros::ServiceClient client = node.serviceClient<std_srvs::Trigger>(
        "/fod_navigation_mode/prepare_gps_goal", false);
    if (!client.waitForExistence(ros::Duration(1.0)))
      return QStringLiteral("ERR|新目标切换服务尚未启动");
    std_srvs::Trigger call;
    if (!client.call(call))
      return QStringLiteral("ERR|新目标切换服务调用失败");
    if (call.response.success && remote_paused)
    {
      ros::ServiceClient resume = node.serviceClient<std_srvs::SetBool>(
          "/fod_navigation_mode/set_remote_paused", false);
      std_srvs::SetBool request;
      request.request.data = false;
      if (!resume.waitForExistence(ros::Duration(1.0)) || !resume.call(request))
        return QStringLiteral("ERR|自动解除远端暂停失败");
      if (!request.response.success)
        return QStringLiteral("ERR|") + QString::fromStdString(request.response.message);
    }
    return QString(call.response.success ? QStringLiteral("OK|") : QStringLiteral("ERR|")) +
           QString::fromStdString(call.response.message);
  }));
}

void MainWindow::sendForwardGoal()
{
  const TelemetrySnapshot data = snapshot();
  QString reason;
  if (!gpsGoalReady(data, &reason))
  {
    QMessageBox::warning(this, QStringLiteral("无法发送目标"),
                         QStringLiteral("GPS 目标入口未就绪：") + reason);
    return;
  }
  const double x = data.odom.pose.pose.position.x;
  const double y = data.odom.pose.pose.position.y;
  const double yaw = yawFromQuaternion(data.odom.pose.pose.orientation);
  const double target_x = x + 8.0 * std::cos(yaw);
  const double target_y = y + 8.0 * std::sin(yaw);
  const double origin_latitude_rad = origin_latitude_ * kPi / 180.0;
  const double longitude_scale = kEarthRadiusMetres * std::cos(origin_latitude_rad);
  if (!std::isfinite(target_x) || !std::isfinite(target_y) || std::abs(longitude_scale) < 1e-6)
  {
    QMessageBox::warning(this, QStringLiteral("无法发送目标"), QStringLiteral("当前姿态或 GPS 原点无效。"));
    return;
  }

  const double latitude =
      origin_latitude_ + (target_y / kEarthRadiusMetres) * 180.0 / kPi;
  const double longitude =
      origin_longitude_ + (target_x / longitude_scale) * 180.0 / kPi;
  const double altitude =
      data.fix_received && std::isfinite(data.fix.altitude) ? data.fix.altitude : 0.0;
  publishGpsGoal(latitude, longitude, altitude,
                 QStringLiteral("车头正前方 8 m GPS 目标"));
  appendEvent(QStringLiteral("该目标的局部坐标为 (%1, %2) m")
                  .arg(target_x, 0, 'f', 2)
                  .arg(target_y, 0, 'f', 2));
}

void MainWindow::useCurrentGpsForGoal()
{
  const TelemetrySnapshot data = snapshot();
  if (!data.fix_received || !std::isfinite(data.fix.latitude) ||
      !std::isfinite(data.fix.longitude) || data.fix.latitude < -90.0 ||
      data.fix.latitude > 90.0 || data.fix.longitude < -180.0 ||
      data.fix.longitude > 180.0)
  {
    QMessageBox::information(this, QStringLiteral("当前位置不可用"),
                             QStringLiteral("尚未收到有效的 /gps/fix。"));
    return;
  }
  gps_latitude_input_->setValue(data.fix.latitude);
  gps_longitude_input_->setValue(data.fix.longitude);
  manual_goal_initialized_ = true;
  appendEvent(QStringLiteral("已将当前 GNSS 经纬度填入目标输入框（尚未发送）。"));
}

void MainWindow::sendManualGpsGoal()
{
  const TelemetrySnapshot data = snapshot();
  QString reason;
  if (!gpsGoalReady(data, &reason))
  {
    QMessageBox::warning(this, QStringLiteral("无法发送 GPS 目标"),
                         QStringLiteral("GPS 目标入口未就绪：") + reason);
    return;
  }
  const double latitude = gps_latitude_input_->value();
  const double longitude = gps_longitude_input_->value();
  if (!std::isfinite(latitude) || !std::isfinite(longitude) ||
      latitude < -90.0 || latitude > 90.0 ||
      longitude < -180.0 || longitude > 180.0)
  {
    QMessageBox::warning(this, QStringLiteral("坐标无效"),
                         QStringLiteral("纬度必须在 [-90, 90]，经度必须在 [-180, 180]。"));
    return;
  }
  const double altitude =
      data.fix_received && std::isfinite(data.fix.altitude) ? data.fix.altitude : 0.0;
  publishGpsGoal(latitude, longitude, altitude, QStringLiteral("手工输入 GPS 目标"));
}

void MainWindow::cancelNavigation()
{
  if (!master_online_ || !ros_interfaces_ready_)
  {
    QMessageBox::information(this, QStringLiteral("导航未连接"),
                             QStringLiteral("ROS master 离线，未发布取消消息。"));
    return;
  }
  actionlib_msgs::GoalID cancel;
  cancel.stamp = ros::Time(0);
  cancel.id.clear();
  cancel_publisher_.publish(cancel);
  appendEvent(QStringLiteral("已向 /move_base/cancel 发布空 GoalID（取消全部当前目标）。"), true);
}

void MainWindow::resetStaticError()
{
  if (!master_online_ || !ros_interfaces_ready_)
  {
    QMessageBox::information(this, QStringLiteral("节点未连接"),
                             QStringLiteral("ROS master 离线，未发送重置请求。"));
    return;
  }
  error_reset_publisher_.publish(std_msgs::Empty());
  appendEvent(QStringLiteral("已请求重置 GPS 静态误差参考点。"));
}

void MainWindow::publishRabbitTarget()
{
  callTriggerService("/rabbitmq_bridge/publish_latest", rabbit_publish_button_,
                     QStringLiteral("发送 RabbitMQ 缓存目标"));
}

void MainWindow::clearRabbitTarget()
{
  callTriggerService("/rabbitmq_bridge/clear_latest", rabbit_clear_button_,
                     QStringLiteral("清空 RabbitMQ 缓存目标"));
}

void MainWindow::callTriggerService(const std::string& service_name, QPushButton* button,
                                    const QString& action_name)
{
  if (!master_online_ || !ros_interfaces_ready_)
  {
    QMessageBox::information(this, QStringLiteral("服务不可用"), QStringLiteral("ROS master 当前离线。"));
    return;
  }
  button->setEnabled(false);
  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this,
          [this, watcher, button, action_name]() {
            const QString result = watcher->result();
            const bool success = result.startsWith(QStringLiteral("OK|"));
            const QString message = result.section('|', 1);
            appendEvent(action_name + QStringLiteral("：") + message, !success);
            if (!success)
              QMessageBox::warning(this, action_name, message);
            button->setEnabled(true);
            watcher->deleteLater();
          });
  watcher->setFuture(QtConcurrent::run([service_name]() {
    ros::NodeHandle node;
    ros::ServiceClient client = node.serviceClient<std_srvs::Trigger>(service_name, false);
    if (!client.waitForExistence(ros::Duration(0.5)))
      return QStringLiteral("ERR|服务未启动或未注册");
    std_srvs::Trigger call;
    if (!client.call(call))
      return QStringLiteral("ERR|服务调用失败");
    return QString(call.response.success ? QStringLiteral("OK|") : QStringLiteral("ERR|")) +
           QString::fromStdString(call.response.message);
  }));
}

void MainWindow::callSetBoolService(const std::string& service_name, bool enabled,
                                    QPushButton* button, const QString& action_name)
{
  if (!master_online_ || !ros_interfaces_ready_)
  {
    QMessageBox::information(this, QStringLiteral("服务不可用"),
                             QStringLiteral("ROS master 当前离线。"));
    return;
  }
  if (button)
    button->setEnabled(false);
  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this,
          [this, watcher, button, action_name]() {
            const QString result = watcher->result();
            const bool success = result.startsWith(QStringLiteral("OK|"));
            const QString message = result.section('|', 1, -1);
            appendEvent(action_name + QStringLiteral("：") + message, !success);
            if (!success)
              QMessageBox::warning(this, action_name, message);
            if (button)
              button->setEnabled(true);
            watcher->deleteLater();
          });
  watcher->setFuture(QtConcurrent::run([service_name, enabled]() {
    ros::NodeHandle node;
    ros::ServiceClient client = node.serviceClient<std_srvs::SetBool>(service_name, false);
    if (!client.waitForExistence(ros::Duration(0.75)))
      return QStringLiteral("ERR|服务未启动或未注册");
    std_srvs::SetBool call;
    call.request.data = enabled;
    if (!client.call(call))
      return QStringLiteral("ERR|服务调用失败");
    return QString(call.response.success ? QStringLiteral("OK|") : QStringLiteral("ERR|")) +
           QString::fromStdString(call.response.message);
  }));
}

void MainWindow::startFodMode()
{
  const TelemetrySnapshot data = snapshot();
  const ModeStatusView mode_status =
      data.mode_status_received ? parseModeStatus(data.mode_status) : ModeStatusView();
  const QString state = mode_status.valid && !mode_status.state.isEmpty()
                            ? mode_status.state
                            : QString::fromStdString(data.mode_state);
  const double mode_age = data.mode_status_received
                              ? wallAge(data.mode_status_received_at)
                              : wallAge(data.mode_state_received_at);
  const double camera_age = wallAge(data.camera_received_at);
  const double detection_age = wallAge(data.detections_received_at);
  if (!master_online_ || !ros_interfaces_ready_ || mode_request_pending_ ||
      state != QStringLiteral("GPS_ACTIVE") || mode_age > kFreshModeSeconds ||
      mode_status.recovery_armed ||
      (!mode_status.retain_gps_route &&
       (!data.camera_received || camera_age > kFreshCameraSeconds ||
        !data.detections_received || detection_age > kFreshDetectionSeconds ||
        data.detections.detections.empty())))
  {
    QMessageBox::warning(
        this, QStringLiteral("视觉模式尚未就绪"),
        QStringLiteral("需要导航模式就绪且尚未开启回收。GPS 模式可以提前开启等待；"
                       "室内单独回收需要当前相机画面和有效检测。"));
    return;
  }

  const QMessageBox::StandardButton answer = QMessageBox::question(
      this, QStringLiteral("确认启动相机控制回收"),
      QStringLiteral("回收结束后自动倒退 1.5 米，停车复查 1 秒（1～4 帧闪检不判失败）。请留出车后空间。\n\n") + (mode_status.retain_gps_route
          ? QStringLiteral("开启后继续 GPS 导航；距最终目标小于 %1 米即升出液压杆 3 秒并启动清扫。"
                           "6 米内稳定最近 FOD 将记录 GPS 位置；可见时以 0.6 m/s 视觉靠近，"
                           "丢失后导航到记录 FOD 前方 0.8 米终点。没有有效 FOD 时继续原 GPS 导航。"
                           "到达或回收完成后，停止清扫并回收液压杆 3 秒。"
                           "请确认现场具备运行条件并保持物理急停可用。\n\n是否开启？")
                .arg(mode_status.recovery_radius_m, 0, 'f', 1)
          : QStringLiteral("室内模式将暂停导航、确认停车，升出液压杆 3 秒并启动清扫，"
                           "随后切入 0.6 m/s 视觉回收。完成后停止清扫并回收液压杆 3 秒。"
                           "请确认现场具备运行条件并保持物理急停可用。\n\n是否启动？")),
      QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
  if (answer != QMessageBox::Yes)
    return;
  requestFodMode(true);
}

void MainWindow::stopFodMode()
{
  if (mode_request_pending_)
    return;
  const QMessageBox::StandardButton answer = QMessageBox::question(
      this, QStringLiteral("确认恢复路径导航"),
      QStringLiteral("取消已启动的回收时，停止清扫并回收液压杆 3 秒；等待接近目标时取消仅撤销请求。"
                     "已切入回收时先停用视觉并确认停车。"
                     "双天线模式恢复保留的 GPS 路线；"
                     "室内模式回到导航待机，局部目标需重新下发。"
                     "若仍有未完成目标，无人车可能随后继续导航。是否继续？"),
      QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
  if (answer != QMessageBox::Yes)
    return;
  requestFodMode(false);
}

void MainWindow::requestFodGroup(const QString& command, QJsonObject selection)
{
  if (platform_group_request_pending_) return;
  const bool local_target = command == QStringLiteral("start_target");
  if (command == QStringLiteral("start") || command == QStringLiteral("start_sync"))
  {
    const QString key = platform_groups_->currentData().toString();
    if (key.isEmpty()) return;
    selection.insert("key", key);
  }
  if (local_target)
    fod_targets_panel_->showRecoveryStatus(QStringLiteral("正在启动 %1 的相机回收…").arg(selection.value("name").toString()));
  platform_group_request_pending_ = true;
  platform_first_start_->setEnabled(false);
  platform_cancel_fod_->button()->setEnabled(false);
  platform_return_home_->button()->setEnabled(false);
  platform_queue_edit_->setEnabled(false);
  platform_detector_toggle_->setEnabled(false);
  platform_group_start_->setEnabled(false);
  platform_group_sync_start_->setEnabled(false);
  platform_group_stop_->setEnabled(false);
  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this, [this, watcher, local_target, command]() {
    platform_group_request_pending_ = false;
    const QString result = watcher->result();
    const bool success = result.startsWith(QStringLiteral("OK|"));
    const QString message = result.mid(success ? 3 : 4);
    if (local_target) fod_targets_panel_->showRecoveryStatus(message);
    if (!success && command == QStringLiteral("cancel_fod")) platform_cancel_fod_->requestFailed();
    const QString action = command == QStringLiteral("return_home") ? QStringLiteral("返航") :
                           command == QStringLiteral("cancel_fod") ? QStringLiteral("取消当前 FOD") :
                           command == QStringLiteral("cancel") ? QStringLiteral("停止任务") : QStringLiteral("相机回收");
    appendEvent(action + QStringLiteral("：") + message, !success);
    if (!success) QMessageBox::warning(this, action + QStringLiteral("操作未完成"), message);
    watcher->deleteLater();
  });
  watcher->setFuture(QtConcurrent::run([selection, command]() {
    ros::NodeHandle node;
    ros::ServiceClient client = node.serviceClient<autolabor_gps_keepout::KeepoutCommand>("/fod_platform/group_command", false);
    if (!client.waitForExistence(ros::Duration(1.0))) return QStringLiteral("ERR|分组任务服务未启动");
    autolabor_gps_keepout::KeepoutCommand call;
    call.request.command = command.toStdString();
    call.request.payload = QJsonDocument(selection).toJson(QJsonDocument::Compact).toStdString();
    if (!client.call(call)) return QStringLiteral("ERR|分组任务服务调用失败");
    return QString(call.response.success ? "OK|" : "ERR|") + QString::fromStdString(call.response.message);
  }));
}

void MainWindow::requestRouteTest(bool start)
{
  if (platform_route_request_pending_) return;
  const QString key = platform_routes_->currentData().toString();
  if (start && key.isEmpty()) return;
  platform_route_request_pending_ = true;
  platform_cancel_fod_->button()->setEnabled(false);
  platform_return_home_->button()->setEnabled(false);
  platform_route_start_->setEnabled(false);
  platform_route_stop_->setEnabled(false);
  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this, [this, watcher]() {
    platform_route_request_pending_ = false;
    const QString result = watcher->result();
    const bool success = result.startsWith(QStringLiteral("OK|"));
    appendEvent(QStringLiteral("路由测试：") + result.mid(success ? 3 : 4), !success);
    if (!success) QMessageBox::warning(this, QStringLiteral("路由操作未完成"), result.mid(4));
    watcher->deleteLater();
  });
  watcher->setFuture(QtConcurrent::run([key, start]() {
    ros::NodeHandle node;
    ros::ServiceClient client = node.serviceClient<autolabor_gps_keepout::KeepoutCommand>("/fod_platform/route_command", false);
    if (!client.waitForExistence(ros::Duration(1.0))) return QStringLiteral("ERR|路由任务服务未启动");
    autolabor_gps_keepout::KeepoutCommand call;
    call.request.command = start ? "start" : "cancel";
    QJsonObject selection; selection.insert("key", key);
    call.request.payload = QJsonDocument(selection).toJson(QJsonDocument::Compact).toStdString();
    if (!client.call(call)) return QStringLiteral("ERR|路由任务服务调用失败");
    return QString(call.response.success ? "OK|" : "ERR|") + QString::fromStdString(call.response.message);
  }));
}

void MainWindow::requestFodMode(bool enabled, bool direct)
{
  if (!master_online_ || !ros_interfaces_ready_ || direct_stop_pending_ ||
      (mode_request_pending_ && !(direct && !enabled)))
    return;
  if (direct && !enabled)
    direct_stop_pending_ = true;
  else
    mode_request_pending_ = true;
  for (QPushButton* button : { overview_fod_start_button_, fod_start_button_,
                               overview_fod_stop_button_, fod_stop_button_,
                               overview_direct_start_button_, direct_start_button_ })
    if (button)
      button->setEnabled(false);
  appendEvent(direct ? (enabled ? QStringLiteral("正在启动独立相机回收：暂停路径、升杆并启动清扫……")
                               : QStringLiteral("正在停止独立回收、停清扫并收杆，保持停车……"))
                    : enabled ? QStringLiteral("正在开启相机回收；进入范围后升杆 3 秒并启动清扫……")
                      : QStringLiteral("正在请求退出视觉模式并恢复导航……"),
              enabled);

  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this,
          [this, watcher, enabled, direct]() {
            const QString result = watcher->result();
            const bool success = result.startsWith(QStringLiteral("OK|"));
            const QString message = result.section('|', 1, -1);
            if (direct && !enabled)
              direct_stop_pending_ = false;
            else
              mode_request_pending_ = false;
            appendEvent((direct ? QStringLiteral("独立相机回收") : enabled ? QStringLiteral("相机回收请求")
                                 : QStringLiteral("恢复路径导航")) +
                            QStringLiteral("：") + message,
                        !success);
            if (!success)
              QMessageBox::warning(this, QStringLiteral("模式切换未完成"), message);
            watcher->deleteLater();
          });
  watcher->setFuture(QtConcurrent::run([enabled, direct]() {
    ros::NodeHandle node;
    if (enabled && !direct)
    {
      ros::ServiceClient verification_client = node.serviceClient<std_srvs::SetBool>(
          "/fod_navigation_mode/set_verification_enabled", false);
      std_srvs::SetBool setting;
      setting.request.data = true;
      if (!verification_client.call(setting) || !setting.response.success)
        return QStringLiteral("ERR|回收后倒退复查启用失败：") + QString::fromStdString(setting.response.message);
    }
    ros::ServiceClient client =
        node.serviceClient<std_srvs::SetBool>(direct ? kDirectFodModeService : kFodModeService, false);
    if (!client.waitForExistence(ros::Duration(1.0)))
      return QStringLiteral("ERR|安全模式仲裁服务未启动；请使用完整 GPS bringup");
    std_srvs::SetBool call;
    call.request.data = enabled;
    if (!client.call(call))
      return QStringLiteral("ERR|安全模式仲裁服务调用失败");
    return QString(call.response.success ? QStringLiteral("OK|") : QStringLiteral("ERR|")) +
           QString::fromStdString(call.response.message);
  }));
}

void MainWindow::queryCameraControls()
{
  requestCameraControls(false);
}

void MainWindow::applyCameraControls()
{
  const TelemetrySnapshot data = snapshot();
  const QString quality_enabled =
      diagnosticValue(data.image_quality_diagnostic, "enabled", QStringLiteral("false"));
  if (data.image_quality_diagnostic.received && textIsTrue(quality_enabled) &&
      wallAge(data.image_quality_diagnostic.received_at) <= 3.0)
  {
    const QMessageBox::StandardButton answer = QMessageBox::question(
        this, QStringLiteral("智能图像控制正在运行"),
        QStringLiteral("路面 ROI 图像质量控制器会继续调整曝光和增益，可能覆盖这次手工设置。"
                       "若要固定手工值，建议先点击“停用并恢复相机自动”，再应用参数。"
                       "\n\n仍要继续应用吗？"),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
    if (answer != QMessageBox::Yes)
      return;
  }
  requestCameraControls(true);
}

void MainWindow::requestCameraControls(bool apply_changes)
{
  if (!master_online_ || !ros_interfaces_ready_ || camera_request_pending_)
  {
    if (!master_online_ || !ros_interfaces_ready_)
      QMessageBox::information(this, QStringLiteral("相机服务不可用"),
                               QStringLiteral("ROS master 当前离线。"));
    return;
  }
  const bool exposure_auto = exposure_auto_checkbox_->isChecked();
  const double exposure = exposure_input_->value();
  const bool gain_auto = gain_auto_checkbox_->isChecked();
  const double gain = gain_input_->value();
  camera_request_pending_ = true;
  camera_query_button_->setEnabled(false);
  camera_apply_button_->setEnabled(false);

  auto* watcher = new QFutureWatcher<CameraControlsResult>(this);
  connect(watcher, &QFutureWatcher<CameraControlsResult>::finished, this,
          [this, watcher, apply_changes]() {
            const CameraControlsResult result = watcher->result();
            camera_request_pending_ = false;
            applyCameraControlsResult(result);
            appendEvent((apply_changes ? QStringLiteral("应用相机参数")
                                       : QStringLiteral("读取相机参数")) +
                            QStringLiteral("：") + result.message,
                        !result.success);
            watcher->deleteLater();
          });
  watcher->setFuture(QtConcurrent::run(
      [apply_changes, exposure_auto, exposure, gain_auto, gain]() {
        CameraControlsResult result;
        ros::NodeHandle node;
        if (apply_changes)
        {
          ros::ServiceClient set_client =
              node.serviceClient<hikrobot_mvs_camera::SetImagingControls>(
                  kCameraSetControlsService, false);
          if (!set_client.waitForExistence(ros::Duration(0.75)))
          {
            result.message = QStringLiteral("设置服务未启动：%1")
                                 .arg(QString::fromLatin1(kCameraSetControlsService));
            return result;
          }
          hikrobot_mvs_camera::SetImagingControls set_call;
          set_call.request.exposure_auto = exposure_auto;
          set_call.request.exposure_time_us = exposure;
          set_call.request.gain_auto = gain_auto;
          set_call.request.gain = gain;
          if (!set_client.call(set_call) || !set_call.response.success)
          {
            result.message = set_call.response.message.empty()
                                 ? QStringLiteral("相机参数设置调用失败")
                                 : QString::fromStdString(set_call.response.message);
            return result;
          }
        }

        ros::ServiceClient get_client =
            node.serviceClient<hikrobot_mvs_camera::GetImagingControls>(
                kCameraGetControlsService, false);
        if (!get_client.waitForExistence(ros::Duration(0.75)))
        {
          result.message = QStringLiteral("读取服务未启动：%1")
                               .arg(QString::fromLatin1(kCameraGetControlsService));
          return result;
        }
        hikrobot_mvs_camera::GetImagingControls get_call;
        if (!get_client.call(get_call) || !get_call.response.success)
        {
          result.message = get_call.response.message.empty()
                               ? QStringLiteral("相机参数读取调用失败")
                               : QString::fromStdString(get_call.response.message);
          return result;
        }
        result.success = true;
        result.message = apply_changes ? QStringLiteral("已应用并回读硬件实际值")
                                       : QStringLiteral("读取成功");
        result.exposure_auto = get_call.response.exposure_auto;
        result.exposure_time_us = get_call.response.exposure_time_us;
        result.exposure_min_us = get_call.response.exposure_min_us;
        result.exposure_max_us = get_call.response.exposure_max_us;
        result.gain_auto = get_call.response.gain_auto;
        result.gain = get_call.response.gain;
        result.gain_min = get_call.response.gain_min;
        result.gain_max = get_call.response.gain_max;
        return result;
      }));
}

void MainWindow::applyCameraControlsResult(const CameraControlsResult& result)
{
  if (!result.success)
  {
    QMessageBox::warning(this, QStringLiteral("相机参数操作失败"), result.message);
    return;
  }
  const double exposure_min =
      std::isfinite(result.exposure_min_us) && result.exposure_min_us > 0.0
          ? result.exposure_min_us
          : 1.0;
  const double exposure_max =
      std::isfinite(result.exposure_max_us) && result.exposure_max_us >= exposure_min
          ? result.exposure_max_us
          : std::max(1000000.0, exposure_min);
  const double gain_min = std::isfinite(result.gain_min) ? result.gain_min : 0.0;
  const double gain_max =
      std::isfinite(result.gain_max) && result.gain_max >= gain_min
          ? result.gain_max
          : std::max(48.0, gain_min);
  exposure_input_->setRange(exposure_min, exposure_max);
  gain_input_->setRange(gain_min, gain_max);
  exposure_input_->setValue(result.exposure_time_us);
  gain_input_->setValue(result.gain);
  exposure_auto_checkbox_->setChecked(result.exposure_auto);
  gain_auto_checkbox_->setChecked(result.gain_auto);
}

void MainWindow::enableImageQualityControl()
{
  callSetBoolService(kImageQualityControlService, true, image_quality_enable_button_,
                     QStringLiteral("启用路面 ROI 图像质量控制"));
}

void MainWindow::disableImageQualityControl()
{
  callSetBoolService(kImageQualityControlService, false, image_quality_disable_button_,
                     QStringLiteral("停用图像质量控制并恢复相机自动模式"));
}

void MainWindow::updateImageLabel(QLabel* label, const QImage& image,
                                  const QString& placeholder)
{
  if (!label || !label->isVisible())
    return;
  if (image.isNull())
  {
    label->setPixmap(QPixmap());
    label->setText(placeholder);
    return;
  }
  const QSize target(std::max(1, label->contentsRect().width() - 4),
                     std::max(1, label->contentsRect().height() - 4));
  label->setText(QString());
  label->setPixmap(QPixmap::fromImage(image).scaled(
      target, Qt::KeepAspectRatio, Qt::SmoothTransformation));
}

void MainWindow::toggleRecording()
{
  if (full_bag_->busy())
    return;
  if (recorder_.state() != QProcess::NotRunning)
  {
    recorder_stop_requested_ = true;
    appendEvent(QStringLiteral("正在停止 rosbag 录制……"));
    recorder_.terminate();
    QTimer::singleShot(2000, this, [this]() {
      if (recorder_.state() != QProcess::NotRunning)
      {
        appendEvent(QStringLiteral("录包进程未在 2 秒内退出，执行强制停止。"), true);
        recorder_.kill();
      }
    });
    return;
  }

  recorder_error_ = false;
  recorder_stop_requested_ = false;
  const QDir package_dir(QString::fromStdString(
      ros::package::getPath("autolabor_operator_gui")));
  const QString workspace = QDir::cleanPath(package_dir.filePath("../../.."));
  recorder_.setWorkingDirectory(workspace);
  recorder_.setProgram(QDir(workspace).filePath("scripts/record_rosbag.sh"));
  recorder_.setArguments({ QStringLiteral("mode1") });
  recorder_.setProcessChannelMode(QProcess::SeparateChannels);
  recorder_.start();
  full_bag_->refresh(master_online_ && ros_interfaces_ready_, true);
  appendEvent(QStringLiteral("已启动 mode1 rosbag 录制子进程。"));
}

void MainWindow::handleRecorderFinished(int exit_code, QProcess::ExitStatus exit_status)
{
  const bool normal = recorder_stop_requested_ ||
                      (exit_status == QProcess::NormalExit &&
                       (exit_code == 0 || exit_code == 130 || exit_code == 143));
  recorder_error_ = !normal;
  appendEvent(recorder_stop_requested_ ? QStringLiteral("录包已由操作员停止。")
                                       : QStringLiteral("录包进程已结束：exit=%1").arg(exit_code),
              !normal);
  recorder_stop_requested_ = false;
}

void MainWindow::handleRecorderError(QProcess::ProcessError error)
{
  if (recorder_stop_requested_ && error == QProcess::Crashed)
    return;
  recorder_error_ = true;
  appendEvent(QStringLiteral("录包进程错误（%1）：%2").arg(static_cast<int>(error)).arg(recorder_.errorString()),
              true);
}

}  // namespace autolabor_operator_gui
