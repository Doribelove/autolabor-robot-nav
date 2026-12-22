#include <autolabor_operator_gui/main_window.h>

#include <QDateTime>
#include <QGroupBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QVBoxLayout>
#include <QtConcurrent/QtConcurrentRun>
#include <std_srvs/Trigger.h>

#include <exception>

namespace autolabor_operator_gui
{
namespace
{
QString stateLabel(const QString& state)
{
  if (state == "STARTING") return QStringLiteral("启动中（STARTING）");
  if (state == "ON") return QStringLiteral("清扫盘已开启（ON）");
  if (state == "STOPPING") return QStringLiteral("等待停盘（STOPPING）");
  if (state == "OFF") return QStringLiteral("清扫盘已关闭（OFF）");
  if (state == "FAILED") return QStringLiteral("操作未确认（FAILED）");
  if (state == "EXTENDING") return QStringLiteral("伸杆中（EXTENDING）");
  if (state == "RETRACTING") return QStringLiteral("收杆中（RETRACTING）");
  if (state == "ROD_DONE") return QStringLiteral("拉杆定时指令结束（ROD_DONE）");
  return QStringLiteral("尚未查询（UNKNOWN）");
}

bool isRodOperation(const QString& operation)
{
  return operation == "extend_2s" || operation == "extend_3s" ||
         operation == "retract_2s" || operation == "retract_3s";
}

QString operationLabel(const QString& operation)
{
  if (operation == "start") return QStringLiteral("启动清扫装置");
  if (operation == "stop") return QStringLiteral("停止清扫盘");
  if (operation == "extend_2s") return QStringLiteral("拉杆伸出2秒");
  if (operation == "extend_3s") return QStringLiteral("拉杆伸出3秒");
  if (operation == "retract_2s") return QStringLiteral("拉杆收回2秒");
  if (operation == "retract_3s") return QStringLiteral("拉杆收回3秒");
  return QStringLiteral("刷新最近状态");
}

QLabel* plainLabel(const QString& text, const QString& name, QWidget* parent)
{
  auto* label = new QLabel(text, parent);
  label->setObjectName(name);
  label->setTextFormat(Qt::PlainText);
  label->setWordWrap(true);
  label->setTextInteractionFlags(Qt::TextSelectableByMouse);
  return label;
}
}  // namespace

QWidget* MainWindow::buildSweepDevicePage()
{
  auto* scroll = new QScrollArea(tabs_);
  scroll->setObjectName(QStringLiteral("sweepDeviceScroll"));
  scroll->setWidgetResizable(true);
  auto* page = new QWidget(scroll);
  page->setObjectName(QStringLiteral("sweepDevicePage"));
  page->setStyleSheet(QStringLiteral(
      "QWidget#sweepDevicePage { background:#f4f6f8; color:#111827; }"
      "QWidget#sweepDevicePage QGroupBox { background:white; color:#111827; border:1px solid #cbd5e1; border-radius:8px; margin-top:16px; padding:16px; }"
      "QWidget#sweepDevicePage QGroupBox::title { color:#111827; subcontrol-origin:margin; left:16px; }"
      "QWidget#sweepDevicePage QLabel { color:#111827; }"
      "QPushButton#sweepDeviceStartButton { background:#287a5a; border-color:#36a876; min-height:52px; font-size:16px; }"
      "QPushButton#sweepDeviceStopButton { background:#a33a35; border-color:#d16a63; min-height:52px; font-size:16px; }"
      "QPushButton#sweepDeviceStartButton:disabled, QPushButton#sweepDeviceStopButton:disabled { background:#d1d5db; color:#6b7280; border-color:#9ca3af; }"
      "QPushButton#sweepDeviceRefreshButton { background:#e5e7eb; color:#111827; border-color:#94a3b8; min-height:34px; }"));
  auto* layout = new QVBoxLayout(page);
  layout->setContentsMargins(24, 20, 24, 24);
  layout->setSpacing(16);
  auto* title = plainLabel(QStringLiteral("清扫装置 · 清扫盘与拉杆"),
                           QStringLiteral("sweepDeviceTitle"), page);
  title->setStyleSheet(QStringLiteral("font-size:24px;font-weight:600;"));
  layout->addWidget(title);
  layout->addWidget(plainLabel(
      QStringLiteral("打开本页不会让装置动作。组合启动时伸杆 3 秒并持续转盘；停止清扫盘不自动收杆。"),
      QStringLiteral("sweepDeviceActionHint"), page));
  auto* columns = new QHBoxLayout();
  columns->setSpacing(20);
  auto* controls_column = new QVBoxLayout();
  auto* status_column = new QVBoxLayout();
  columns->addLayout(controls_column, 1);
  columns->addLayout(status_column, 1);
  layout->addLayout(columns, 1);

  auto* controls = new QGroupBox(QStringLiteral("手动操作"), page);
  auto* controls_layout = new QVBoxLayout(controls);
  auto* buttons = new QHBoxLayout();
  sweep_device_start_button_ = new QPushButton(QStringLiteral("启动清扫盘＋伸杆3秒"), controls);
  sweep_device_start_button_->setObjectName(QStringLiteral("sweepDeviceStartButton"));
  sweep_device_stop_button_ = new QPushButton(QStringLiteral("停止清扫盘（不收杆）"), controls);
  sweep_device_stop_button_->setObjectName(QStringLiteral("sweepDeviceStopButton"));
  buttons->addWidget(sweep_device_start_button_, 1);
  buttons->addWidget(sweep_device_stop_button_, 1);
  controls_layout->addLayout(buttons);
  controls_layout->addWidget(plainLabel(
      QStringLiteral("动作中也可以点击停止；已发出的拉杆定时指令结束后执行停盘。"),
      QStringLiteral("sweepDeviceStopHint"), controls));
  sweep_device_request_ = plainLabel(QStringLiteral("点击按钮后提交动作；当前未提交请求。"),
                                     QStringLiteral("sweepDeviceRequest"), controls);
  controls_layout->addWidget(sweep_device_request_);
  controls_column->addWidget(controls);

  auto* rod = new QGroupBox(QStringLiteral("独立拉杆操作"), page);
  auto* rod_layout = new QVBoxLayout(rod);
  auto* rod_grid = new QGridLayout();
  const QStringList operations{"extend_2s", "extend_3s", "retract_2s", "retract_3s"};
  const QStringList object_names{"sweepDeviceExtend2Button", "sweepDeviceExtend3Button",
                                 "sweepDeviceRetract2Button", "sweepDeviceRetract3Button"};
  const QStringList captions{QStringLiteral("伸出2秒"), QStringLiteral("伸出3秒"),
                             QStringLiteral("收回2秒"), QStringLiteral("收回3秒")};
  for (int index = 0; index < operations.size(); ++index)
  {
    auto* button = new QPushButton(captions[index], rod);
    button->setObjectName(object_names[index]);
    button->setMinimumHeight(44);
    button->setStyleSheet(QStringLiteral("background:#e0eaf4;color:#111827;border:1px solid #94a3b8;"));
    rod_grid->addWidget(button, index / 2, index % 2);
    sweep_device_rod_buttons_.push_back(button);
    const auto operation = operations[index];
    connect(button, &QPushButton::clicked, this, [this, operation]() { requestSweepDevice(operation); });
  }
  rod_layout->addLayout(rod_grid);
  rod_layout->addWidget(plainLabel(
      QStringLiteral("单独伸杆或收杆不发送清扫盘启停指令。时长由控制器计时，动作结束不代表已测得拉杆位置。"),
      QStringLiteral("sweepDeviceRodHint"), rod));
  controls_column->addWidget(rod);

  auto* status = new QGroupBox(QStringLiteral("装置状态"), page);
  auto* status_layout = new QVBoxLayout(status);
  const auto row = [status, status_layout](const QString& title, const QString& name,
                                          QLabel** output) {
    auto* line = new QHBoxLayout();
    auto* caption = plainLabel(title, QString(), status);
    caption->setMinimumWidth(140);
    *output = plainLabel(QStringLiteral("--"), name, status);
    line->addWidget(caption);
    line->addWidget(*output, 1);
    status_layout->addLayout(line);
  };
  row(QStringLiteral("软件接口"), QStringLiteral("sweepDeviceInterface"), &sweep_device_interface_);
  row(QStringLiteral("最近操作"), QStringLiteral("sweepDeviceState"), &sweep_device_state_);
  row(QStringLiteral("清扫盘回读"), QStringLiteral("sweepDeviceMotor"), &sweep_device_motor_);
  row(QStringLiteral("拉杆指令"), QStringLiteral("sweepDeviceRod"), &sweep_device_rod_);
  row(QStringLiteral("状态接收时间"), QStringLiteral("sweepDeviceUpdated"), &sweep_device_updated_);
  sweep_device_message_ = plainLabel(QStringLiteral("等待装置状态。"),
                                     QStringLiteral("sweepDeviceMessage"), status);
  status_layout->addWidget(sweep_device_message_);
  sweep_device_refresh_button_ = new QPushButton(QStringLiteral("刷新最近状态"), status);
  sweep_device_refresh_button_->setObjectName(QStringLiteral("sweepDeviceRefreshButton"));
  status_layout->addWidget(sweep_device_refresh_button_, 0, Qt::AlignLeft);
  status_layout->addWidget(plainLabel(
      QStringLiteral("此处显示最近一次命令回读。软件接口连接不代表控制器已连通；拉杆没有位置反馈。"),
      QStringLiteral("sweepDeviceFeedbackHint"), status));
  status_column->addWidget(status);
  status_column->addStretch();

  auto* voice = new QGroupBox(QStringLiteral("手机语音与 AI 输入"), page);
  auto* voice_layout = new QVBoxLayout(voice);
  voice_layout->addWidget(plainLabel(
      QStringLiteral("“启动清扫装置”\n“停止清扫装置”\n“查询清扫装置状态”\n\n语音与手动按钮使用同一接口，动作结果自动显示在本页。"),
      QStringLiteral("sweepDeviceVoiceHint"), voice));
  controls_column->addWidget(voice);
  controls_column->addStretch();
  scroll->setWidget(page);
  connect(sweep_device_start_button_, &QPushButton::clicked, this,
          [this]() { requestSweepDevice(QStringLiteral("start")); });
  connect(sweep_device_stop_button_, &QPushButton::clicked, this,
          [this]() { requestSweepDevice(QStringLiteral("stop")); });
  connect(sweep_device_refresh_button_, &QPushButton::clicked, this,
          [this]() { requestSweepDevice(QStringLiteral("get_status")); });
  refreshSweepDevice();
  return scroll;
}

void MainWindow::refreshSweepDevice()
{
  if (!sweep_device_state_) return;
  QString payload;
  ros::WallTime received;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    payload = sweep_device_status_json_;
    received = sweep_device_received_;
  }
  QJsonParseError parse_error;
  const auto document = QJsonDocument::fromJson(payload.toUtf8(), &parse_error);
  const auto data = document.object();
  const bool valid = !payload.isEmpty() && parse_error.error == QJsonParseError::NoError &&
                     document.isObject() && data.value("state").isString();
  const QString state = valid ? data.value("state").toString() : QStringLiteral("UNKNOWN");
  const bool ros_ready = master_online_ && ros_interfaces_ready_ && !shutting_down_;
  const bool subscribed = ros_ready && sweep_device_subscriber_.getNumPublishers() > 0;
  sweep_device_interface_->setText(subscribed ? QStringLiteral("状态接口已连接") :
      (ros_ready ? QStringLiteral("等待装置状态接口") : QStringLiteral("等待 ROS 连接")));
  sweep_device_state_->setText(stateLabel(state));
  sweep_device_state_->setToolTip(data.value("run_id").toString().isEmpty() ?
      QStringLiteral("尚无操作编号") : QStringLiteral("操作编号：") + data.value("run_id").toString());
  sweep_device_updated_->setText(received.isZero() ? QStringLiteral("尚未收到") :
      QDateTime::fromMSecsSinceEpoch(static_cast<qint64>(received.toSec() * 1000.0))
          .toString(QStringLiteral("yyyy-MM-dd HH:mm:ss")));
  const auto result = data.value("command_result").toObject();
  if (result.value("motor_confirmed").toBool() && result.value("state").isDouble())
    sweep_device_motor_->setText(result.value("state").toInt(-1) == 1 ?
        QStringLiteral("最近回读：开启") : result.value("state").toInt(-1) == 0 ?
        QStringLiteral("最近回读：关闭") : QStringLiteral("未确认"));
  else
    sweep_device_motor_->setText(isRodOperation(data.value("action").toString()) ?
        QStringLiteral("本次未查询电机状态") : QStringLiteral("未确认"));
  if (result.value("hydraulic_sent").toBool() && result.value("acknowledged").toBool())
  {
    const bool retracting = result.value("action").toString() == "retract" ||
                           data.value("action").toString().startsWith("retract_");
    const auto direction = retracting ? QStringLiteral("收回") : QStringLiteral("伸出");
    sweep_device_rod_->setText(QStringLiteral("%1 %2 秒指令已应答；无位置反馈")
        .arg(direction).arg(result.value("duration_s").toInt()));
  }
  else if (state == "STARTING" || state == "EXTENDING" || state == "RETRACTING")
    sweep_device_rod_->setText(QStringLiteral("正在提交拉杆定时指令，等待回读"));
  else
    sweep_device_rod_->setText(QStringLiteral("本次没有已确认的拉杆回执；无位置反馈"));
  QString message = valid ? data.value("message").toString() :
      QStringLiteral("尚未操作清扫装置，电机状态未查询。");
  if (!payload.isEmpty() && !valid)
    message = QStringLiteral("装置状态格式无效：") + parse_error.errorString();
  sweep_device_message_->setText(message);
  const bool action_busy = state == "STARTING" || state == "EXTENDING" ||
      state == "RETRACTING" || state == "STOPPING";
  const bool can_actuate = ros_ready && !sweep_device_actuation_pending_ &&
      !sweep_device_stop_pending_ && !sweep_device_stop_queued_ && !action_busy;
  sweep_device_start_button_->setEnabled(can_actuate);
  for (auto* button : sweep_device_rod_buttons_) button->setEnabled(can_actuate);
  sweep_device_stop_button_->setEnabled(ros_ready && !sweep_device_stop_pending_ &&
      !sweep_device_stop_queued_);
  sweep_device_refresh_button_->setEnabled(ros_ready && !sweep_device_refresh_pending_);
  const auto health = !subscribed ? Health::Idle : state == "FAILED" ? Health::Bad :
      action_busy ? Health::Warning :
      (state == "ON" || state == "OFF" || state == "ROD_DONE") ? Health::Good : Health::Idle;
  setStatus(QStringLiteral("sweep_device"), health, stateLabel(state).section(QChar(0xff08), 0, 0),
            subscribed ? QStringLiteral("最近操作回读") : QStringLiteral("接口未连接"));
}

void MainWindow::requestSweepDevice(const QString& operation)
{
  if (shutting_down_ || !master_online_ || !ros_interfaces_ready_) return;
  const bool actuating = operation == "start" || isRodOperation(operation);
  if (!actuating && operation != "stop" && operation != "get_status") return;
  if ((actuating && sweep_device_actuation_pending_) ||
      (operation == "stop" && (sweep_device_stop_pending_ || sweep_device_stop_queued_)) ||
      (operation == "get_status" && sweep_device_refresh_pending_)) return;
  if (operation == "stop" && sweep_device_actuation_pending_)
  {
    // Keep the operator's stop after the in-flight action submission, even if
    // the service response arrives later than the button click.
    sweep_device_stop_queued_ = true;
    sweep_device_request_->setText(QStringLiteral("已安排停止，当前动作请求返回后立即提交停盘。"));
    refreshSweepDevice();
    return;
  }
  if (actuating) sweep_device_actuation_pending_ = true;
  else if (operation == "stop") sweep_device_stop_pending_ = true;
  else sweep_device_refresh_pending_ = true;
  const auto request_sequence = ++sweep_device_request_sequence_;
  std::uint64_t status_revision;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    status_revision = sweep_device_status_revision_;
  }
  const QString action = operationLabel(operation);
  sweep_device_request_->setText(action + QStringLiteral("：正在提交…"));
  refreshSweepDevice();
  auto* watcher = new QFutureWatcher<SweepDeviceUiResult>(this);
  connect(watcher, &QFutureWatcher<SweepDeviceUiResult>::finished, this,
          [this, watcher, operation, actuating, action, request_sequence, status_revision]() {
    const auto result = watcher->result();
    watcher->deleteLater();
    if (shutting_down_) return;
    if (actuating) sweep_device_actuation_pending_ = false;
    else if (operation == "stop") sweep_device_stop_pending_ = false;
    else sweep_device_refresh_pending_ = false;
    QJsonParseError error;
    const auto document = QJsonDocument::fromJson(result.payload.toUtf8(), &error);
    const bool valid = result.transport_ok && document.isObject() &&
        error.error == QJsonParseError::NoError && document.object().value("state").isString();
    if (valid && ros_interfaces_ready_)
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      // Live topic updates (including voice commands and completed states)
      // take precedence over an older STARTING service reply.
      if (sweep_device_status_revision_ == status_revision)
      {
        sweep_device_status_json_ = result.payload;
        sweep_device_received_ = ros::WallTime::now();
        ++sweep_device_status_revision_;
      }
    }
    QString message;
    if (!result.transport_ok) message = result.error;
    else if (!valid) message = QStringLiteral("服务返回的装置状态格式无效：") + result.payload;
    else if (!result.accepted) message = QStringLiteral("请求未受理：") + document.object().value("message").toString();
    else if (operation == "get_status") message = QStringLiteral("已取得最近操作记录。");
    else message = QStringLiteral("请求已受理，执行结果见装置状态。 ") + document.object().value("message").toString();
    if (request_sequence == sweep_device_request_sequence_)
      sweep_device_request_->setText(action + QStringLiteral("：") + message);
    appendEvent(action + QStringLiteral("：") + message, !valid || !result.accepted);
    const bool send_stop = actuating && sweep_device_stop_queued_;
    if (send_stop) sweep_device_stop_queued_ = false;
    refreshSweepDevice();
    if (send_stop) requestSweepDevice(QStringLiteral("stop"));
  });
  // The worker only owns copied strings and a local ROS client. It never
  // captures widgets or MainWindow; destruction disconnects its watcher.
  watcher->setFuture(QtConcurrent::run([operation]() {
    SweepDeviceUiResult result;
    try
    {
      ros::NodeHandle node;
      auto client = node.serviceClient<std_srvs::Trigger>(
          "/sweep_device/" + operation.toStdString(), false);
      if (!client.waitForExistence(ros::Duration(.5)))
      {
        result.error = QStringLiteral("装置接口未连接，请确认完整导航中的清扫装置节点已启动。");
        return result;
      }
      std_srvs::Trigger call;
      if (!client.call(call))
      {
        result.error = QStringLiteral("装置请求没有收到回执，请查看最近状态后再操作。");
        return result;
      }
      result.transport_ok = true;
      result.accepted = call.response.success;
      result.payload = QString::fromStdString(call.response.message);
    }
    catch (const std::exception& exception)
    {
      result.error = QString::fromUtf8(exception.what());
    }
    return result;
  }));
}
}  // namespace autolabor_operator_gui
