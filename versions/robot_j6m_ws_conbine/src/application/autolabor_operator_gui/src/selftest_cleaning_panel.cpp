#include <autolabor_operator_gui/main_window.h>

#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QtConcurrent/QtConcurrentRun>
#include <std_srvs/Trigger.h>

#include <exception>

namespace autolabor_operator_gui
{
namespace
{
QString cleaningStateLabel(const QString& state)
{
  if (state == "IDLE") return QStringLiteral("待开始");
  if (state == "PREPARING") return QStringLiteral("准备任务");
  if (state == "PATROL") return QStringLiteral("沿参考线巡航");
  if (state == "SERVO") return QStringLiteral("ZED 视觉伺服接近");
  if (state == "BLIND_ADVANCE") return QStringLiteral("近端目标离开视野，前进收尾");
  if (state == "RESUME") return QStringLiteral("返回参考线");
  if (state == "REACQUIRE") return QStringLiteral("调整观察位，重新寻找已见目标");
  if (state == "COMPLETE") return QStringLiteral("任务结束，待现场清点");
  if (state == "CANCELLED") return QStringLiteral("任务已停止");
  if (state == "FAILED") return QStringLiteral("任务未完成");
  return state.isEmpty() ? QStringLiteral("等待任务状态") : state;
}

QString cleaningOperationLabel(const QString& operation)
{
  if (operation == "start") return QStringLiteral("开始巡线回收");
  if (operation == "stop") return QStringLiteral("停止巡线回收");
  return QStringLiteral("预览参考路线");
}

QLabel* cleaningLabel(const QString& text, const QString& name, QWidget* parent)
{
  auto* label = new QLabel(text, parent);
  label->setObjectName(name);
  label->setTextFormat(Qt::PlainText);
  label->setWordWrap(true);
  label->setTextInteractionFlags(Qt::TextSelectableByMouse);
  return label;
}
}  // namespace

QWidget* MainWindow::buildSelftestCleaningPanel(QWidget* parent)
{
  auto* panel = new QGroupBox(QStringLiteral("3.1 清扫效果 · 回形巡线与前视 ZED 回收"), parent);
  panel->setObjectName(QStringLiteral("selftestCleaningPanel"));
  auto* layout = new QVBoxLayout(panel);
  layout->setSpacing(10);
  layout->addWidget(cleaningLabel(
      QStringLiteral("先在“清扫装置”页开启清扫盘，再开始本任务。预览在总览地图画出路线与布点；开始后无目标巡线，"
                     "发现前视垃圾后选择最近目标，横向超过 3 米不接管。近端目标离开视野后，按实际前向行程完成 0.8 米收尾，再继续巡线。"),
      QStringLiteral("selftestCleaningHint"), panel));
  auto* buttons = new QHBoxLayout();
  selftest_cleaning_preview_button_ = new QPushButton(QStringLiteral("预览参考路线"), panel);
  selftest_cleaning_preview_button_->setObjectName(QStringLiteral("selftestCleaningPreview"));
  selftest_cleaning_start_button_ = new QPushButton(QStringLiteral("开始 3.1 巡线回收"), panel);
  selftest_cleaning_start_button_->setObjectName(QStringLiteral("selftestCleaningStart"));
  selftest_cleaning_stop_button_ = new QPushButton(QStringLiteral("停止巡线回收"), panel);
  selftest_cleaning_stop_button_->setObjectName(QStringLiteral("selftestCleaningStop"));
  selftest_cleaning_stop_button_->setStyleSheet(
      QStringLiteral("background:#a33a35;border-color:#d16a63;color:white;"));
  for (auto* button : {selftest_cleaning_preview_button_, selftest_cleaning_start_button_,
                       selftest_cleaning_stop_button_})
  {
    button->setMinimumHeight(48);
    buttons->addWidget(button, 1);
  }
  connect(selftest_cleaning_preview_button_, &QPushButton::clicked, this,
          [this]() { requestSelftestCleaning(QStringLiteral("preview")); });
  connect(selftest_cleaning_start_button_, &QPushButton::clicked, this,
          [this]() { requestSelftestCleaning(QStringLiteral("start")); });
  connect(selftest_cleaning_stop_button_, &QPushButton::clicked, this,
          [this]() { requestSelftestCleaning(QStringLiteral("stop")); });
  layout->addLayout(buttons);
  selftest_cleaning_status_label_ = cleaningLabel(QStringLiteral("等待任务服务状态。"),
                                                 QStringLiteral("selftestCleaningStatus"), panel);
  selftest_cleaning_request_label_ = cleaningLabel(QStringLiteral("尚未提交任务。"),
                                                  QStringLiteral("selftestCleaningRequest"), panel);
  layout->addWidget(selftest_cleaning_status_label_);
  layout->addWidget(selftest_cleaning_request_label_);
  layout->addWidget(cleaningLabel(
      QStringLiteral("清除率以现场逐件清点为准：常规垃圾 12 件至少清除 11 件。"
                     "本任务不自动启停清扫盘；停止后如需停盘，请使用“清扫装置”页。"),
      QStringLiteral("selftestCleaningCountHint"), panel));
  refreshSelftestCleaning();
  return panel;
}

void MainWindow::refreshSelftestCleaning()
{
  if (!selftest_cleaning_status_label_) return;
  QString snapshot;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot = selftest_cleaning_status_json_;
  }
  const auto task = QJsonDocument::fromJson(snapshot.toUtf8()).object();
  const bool active = task.value(QStringLiteral("active")).toBool(false);
  const bool connected = master_online_ && ros_interfaces_ready_;
  selftest_cleaning_preview_button_->setEnabled(connected && !active &&
      !selftest_cleaning_request_pending_ && !selftest_cleaning_stop_pending_);
  selftest_cleaning_start_button_->setEnabled(connected && !active &&
      !selftest_cleaning_request_pending_ && !selftest_cleaning_stop_pending_);
  // A pending start must not prevent the operator from requesting stop.
  selftest_cleaning_stop_button_->setEnabled(connected && !selftest_cleaning_stop_pending_);
  if (task.isEmpty())
  {
    selftest_cleaning_status_label_->setText(QStringLiteral("等待任务服务状态；可先预览路线。"));
    return;
  }
  QStringList lines;
  lines << QStringLiteral("%1 · %2")
      .arg(cleaningStateLabel(task.value(QStringLiteral("state")).toString()),
           task.value(QStringLiteral("detail")).toString(task.value(QStringLiteral("message")).toString()));
  lines << QStringLiteral("参考线进度：%1 / %2 m；已完成回收动作：%3 次；已见待处理：%4 个")
      .arg(task.value(QStringLiteral("route_progress_m")).toDouble(), 0, 'f', 1)
      .arg(task.value(QStringLiteral("route_length_m")).toDouble(), 0, 'f', 1)
      .arg(task.value(QStringLiteral("completed_targets")).toInt())
      .arg(task.value(QStringLiteral("pending_targets")).toInt());
  const auto xy = task.value(QStringLiteral("target_base_xy")).toArray();
  if (xy.size() >= 2 && xy[0].isDouble() && xy[1].isDouble())
    lines << QStringLiteral("%1：车前 %2 m，车左 %3 m")
        .arg(task.value(QStringLiteral("remembered_target")).toBool()
                 ? QStringLiteral("已见目标记忆位置") : QStringLiteral("当前目标"))
        .arg(xy[0].toDouble(), 0, 'f', 2).arg(xy[1].toDouble(), 0, 'f', 2);
  const auto perception = task.value(QStringLiteral("perception_detail")).toString();
  if (!perception.isEmpty()) lines << perception;
  selftest_cleaning_status_label_->setText(lines.join(QStringLiteral("\n")));
  selftest_cleaning_status_label_->setToolTip(task.value(QStringLiteral("run_id")).toString());
}

void MainWindow::requestSelftestCleaning(const QString& operation)
{
  if (operation != "preview" && operation != "start" && operation != "stop") return;
  const bool stop = operation == "stop";
  if (!master_online_ || !ros_interfaces_ready_ ||
      (stop ? selftest_cleaning_stop_pending_ :
              (selftest_cleaning_request_pending_ || selftest_cleaning_stop_pending_))) return;
  if (stop) selftest_cleaning_stop_pending_ = true;
  else selftest_cleaning_request_pending_ = true;
  const auto sequence = ++selftest_cleaning_request_sequence_;
  selftest_cleaning_request_label_->setText(QStringLiteral("正在提交：%1…").arg(cleaningOperationLabel(operation)));
  refreshSelftestCleaning();
  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this, [this, watcher, operation, stop, sequence]() {
    if (stop) selftest_cleaning_stop_pending_ = false;
    else selftest_cleaning_request_pending_ = false;
    const QString result = cleaningOperationLabel(operation) + QStringLiteral("：") + watcher->result();
    if (sequence == selftest_cleaning_request_sequence_)
      selftest_cleaning_request_label_->setText(result);
    appendEvent(result);
    watcher->deleteLater();
    refreshSelftestCleaning();
  });
  watcher->setFuture(QtConcurrent::run([operation]() {
    try
    {
      ros::NodeHandle nh;
      auto client = nh.serviceClient<std_srvs::Trigger>("/selftest_cleaning/" + operation.toStdString());
      if (!client.waitForExistence(ros::Duration(2.0))) return QStringLiteral("任务服务未连接");
      std_srvs::Trigger call;
      if (!client.call(call)) return QStringLiteral("服务调用失败，请查看任务状态");
      return (call.response.success ? QStringLiteral("已受理；") : QStringLiteral("未受理；")) +
             QString::fromStdString(call.response.message);
    }
    catch (const std::exception& error)
    {
      return QStringLiteral("服务异常：") + QString::fromUtf8(error.what());
    }
  }));
}
}  // namespace autolabor_operator_gui
