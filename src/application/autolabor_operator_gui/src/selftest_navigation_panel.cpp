#include <autolabor_operator_gui/main_window.h>

#include <QGridLayout>
#include <QGroupBox>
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
QString experimentSuffix(const QString& experiment)
{
  if (experiment == "straight20") return QStringLiteral("straight20");
  if (experiment == "tracking") return QStringLiteral("tracking");
  if (experiment == "fixed_tracking") return QStringLiteral("fixed_tracking");
  if (experiment == "3.3") return QStringLiteral("mapping");
  if (experiment == "3.5") return QStringLiteral("precision");
  return QStringLiteral("s_bend");
}

QString experimentLabel(const QString& experiment)
{
  if (experiment == "straight20") return QStringLiteral("20米直线");
  if (experiment == "tracking") return QStringLiteral("循迹");
  if (experiment == "fixed_tracking") return QStringLiteral("固定路线");
  return experiment;
}

QString experimentState(const QString& state)
{
  if (state == "IDLE") return QStringLiteral("待开始");
  if (state == "PREPARING") return QStringLiteral("准备任务");
  if (state == "TRACKING" || state == "PATROL" || state == "RUNNING")
    return QStringLiteral("沿参考路线导航");
  if (state == "NAVIGATING" || state == "CHECKPOINT") return QStringLiteral("导航至测量点");
  if (state == "WAITING_MEASUREMENT") return QStringLiteral("已停车，等待人工测量");
  if (state == "RETURNING" || state == "RETURN") return QStringLiteral("返回起点");
  if (state == "SAVING") return QStringLiteral("保存本轮地图与轨迹");
  if (state == "COMPLETE") return QStringLiteral("任务结束，待记录实测结果");
  if (state == "CANCELLED" || state == "CANCELED") return QStringLiteral("任务已停止");
  if (state == "FAILED") return QStringLiteral("任务未完成");
  return state.isEmpty() ? QStringLiteral("等待任务状态") : state;
}

QLabel* navigationLabel(const QString& text, const QString& name, QWidget* parent)
{
  auto* label = new QLabel(text, parent);
  label->setObjectName(name);
  label->setTextFormat(Qt::PlainText);
  label->setWordWrap(true);
  return label;
}
}  // namespace

QWidget* MainWindow::buildSelftestNavigationPanel(QWidget* parent)
{
  auto* panel = new QGroupBox(QStringLiteral("连续循迹与路线自测 · 独立开始"), parent);
  panel->setObjectName(QStringLiteral("selftestNavigationPanel"));
  auto* layout = new QVBoxLayout(panel);
  layout->setSpacing(8);
  const QStringList experiments{QStringLiteral("straight20"), QStringLiteral("fixed_tracking"), QStringLiteral("tracking"), QStringLiteral("3.3"), QStringLiteral("3.5"), QStringLiteral("3.9")};
  const QStringList titles{QStringLiteral("前方20米直线 · 到终点停车"), QStringLiteral("固定路线连续循迹 · P点不停"), QStringLiteral("一键循迹 · 连续一圈"), QStringLiteral("3.3 建图一圈"), QStringLiteral("3.5 四点停车测量"),
                           QStringLiteral("3.9 S 弯锥筒通道")};
  const QStringList hints{
      QStringLiteral("点击开始，以当时车位和车头方向固定20米直线参考；全程实时避障，到前方终点停车结束。预览只画线，开始才发车。"),
      QStringLiteral("沿已保存的地图固定环线连续行驶，P1～P4经过不停；实时避障，一圈后回到固定起点结束。预览和开始均使用保存的位置与朝向。"),
      QStringLiteral("点击开始循迹，以当前车位和车头方向固定3.6×32米参考环线；连续行驶，遇障全局绕行，一圈后返回起点结束。"),
      QStringLiteral("点击开始固定车位和朝向；沿3.6×32米地图参考线行驶一圈并保存地图。转角参考点依次经过。"),
      QStringLiteral("使用已保存的地图固定路线，预览/开始/继续均不随车体变化。四点均在长直线段停车：P1(10,0)、P2(23,0)、P3(23,3.6)、P4(10,3.6)，航向容差15°。直段优先贴线，P2到P3连续通过R1.8米大圆弧，每点量取后点击继续，P4后沿环线返回。"),
      QStringLiteral("3.6×32米：S 弯入口 (16,3.6)、出口 (1.8,3.6) m 按顺序经过；中间参考线为直线，由实时雷达避障穿行，路线起点在开始时固定。")};
  for (int i = 0; i < experiments.size(); ++i)
  {
    const auto experiment = experiments[i];
    const auto prefix = QStringLiteral("selftestNavigation") + QString(experiment).remove('.');
    auto* card = new QWidget(panel);
    auto* grid = new QGridLayout(card);
    grid->setContentsMargins(6, 4, 6, 4);
    grid->setHorizontalSpacing(10);
    grid->setVerticalSpacing(4);
    auto* heading = navigationLabel(titles[i], prefix + QStringLiteral("Title"), card);
    heading->setStyleSheet(QStringLiteral("font-weight:600;"));
    grid->addWidget(heading, 0, 0);
    grid->addWidget(navigationLabel(hints[i], prefix + QStringLiteral("Hint"), card), 1, 0, 1, 4);
    auto& controls = rectangle_controls_[experiment];
    controls.preview = new QPushButton(QStringLiteral("预览路线"), card);
    controls.start = new QPushButton(QStringLiteral("开始 %1").arg(experimentLabel(experiment)), card);
    controls.stop = new QPushButton(QStringLiteral("停止 %1").arg(experimentLabel(experiment)), card);
    if (experiment == "tracking" || experiment == "fixed_tracking" || experiment == "straight20")
      controls.start->setStyleSheet(QStringLiteral("QPushButton:enabled{background:#187b4a;border-color:#36a46d;color:white;font-weight:600;}"));
    controls.preview->setObjectName(prefix + QStringLiteral("Preview"));
    controls.start->setObjectName(prefix + QStringLiteral("Start"));
    controls.stop->setObjectName(prefix + QStringLiteral("Stop"));
    controls.stop->setStyleSheet(QStringLiteral(
        "QPushButton:enabled{background:#a33a35;border-color:#d16a63;color:white;}"
        "QPushButton:disabled{background:#d4d9e0;border-color:#b8c0ca;color:#6b7280;}"));
    int column = 1;
    for (auto* button : {controls.preview, controls.start, controls.stop})
    {
      button->setMinimumHeight(42);
      grid->addWidget(button, 0, column++);
    }
    controls.status = navigationLabel(QStringLiteral("待开始"), prefix + QStringLiteral("Status"), card);
    grid->addWidget(controls.status, 2, 0, 1, 4);
    grid->setColumnStretch(0, 4);
    for (int col = 1; col < 4; ++col) grid->setColumnStretch(col, 2);
    connect(controls.preview, &QPushButton::clicked, this,
            [this, experiment]() { requestSelftestNavigation(experiment, QStringLiteral("preview")); });
    connect(controls.start, &QPushButton::clicked, this, [this, experiment]() {
      QString snapshot;
      { std::lock_guard<std::mutex> lock(snapshot_mutex_); snapshot = rectangle_status_json_; }
      const auto task = QJsonDocument::fromJson(snapshot.toUtf8()).object();
      const bool resume = experiment == "3.5" && task.value("experiment").toString() == experiment &&
                          task.value("active").toBool() && task.value("state").toString() == "WAITING_MEASUREMENT";
      requestSelftestNavigation(experiment, resume ? QStringLiteral("continue") : QStringLiteral("start"));
    });
    connect(controls.stop, &QPushButton::clicked, this,
            [this, experiment]() { requestSelftestNavigation(experiment, QStringLiteral("cancel")); });
    layout->addWidget(card);
  }
  rectangle_request_label_ = navigationLabel(QStringLiteral("预览只显示路线；开始与继续由本页按钮手动下发，不自动开盘或录包。"),
      QStringLiteral("selftestNavigationRequest"), panel);
  layout->addWidget(rectangle_request_label_);
  refreshSelftestNavigation();
  return panel;
}

void MainWindow::refreshSelftestNavigation()
{
  if (!rectangle_request_label_) return;
  QString snapshot;
  { std::lock_guard<std::mutex> lock(snapshot_mutex_); snapshot = rectangle_status_json_; }
  const auto task = QJsonDocument::fromJson(snapshot.toUtf8()).object();
  const bool connected = master_online_ && ros_interfaces_ready_;
  const bool active = task.value("active").toBool();
  const auto experiment = task.value("experiment").toString(QStringLiteral("3.3"));
  const auto state = task.value("state").toString();
  const bool pending = rectangle_request_pending_ || rectangle_stop_pending_;
  for (auto& entry : rectangle_controls_)
  {
    const auto& id = entry.first;
    auto& controls = entry.second;
    const bool own = id == experiment;
    const bool awaiting = own && active && id == "3.5" && state == "WAITING_MEASUREMENT";
    const bool starting = rectangle_request_pending_ && id == rectangle_pending_experiment_ &&
                          (rectangle_pending_operation_ == "start" || rectangle_pending_operation_ == "continue");
    controls.preview->setEnabled(connected && !active && !pending);
    controls.start->setEnabled(connected && !pending && (!active || awaiting));
    controls.stop->setEnabled(connected && !rectangle_stop_pending_ && ((own && active) || starting));
    const auto next = task.value("next_checkpoint_id").toString();
    controls.start->setText(awaiting ? (next == "finish" ? QStringLiteral("继续返回起点") :
        (next.isEmpty() ? QStringLiteral("继续下一段") : QStringLiteral("继续至 %1").arg(next))) :
        QStringLiteral("开始 %1").arg(experimentLabel(id)));
    if (task.isEmpty())
      controls.status->setText(QStringLiteral("等待任务服务状态；可先预览路线。"));
    else if (!own)
      controls.status->setText(active ? QStringLiteral("当前正在执行 %1；本项待开始。请使用该项的停止按钮结束任务。").arg(experimentLabel(experiment)) :
                                      QStringLiteral("待开始"));
    else
    {
      QStringList lines;
      lines << QStringLiteral("%1 · %2").arg(experimentState(state),
          task.value("detail").toString(task.value("message").toString()));
      if (id == "3.5")
      {
        const auto checkpoint = task.value("checkpoint_id").toString();
        if (!checkpoint.isEmpty())
          lines << QStringLiteral("当前测量点：%1%2").arg(
              checkpoint == "finish" ? QStringLiteral("起点") : checkpoint,
              awaiting ? QStringLiteral("；请完成现场测量，再点击继续。") : QString());
      }
      if (task.contains("progress_m") && task.contains("loop_length_m"))
        lines << QStringLiteral("参考路线进度：%1 / %2 m")
            .arg(task.value("progress_m").toDouble(), 0, 'f', 1)
            .arg(task.value("loop_length_m").toDouble(), 0, 'f', 1);
      controls.status->setText(lines.join(QStringLiteral("\n")));
      controls.status->setToolTip(task.value("run_id").toString());
    }
  }
}

void MainWindow::requestSelftestNavigation(const QString& experiment, const QString& operation)
{
  if (!rectangle_controls_.count(experiment) || !master_online_ || !ros_interfaces_ready_) return;
  const bool stop = operation == "cancel";
  if (stop ? rectangle_stop_pending_ : (rectangle_request_pending_ || rectangle_stop_pending_)) return;
  if (stop) rectangle_stop_pending_ = true;
  else
  {
    rectangle_request_pending_ = true;
    rectangle_pending_experiment_ = experiment;
    rectangle_pending_operation_ = operation;
  }
  const auto sequence = ++rectangle_request_sequence_;
  const auto label = experimentLabel(experiment) + QStringLiteral(" · ") +
      (stop ? QStringLiteral("停止任务") : operation == "preview" ? QStringLiteral("预览路线") :
       operation == "continue" ? QStringLiteral("继续下一段") : QStringLiteral("开始任务"));
  const auto service = QStringLiteral("/selftest/rectangle/") +
      (stop || operation == "continue" ? operation : operation + "_" + experimentSuffix(experiment));
  rectangle_request_label_->setText(QStringLiteral("正在提交：%1…").arg(label));
  refreshSelftestNavigation();
  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this, [this, watcher, label, stop, sequence]() {
    if (stop) rectangle_stop_pending_ = false;
    else rectangle_request_pending_ = false;
    const auto result = label + QStringLiteral("：") + watcher->result();
    if (sequence == rectangle_request_sequence_) rectangle_request_label_->setText(result);
    appendEvent(result);
    watcher->deleteLater();
    refreshSelftestNavigation();
  });
  watcher->setFuture(QtConcurrent::run([service]() {
    try
    {
      ros::NodeHandle nh;
      auto client = nh.serviceClient<std_srvs::Trigger>(service.toStdString());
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
