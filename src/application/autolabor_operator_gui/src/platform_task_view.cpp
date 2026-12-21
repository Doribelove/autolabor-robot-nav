#include <autolabor_operator_gui/platform_task_view.h>
#include <autolabor_operator_gui/platform_message_panel.h>

#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QHash>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonObject>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QScrollBar>
#include <QSet>
#include <QShowEvent>
#include <QTreeWidget>
#include <QVBoxLayout>

namespace autolabor_operator_gui
{
namespace
{
enum Column { Name, State, Count, Distance, Received };
constexpr int kDetectorHistory = 50;

bool isFodMessage(const QJsonObject& packet)
{
  const QString kind = packet.value("kind").toString();
  const auto document = packet.value("document").toObject();
  const auto type = document.value("type").toString().toLower();
  return kind == "fod_targets" || kind == "fod_point_groups" || kind == "fod_alert" ||
         (kind == "mission" && (document.value("recovery").toBool() || type == "fod" || type == "recovery"));
}

QString queueState(const QString& state)
{
  if (state == "queued") return QStringLiteral("排队中");
  if (state == "running") return QStringLiteral("回收中");
  if (state == "COMPLETED") return QStringLiteral("已完成");
  if (state == "FAILED" || state == "PARTIAL_FAILED") return QStringLiteral("回收失败");
  if (state == "CANCELED") return QStringLiteral("已取消");
  if (state == "withdrawn") return QStringLiteral("已撤下");
  return QStringLiteral("已中断");
}

QJsonObject taskRow(const QString& key, const QString& title, const QString& state,
                    const QJsonValue& stamp, const QJsonArray& points)
{
  return {{"key",key},{"title",title},{"state",state},{"received_ns",stamp},{"points",points}};
}

QJsonObject pointRow(const QJsonObject& point, const QString& state, int number, bool route = false)
{
  QString label = QStringLiteral("第 %1 点").arg(number);
  if (point.value("fod_id").isDouble()) label += QStringLiteral(" · ") + platformFodLabel(point);
  else if (route) label += QStringLiteral(" · ") + point.value("action").toString(QStringLiteral("go"));
  return {{"title",label},{"state",state},{"latitude",point.value("latitude")},
          {"longitude",point.value("longitude")}};
}

QString queuePointLabel(const QJsonObject& point)
{
  const QString label = platformFodLabel(point);
  return label.isEmpty() ? QStringLiteral("队列点 #%1").arg(point.value("report_id").toVariant().toString()) : label;
}

QString deliveryLabel(const QJsonObject& delivery)
{
  const QString mission = delivery.value("mission_id").toVariant().toString();
  return mission.isEmpty() ? QStringLiteral("回收派单 #%1").arg(delivery.value("first_id").toVariant().toString()) : mission;
}

QJsonObject navigationTask(const QJsonObject& group, const QJsonObject& run, bool route)
{
  const bool active = run.value("active").toBool();
  const QString phase = run.value("state").toString();
  const bool waiting_next = phase == "WAITING_NEXT";
  const QString status = !active ? QStringLiteral("排队中") : waiting_next ? QStringLiteral("等待 next") :
      phase == "RETURNING" ? QStringLiteral("返航中") : QStringLiteral("执行中");
  if (!route && group.value("source").toString() == "manual_return") {
    auto home = run.value("current_point").toObject();
    home["title"] = QStringLiteral("本轮首个回收任务出发点");
    home["state"] = status;
    return taskRow("manual_return", QStringLiteral("手动返航"), status, {}, {home});
  }
  const auto points = group.value("points").toArray();
  const auto results = run.value("results").toArray();
  QHash<int, bool> finished;
  if (!route) for (const auto& value : results) {
    const auto result = value.toObject();
    finished.insert(result.value("original_index").toInt(), result.value("success").toBool());
  }
  auto order = run.value("plan").toObject().value("order").toArray();
  if (order.isEmpty()) for (int i = 0; i < points.size(); ++i) order.append(i);
  QJsonArray rows;
  for (int i = 0; i < order.size(); ++i) {
    const int index = order.at(i).toInt();
    const bool current = active && run.value("point_index").toInt() == i + 1;
    QString state = QStringLiteral("待执行");
    if (current && waiting_next) state = status;
    else if (route && i < results.size()) state = QStringLiteral("已到达");
    else if (finished.contains(index)) state = finished.value(index) ? QStringLiteral("已完成") : QStringLiteral("回收失败");
    else if (current) state = QStringLiteral("执行中");
    rows.append(pointRow(points.at(index).toObject(), state, i + 1, route));
  }
  const QString identifier = group.value("mission_id").toVariant().toString();
  const QString name = identifier.isEmpty() ? group.value("identifier").toVariant().toString() : identifier;
  return taskRow(group.value("key").toString(), (route ? QStringLiteral("引导 · ") : QStringLiteral("回收 · ")) + name,
                 status, group.value("received_ns"), rows);
}
}

CancelFodRow::CancelFodRow(QWidget* parent) : QWidget(parent)
{
  auto* layout = new QHBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  button_ = new QPushButton(QStringLiteral("取消当前 FOD"), this);
  button_->setObjectName(QStringLiteral("cancelCurrentFod"));
  button_->setEnabled(false);
  button_->setToolTip(QStringLiteral("只取消正在执行的派单点。保留待收队列，停车后需重新点击「启动首个回收任务」。"));
  connect(button_, &QPushButton::pressed, this, [this]() { pressed_ = current_; });
  status_ = new QLabel(this);
  status_->setTextFormat(Qt::PlainText);
  status_->setWordWrap(true);
  layout->addWidget(button_);
  layout->addWidget(status_, 1);
}

void CancelFodRow::refresh(const QJsonObject& platform, bool fresh, bool request_pending, double session_start_ns)
{
  const auto task = platform.value("group_task").toObject();
  const auto group = task.value("group").toObject();
  const bool assignment = group.value("source").toString() == "platform_assignment";
  const bool active = task.value("active").toBool();
  const bool canceling = task.value("cancel_fod_requested").toBool();
  const bool simulation = platform.value("simulation").toBool();
  const bool other_task = platform.value("route_task").toObject().value("active").toBool() ||
                          platform.value("return_home").toObject().value("active").toBool();
  const auto run = task.value("run_id").toString();
  const int report = group.value("report_id").toInt();
  current_ = {};
  if (fresh && !simulation && !other_task && assignment && active && !canceling &&
      task.value("cancel_fod_available").toBool() && !run.trimmed().isEmpty() && report > 0)
    current_ = {{"run_id",run},{"report_id",report}};
  if (current_ != pressed_ || request_pending) pressed_ = {};
  button_->setEnabled(!current_.isEmpty() && current_ != submitted_ && !request_pending);

  const auto point = group.value("points").toArray().at(0).toObject();
  const auto target = group.value("identifier").toString(platformFodLabel(point) + QStringLiteral("（队列 #%1）").arg(report));
  QString text;
  if (!fresh) text = QStringLiteral("等待平台更新当前任务");
  else if (simulation) text = QStringLiteral("离车演示不执行取消操作");
  else if (other_task || !assignment) text = QStringLiteral("当前没有执行中的平台派单点");
  else if (active && (canceling || (!current_.isEmpty() && current_ == submitted_)))
    text = target + QStringLiteral(" · 正在取消，等待停车收尾");
  else if (active)
    text = target + (current_.isEmpty() ? QStringLiteral(" · 当前阶段不可取消") :
                                         QStringLiteral(" · 取消后保留队列，停车后手动启动下一点"));
  else if (canceling && task.value("started_ns").toDouble() >= session_start_ns)
    text = target + QStringLiteral(" · ") + task.value("reason").toString();
  else text = QStringLiteral("当前没有执行中的平台派单点");
  status_->setText(text);
}

QJsonObject CancelFodRow::takeSelection()
{
  // Do not retarget a click if the queue advances between press and release.
  if (!button_->isEnabled() || pressed_.isEmpty() || pressed_ != current_) return {};
  submitted_ = pressed_;
  pressed_ = {};
  button_->setEnabled(false);
  return submitted_;
}

ReturnHomeRow::ReturnHomeRow(QWidget* parent) : QWidget(parent)
{
  auto* layout = new QHBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  button_ = new QPushButton(QStringLiteral("返航"), this);
  button_->setObjectName(QStringLiteral("returnHomeButton"));
  button_->setToolTip(QStringLiteral("返回本轮首个远程 FOD 回收任务的出发点，不启动清扫。"));
  button_->setEnabled(false);
  status_ = new QLabel(QStringLiteral("等待返航点信息"), this);
  status_->setTextFormat(Qt::PlainText);
  status_->setWordWrap(true);
  layout->addWidget(button_);
  layout->addWidget(status_, 1);
}

void ReturnHomeRow::refresh(const QJsonObject& platform, bool fresh, bool request_pending, const QString& distance)
{
  const auto home = fresh ? platform.value("return_home").toObject() : QJsonObject();
  const auto lat = home.value("latitude");
  const auto lon = home.value("longitude");
  const bool saved = lat.isDouble() && lon.isDouble() && qAbs(lat.toDouble()) <= 90. && qAbs(lon.toDouble()) <= 180.;
  const bool simulation = platform.value("simulation").toBool();
  const bool paused = platform.value("navigation").toObject().value("remote_paused").toBool();
  const bool busy = home.value("active").toBool() || platform.value("group_task").toObject().value("active").toBool() ||
                    platform.value("route_task").toObject().value("active").toBool();
  button_->setEnabled(saved && home.value("available").toBool() && !simulation && !paused && !busy && !request_pending);
  QStringList text;
  if (saved) text << QStringLiteral("首单出发点 · 直线距离 %1").arg(distance);
  if (!fresh) text << QStringLiteral("等待平台更新返航状态");
  else if (simulation) text << QStringLiteral("离车演示不执行返航");
  else if (paused) text << QStringLiteral("远端制动中");
  else if (home.value("active").toBool()) text << QStringLiteral("返航中，可在「分组与路线操作」停止返航");
  else if (!home.value("reason").toString().isEmpty()) text << home.value("reason").toString();
  else if (!saved) text << QStringLiteral("首个远程回收任务出发时记录返航点");
  status_->setText(text.join(QStringLiteral(" · ")));
  status_->setToolTip(saved ? QStringLiteral("纬度 %1　经度 %2").arg(lat.toDouble(), 0, 'f', 8)
                                                            .arg(lon.toDouble(), 0, 'f', 8) : QString());
}

PlatformTaskView::PlatformTaskView(const QString& initial_text, QWidget* parent) : QWidget(parent)
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  summary_ = new QLabel(initial_text, this);
  summary_->setObjectName(QStringLiteral("platformTaskSummary"));
  summary_->setTextFormat(Qt::PlainText);
  latest_ = new QLabel(this);
  latest_->setObjectName(QStringLiteral("latestRecoveryReceipt"));
  latest_->setTextFormat(Qt::PlainText);
  latest_->setWordWrap(true);
  latest_->hide();
  tree_ = new QTreeWidget(this);
  tree_->setHeaderLabels({QStringLiteral("任务 / 点位"), QStringLiteral("状态"), QStringLiteral("点数"),
                          QStringLiteral("距 102（直线）"), QStringLiteral("接收时间")});
  tree_->setUniformRowHeights(true);
  tree_->setAlternatingRowColors(true);
  tree_->header()->setStretchLastSection(false);
  tree_->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
  tree_->header()->setSectionResizeMode(Name, QHeaderView::Stretch);
  tree_->setStyleSheet(QStringLiteral("QTreeWidget {background:#17212d;alternate-background-color:#1c2937;color:#e6edf5;}"
                                     "QHeaderView::section {background:#253547;color:#dce8f3;padding:5px 8px;}"));
  layout->addWidget(summary_);
  layout->addWidget(latest_);
  layout->addWidget(tree_, 1);
}

void PlatformTaskView::showRecovery(const QJsonObject& platform, bool fresh)
{
  recovery_queue_ = fresh ? platform.value("detector_queue").toObject() : QJsonObject();
  if (!fresh) {
    showTasks({}, QStringLiteral("等待平台更新任务队列"));
    return;
  }
  const auto& queue = recovery_queue_;
  const auto deliveries = queue.value("assignments").toArray();
  const auto group_run = platform.value("group_task").toObject();
  const auto group = group_run.value("group").toObject();
  const bool manual_return = platform.value("return_home").toObject().value("active").toBool() ||
      (group_run.value("active").toBool() && group.value("source").toString() == "manual_return");
  const bool canceling = group_run.value("active").toBool() && group_run.value("cancel_fod_requested").toBool();
  const bool reviewing = group_run.value("owns_status").toBool() &&
                         group_run.value("pickup_review_required").toBool() &&
                         group.value("source").toString() == "platform_assignment";
  const auto route_run = platform.value("route_task").toObject();
  QJsonArray rows;
  if (route_run.value("active").toBool()) {
    rows.append(navigationTask(route_run.value("route").toObject(), route_run, true));
    for (const auto& route : route_run.value("pending_routes").toArray())
      rows.append(navigationTask(route.toObject(), {}, true));
  }
  QJsonArray dispatches;
  bool group_in_queue = false;
  for (const auto& value : deliveries) {
    const auto delivery = value.toObject();
    QJsonArray points;
    bool running = false, needs_start = false, stopping = false;
    for (const auto& entry : delivery.value("points").toArray()) {
      const auto point = entry.toObject();
      const QString state = point.value("state").toString();
      if (state == "running") {
        running = true;
        if (group.value("source").toString() == "platform_assignment" &&
            group.value("report_id") == point.value("report_id")) group_in_queue = true;
      }
      const bool stopping_point = canceling && state == "running" && point.value("report_id") == group.value("report_id");
      stopping = stopping || stopping_point;
      const bool first = !manual_return && !canceling && state == "queued" && queue.value("listening").toBool() && !queue.value("enabled").toBool() &&
                         point.value("report_id").isDouble() && point.value("report_id") == queue.value("next_id");
      needs_start = needs_start || first;
      const bool review = reviewing && point.value("report_id").isDouble() &&
                          point.value("report_id") == group.value("report_id");
      auto row = pointRow(point, stopping_point ? QStringLiteral("取消中") : review ? QStringLiteral("待现场确认") :
                            first ? QStringLiteral("待手动启动") : queueState(state), points.size() + 1);
      const int position = point.value("queue_position").toInt();
      if (position > 0)
        row["title"] = QStringLiteral("待收第 %1 位 · %2").arg(position).arg(queuePointLabel(point));
      points.append(row);
    }
    const auto id = delivery.value("first_id").toVariant().toString();
    dispatches.append(taskRow("dispatch/" + id, deliveryLabel(delivery),
                              stopping ? QStringLiteral("取消中") : running ? QStringLiteral("回收中") :
                              needs_start ? QStringLiteral("待手动启动") : QStringLiteral("排队中"),
                              delivery.value("received_ns"), points));
  }
  if (group_run.value("active").toBool() && !group_in_queue)
    rows.append(navigationTask(group, group_run, false));
  for (const auto& delivery : dispatches) rows.append(delivery);
  const int pending = queue.value("pending").toInt();
  const bool complete = queue.value("assignments").isArray();
  if (!complete && pending && queue.value("next_point").isObject()) {
    auto head = taskRow(QStringLiteral("head"), QStringLiteral("待收队首"), QStringLiteral("排队中"), {},
                        {pointRow(queue.value("next_point").toObject(), QStringLiteral("排队中"), 1)});
    head["unknown_count"] = true;
    rows.append(head);
  }
  QString summary;
  if (!complete && pending) summary = QStringLiteral("待回收 %1 个点 · 当前服务仅提供队首明细").arg(pending);
  else if (rows.isEmpty() && queue.isEmpty()) summary = QStringLiteral("等待回收队列服务");
  else if (rows.isEmpty()) summary = QStringLiteral("当前没有执行中或排队的任务");
  else summary = QStringLiteral("执行或排队 %1 个任务 · 平台待回收 %2 个点").arg(rows.size()).arg(pending);
  showTasks(rows, summary);
}

QJsonObject PlatformTaskView::editPendingQueue()
{
  const QJsonArray original = recovery_queue_.value("pending_order").toArray();
  if (original.isEmpty()) return {};
  QHash<qint64, QString> labels;
  for (const auto& value : recovery_queue_.value("assignments").toArray()) {
    const auto delivery = value.toObject();
    for (const auto& entry : delivery.value("points").toArray()) {
      const auto point = entry.toObject();
      if (point.value("state") != "queued") continue;
      labels.insert(point.value("report_id").toVariant().toLongLong(),
                    QStringLiteral("%1　·　%2　·　%3").arg(queuePointLabel(point), deliveryLabel(delivery),
                        platformTargetDistance(point, fresh_fix_, latitude_, longitude_)));
    }
  }

  QDialog dialog(this);
  dialog.setWindowTitle(QStringLiteral("调整待收队列"));
  dialog.resize(590, 400);
  auto* layout = new QVBoxLayout(&dialog);
  layout->addWidget(new QLabel(QStringLiteral("从上到下依次回收。选中一个点调整，点击「应用」保存。"), &dialog));
  auto* list = new QListWidget(&dialog);
  list->setObjectName(QStringLiteral("pendingRecoveryPoints"));
  list->setAlternatingRowColors(true);
  layout->addWidget(list, 1);
  for (const auto& id : original) {
    auto* item = new QListWidgetItem(labels.value(id.toVariant().toLongLong()), list);
    item->setData(Qt::UserRole, id.toVariant());
  }

  auto* controls = new QHBoxLayout();
  auto* up = new QPushButton(QStringLiteral("上移"), &dialog);
  auto* down = new QPushButton(QStringLiteral("下移"), &dialog);
  auto* top = new QPushButton(QStringLiteral("置顶"), &dialog);
  auto* remove = new QPushButton(QStringLiteral("移出队列"), &dialog);
  controls->addWidget(up);
  controls->addWidget(down);
  controls->addWidget(top);
  controls->addStretch();
  controls->addWidget(remove);
  layout->addLayout(controls);
  auto* buttons = new QDialogButtonBox(&dialog);
  auto* apply = buttons->addButton(QStringLiteral("应用"), QDialogButtonBox::AcceptRole);
  buttons->addButton(QStringLiteral("取消"), QDialogButtonBox::RejectRole);
  layout->addWidget(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

  const auto currentOrder = [list]() {
    QJsonArray ids;
    for (int i = 0; i < list->count(); ++i)
      ids.append(QJsonValue::fromVariant(list->item(i)->data(Qt::UserRole)));
    return ids;
  };
  const auto refresh = [=]() {
    const int i = list->currentRow();
    up->setEnabled(i > 0);
    down->setEnabled(i >= 0 && i + 1 < list->count());
    top->setEnabled(i > 0);
    remove->setEnabled(i >= 0);
    apply->setEnabled(currentOrder() != original);
  };
  const auto moveTo = [list, refresh](int to) {
    auto* item = list->takeItem(list->currentRow());
    list->insertItem(to, item);
    list->setCurrentItem(item);
    refresh();
  };
  connect(up, &QPushButton::clicked, &dialog, [=]() { moveTo(list->currentRow() - 1); });
  connect(down, &QPushButton::clicked, &dialog, [=]() { moveTo(list->currentRow() + 1); });
  connect(top, &QPushButton::clicked, &dialog, [=]() { moveTo(0); });
  connect(remove, &QPushButton::clicked, &dialog, [=]() {
    const int i = list->currentRow();
    delete list->takeItem(i);
    list->setCurrentRow(qMin(i, list->count() - 1));
    refresh();
  });
  connect(list, &QListWidget::currentRowChanged, &dialog, refresh);
  list->setCurrentRow(0);
  refresh();
  if (dialog.exec() != QDialog::Accepted) return {};
  return {{"original_ids", original}, {"ordered_ids", currentOrder()}};
}

void PlatformTaskView::receiveRecoveryMessage(const QJsonObject& packet, double session_start_ns)
{
  const double stamp = packet.value("system_ns").toDouble();
  if (stamp < session_start_ns || stamp <= latest_ns_ || !packet.value("valid").toBool()) return;
  const auto doc = packet.value("document").toObject();
  const auto exchange = packet.value("exchange").toString();
  const auto recipient = packet.value("vehicle_id").toString();
  const auto device = doc.value("DEVICE").toVariant().toString();
  const auto cmd = doc.value("CMD").toVariant().toString().toLower();
  const bool brake = cmd == "1002" || cmd == "0x1002";
  const bool resume = cmd == "1001" || cmd == "0x1001";
  QString label;
  if (brake || resume) {
    if ((!recipient.isEmpty() && recipient != "FOD-102") || (!device.isEmpty() && device != "FOD-102") ||
        (recipient.isEmpty() && device.isEmpty()) || exchange == "FOD_CAR_RESPONSE" || exchange == "FOD_CAR_TARGET_CLIENT") return;
    label = brake ? QStringLiteral("制动指令") : QStringLiteral("继续指令");
  } else {
    if (recipient != "FOD-102" || (!exchange.isEmpty() && exchange != "autopilot.mission.direct")) return;
    const auto kind = packet.value("kind").toString();
    if (isFodMessage(packet))
      label = QStringLiteral("回收派单 · %1 个点").arg(packet.value("points").toArray().size());
    else if (kind == "mission" || kind == "route_control") label = QStringLiteral("路线指令");
    else return;
  }
  latest_ns_ = stamp;
  const QString mission = packet.value("mission_id").toVariant().toString();
  latest_->setText(QStringLiteral("%1 收到%2").arg(
      QDateTime::fromMSecsSinceEpoch(static_cast<qint64>(stamp / 1e6)).toString("HH:mm:ss"), label)
      + (mission.isEmpty() ? QString() : QStringLiteral(" · ") + mission));
  latest_->show();
}

void PlatformTaskView::receiveDetectorReport(const QJsonObject& packet, double session_start_ns)
{
  const double stamp = packet.value("system_ns").toDouble();
  const auto document = packet.value("document").toObject();
  const auto sender = document.contains("DEVICE") ? document.value("DEVICE") : packet.value("envelope").toObject().value("DEVICE");
  const auto device = sender.toVariant().toString().trimmed().toUpper();
  const auto source = packet.value("exchange").toString();
  const auto points = packet.value("points").toArray();
  if (stamp <= 0 || stamp < session_start_ns || !packet.value("valid").toBool() ||
      source != QStringLiteral("FOD_CAR_TARGET_CLIENT") || (device != "100" && device != "FOD-100") ||
      !isFodMessage(packet) || points.isEmpty()) return;
  int at = 0;
  while (at < tasks_.size() && tasks_.at(at).toObject().value("received_ns").toDouble() > stamp) ++at;
  if (at >= kDetectorHistory || (at < tasks_.size() && tasks_.at(at).toObject().value("received_ns").toDouble() == stamp)) return;
  QJsonArray children;
  for (const auto& point : points)
    children.append(pointRow(point.toObject(), QStringLiteral("已上报"), children.size() + 1));
  auto reports = tasks_;
  const QString mission = packet.value("mission_id").toVariant().toString();
  reports.insert(at, taskRow(QString::number(stamp, 'f', 0), mission.isEmpty() ? QStringLiteral("检测车上报") : mission,
                             QStringLiteral("已上报"), stamp, children));
  if (reports.size() > kDetectorHistory) reports.removeLast();
  showTasks(reports, QStringLiteral("本次打开后最近 %1 批上报 · 最新在前").arg(reports.size()));
}

void PlatformTaskView::showTasks(const QJsonArray& tasks, const QString& summary)
{
  summary_->setText(summary);
  if (tasks == tasks_) return;
  QSet<QString> collapsed;
  for (int i = 0; i < tree_->topLevelItemCount(); ++i) {
    auto* item = tree_->topLevelItem(i);
    if (!item->isExpanded()) collapsed.insert(item->data(Name, Qt::UserRole).toString());
  }
  const int scroll = tree_->verticalScrollBar()->value();
  tree_->setUpdatesEnabled(false);
  tree_->clear();
  tasks_ = tasks;
  for (const auto& value : tasks_) {
    const auto task = value.toObject();
    const auto points = task.value("points").toArray();
    const QString key = task.value("key").toString();
    const double stamp = task.value("received_ns").toDouble();
    auto* row = new QTreeWidgetItem(tree_);
    row->setData(Name, Qt::UserRole, key);
    row->setText(Name, task.value("title").toString());
    row->setText(State, task.value("state").toString());
    row->setText(Count, task.value("unknown_count").toBool() ? QStringLiteral("—") : QString::number(points.size()));
    row->setText(Received, stamp > 0 ? QDateTime::fromMSecsSinceEpoch(static_cast<qint64>(stamp / 1e6)).toString("HH:mm:ss.zzz") : QStringLiteral("—"));
    auto font = row->font(Name); font.setBold(true); row->setFont(Name, font);
    for (const auto& p : points) {
      const auto point = p.toObject();
      auto* child = new QTreeWidgetItem(row);
      child->setText(Name, point.value("title").toString());
      child->setText(State, point.value("state").toString());
      if (point.value("latitude").isDouble() && point.value("longitude").isDouble())
        child->setToolTip(Name, QStringLiteral("纬度 %1　经度 %2").arg(point.value("latitude").toDouble(), 0, 'f', 8)
                                                              .arg(point.value("longitude").toDouble(), 0, 'f', 8));
    }
    row->setExpanded(!collapsed.contains(key));
  }
  if (isVisible()) refreshDistances();
  tree_->verticalScrollBar()->setValue(scroll);
  tree_->setUpdatesEnabled(true);
}

void PlatformTaskView::setPosition(bool fresh, double latitude, double longitude)
{
  if (fresh == fresh_fix_ && (!fresh || (latitude == latitude_ && longitude == longitude_))) return;
  fresh_fix_ = fresh;
  latitude_ = latitude;
  longitude_ = longitude;
  if (isVisible()) refreshDistances();
}

void PlatformTaskView::showEvent(QShowEvent* event)
{
  QWidget::showEvent(event);
  refreshDistances();
}

void PlatformTaskView::refreshDistances()
{
  for (int i = 0; i < tasks_.size(); ++i) {
    auto* task = tree_->topLevelItem(i);
    const auto points = tasks_.at(i).toObject().value("points").toArray();
    for (int j = 0; j < points.size(); ++j) {
      const auto text = platformTargetDistance(points.at(j).toObject(), fresh_fix_, latitude_, longitude_);
      auto* child = task->child(j);
      if (child->text(Distance) != text) child->setText(Distance, text);
    }
  }
}
}
