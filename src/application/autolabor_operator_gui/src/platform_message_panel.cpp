#include <autolabor_operator_gui/platform_message_panel.h>

#include <QComboBox>
#include <QDateTime>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <QtMath>
#include <algorithm>
#include <cmath>

namespace autolabor_operator_gui
{
namespace
{
constexpr int kHistoryLimit = 50;
constexpr int kStampRole = Qt::UserRole + 1;
constexpr int kPreviewChars = 8000;

QString messageHeading(const QJsonObject& packet, double stamp_ns)
{
  const auto doc = packet.value("document").toObject();
  const QString kind = packet.value("kind").toString();
  const QString datatype = packet.value("datatype").toString();
  const QString exchange = packet.value("exchange").toString();
  QString cmd = doc.value("CMD").toVariant().toString();
  if (cmd.startsWith("0x", Qt::CaseInsensitive)) cmd.remove(0, 2);
  const QString route_type = doc.value("type").toString();
  const QString operation = doc.value("command").toString(doc.value("action").toString());
  const bool fod = kind == "fod_targets" || kind == "fod_point_groups" || kind == "fod_alert";
  const bool control = cmd == "1001" || cmd == "1002" || kind == "route_control";
  QStringList parts{QDateTime::fromMSecsSinceEpoch(static_cast<qint64>(stamp_ns / 1e6))
                        .toString(QStringLiteral("HH:mm:ss.zzz"))};
  if (!cmd.isEmpty()) parts << QStringLiteral("CMD%1").arg(cmd);
  if (!datatype.isEmpty()) parts << datatype;
  if (cmd == "1001") parts << QStringLiteral("继续");
  else if (cmd == "1002") parts << QStringLiteral("制动");
  else if (fod) {
    if (exchange == QStringLiteral("FOD_CAR_TARGET_CLIENT")) parts << QStringLiteral("探测车上报平台");
    else if (exchange == QStringLiteral("autopilot.mission.direct")) parts << QStringLiteral("平台下发 FOD");
    else parts << QStringLiteral("FOD 目标消息");
  }
  else if (kind == "mission" || kind == "route_control")
    parts << (route_type.isEmpty() ? QStringLiteral("路线指令") : QStringLiteral("路线指令 %1").arg(route_type));
  else if (kind == "route_information") parts << QStringLiteral("底图路线信息");
  else if (cmd.isEmpty() && datatype.isEmpty() && operation.isEmpty())
    parts << (packet.value("valid").toBool() ? QStringLiteral("平台消息") : QStringLiteral("未解析消息"));
  if (!operation.isEmpty() && operation != route_type) parts << QStringLiteral("指令 %1").arg(operation);

  const QString vehicle = packet.value("vehicle_id").toVariant().toString();
  const QString device = doc.value("DEVICE").toVariant().toString();
  if (!device.isEmpty()) {
    if (fod) parts << QStringLiteral("报点设备 %1").arg(device);
    else if (control && device != vehicle) parts << QStringLiteral("指令对象 %1").arg(device);
    else if (!control) parts << QStringLiteral("设备 %1").arg(device);
  }
  if (!vehicle.isEmpty()) parts << QStringLiteral("接收车 %1").arg(vehicle);
  else if (fod) parts << QStringLiteral("共享点位（未指定接收车）");
  else if (control && device.isEmpty()) parts << QStringLiteral("未指定接收车");
  return parts.join(QStringLiteral("  ·  "));
}

QString messageResult(const QJsonObject& packet)
{
  QStringList fields;
  const QString mission = packet.value("mission_id").toVariant().toString();
  if (!mission.isEmpty()) fields << QStringLiteral("任务 %1").arg(mission);
  const auto points = packet.value("points").toArray();
  if (!points.isEmpty()) {
    fields << QStringLiteral("%1 个点").arg(points.size());
    QStringList ids;
    for (const auto& value : points) {
      const auto id = value.toObject().value("fod_id");
      if (id.isDouble()) ids << QString::number(id.toVariant().toLongLong());
      if (ids.size() == 6) break;
    }
    if (!ids.isEmpty()) {
      const bool abbreviated = ids.size() == 6;
      if (abbreviated) ids.removeLast();
      fields << QStringLiteral("FOD ID %1%2").arg(ids.join(QStringLiteral("、")),
                 abbreviated ? QStringLiteral(" 等") : QString());
    }
    const auto point = points.first().toObject();
    if (point.value("latitude").isDouble() && point.value("longitude").isDouble())
      fields << QStringLiteral("%1纬度 %2，经度 %3").arg(points.size() > 1 ? QStringLiteral("首点") : QString())
                    .arg(point.value("latitude").toDouble(), 0, 'f', 8)
                    .arg(point.value("longitude").toDouble(), 0, 'f', 8);
  }
  fields << packet.value("task_handling").toString(QStringLiteral("等待处理结果"));
  return fields.join(QStringLiteral("  ·  "));
}

QString rawPreview(const QJsonObject& packet)
{
  const auto encoded = packet.value("raw_base64").toString();
  // Limit the preview even for broadcast maps containing thousands of coordinates.
  const int max_encoded = 4 * (kPreviewChars + 1);
  const QByteArray bytes = QByteArray::fromBase64(encoded.left(max_encoded).toLatin1());
  QString body = QString::fromUtf8(bytes);
  if (encoded.size() <= max_encoded && body.size() <= kPreviewChars) {
    const auto json = QJsonDocument::fromJson(bytes);
    if (!json.isNull()) body = QString::fromUtf8(json.toJson(QJsonDocument::Indented)).trimmed();
  }
  if (encoded.size() > max_encoded || body.size() > kPreviewChars)
    body = body.left(kPreviewChars) + QStringLiteral("\n… 完整原文见接收日志 received.jsonl");
  return packet.value("exchange").toString() + QLatin1Char('\n') + body +
         QStringLiteral("\n处理　") + packet.value("task_handling").toString();
}
}  // namespace

QString platformFodLabel(const QJsonObject& point)
{
  const auto id = point.value("fod_id");
  return id.isDouble() ? QStringLiteral("FOD ID %1").arg(id.toVariant().toLongLong()) : QString();
}

QString platformHeartbeatText(const QJsonObject& heartbeat)
{
  if (!heartbeat.value("error_code").isDouble()) return QStringLiteral("等待心跳确认");
  const qint64 code = heartbeat.value("error_code").toVariant().toLongLong();
  const int status = heartbeat.value("status").toInt();
  const QString fod = platformFodLabel(heartbeat);
  if (fod.isEmpty()) return QStringLiteral("设备 ERRORCODE %1 · STATUS %2").arg(code).arg(status);
  const qint64 id = heartbeat.value("fod_id").toVariant().toLongLong();
  if (code != id && code / 100 != id)
    return QStringLiteral("ERRORCODE %1 · STATUS %2（与 %3 不匹配）").arg(code).arg(status).arg(fod);
  const QString state = status == 6 ? QStringLiteral("回收成功") :
                        status == 7 ? QStringLiteral("回收失败") : QStringLiteral("回收中");
  const qint64 reason = code == id ? 0 : code % 100;
  QString detail = QStringLiteral("原因 %1").arg(reason, 2, 10, QLatin1Char('0'));
  if (reason == 1) detail += QStringLiteral("（复查仍有 FOD）");
  return QStringLiteral("%1 · %2 · STATUS %3 · ERRORCODE %4 · %5")
      .arg(fod, state).arg(status).arg(code).arg(detail);
}

QString platformTargetDistance(const QJsonObject& point, bool fresh_fix, double latitude, double longitude)
{
  const auto lat = point.value("latitude");
  const auto lon = point.value("longitude");
  if (!lat.isDouble() || !lon.isDouble() || !(std::abs(lat.toDouble()) <= 90.0 && std::abs(lon.toDouble()) <= 180.0))
    return QStringLiteral("等待有效目标");
  if (!fresh_fix || !(std::abs(latitude) <= 90.0 && std::abs(longitude) <= 180.0))
    return QStringLiteral("等待有效 GPS");
  const double north = std::sin(qDegreesToRadians(lat.toDouble() - latitude) / 2);
  const double east = std::sin(qDegreesToRadians(lon.toDouble() - longitude) / 2);
  const double a = north * north + std::cos(qDegreesToRadians(latitude)) *
                   std::cos(qDegreesToRadians(lat.toDouble())) * east * east;
  const double metres = 2 * 6371008.8 * std::asin(std::sqrt(std::min(1.0, std::max(0.0, a))));
  return QStringLiteral("%1 米").arg(metres, 0, 'f', 1);
}

PlatformMessagePanel::PlatformMessagePanel(double session_start_ns, QWidget* parent)
  : QGroupBox(QStringLiteral("最新收到"), parent), session_start_ns_(session_start_ns)
{
  auto* layout = new QVBoxLayout(this);
  auto* line = new QHBoxLayout;
  latest_ = new QLabel(QStringLiteral("等待本次打开后收到的远程消息"), this);
  latest_->setObjectName(QStringLiteral("latestPlatformMessage"));
  latest_->setTextFormat(Qt::PlainText);
  latest_->setWordWrap(true);
  latest_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  latest_->setStyleSheet(QStringLiteral("font-weight:bold;color:#a8d9ff;"));
  line->addWidget(latest_, 1);
  auto* toggle = new QPushButton(QStringLiteral("原文和历史"), this);
  toggle->setCheckable(true);
  line->addWidget(toggle);
  layout->addLayout(line);
  result_ = new QLabel(this);
  result_->setObjectName(QStringLiteral("latestPlatformResult"));
  result_->setTextFormat(Qt::PlainText);
  result_->setWordWrap(true);
  result_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  layout->addWidget(result_);
  auto* details = new QWidget(this);
  auto* detail_layout = new QVBoxLayout(details);
  detail_layout->setContentsMargins(0, 0, 0, 0);
  history_ = new QComboBox(details);
  history_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  detail_layout->addWidget(history_);
  original_ = new QPlainTextEdit(details);
  original_->setObjectName(QStringLiteral("platformReceivedMessages"));
  original_->setReadOnly(true);
  original_->setMaximumHeight(150);
  detail_layout->addWidget(original_);
  layout->addWidget(details);
  details->hide();
  connect(toggle, &QPushButton::toggled, details, &QWidget::setVisible);
  connect(history_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
    original_->setPlainText(history_->itemData(index).toString());
  });
}

void PlatformMessagePanel::receive(const QJsonObject& packet)
{
  const double stamp_ns = packet.value("system_ns").toDouble();
  if (stamp_ns < session_start_ns_ || stamp_ns <= 0.0) return;
  int position = 0;
  while (position < history_->count() && history_->itemData(position, kStampRole).toDouble() > stamp_ns)
    ++position;
  if (position >= kHistoryLimit) return;
  const QString heading = messageHeading(packet, stamp_ns);
  const QString preview = rawPreview(packet);
  if (history_->itemData(position, kStampRole).toDouble() == stamp_ns &&
      history_->itemText(position) == heading && history_->itemData(position).toString() == preview)
    return;

  const int previous = history_->currentIndex();
  const bool follow_latest = previous <= 0;
  int selected = follow_latest ? 0 : previous + (position <= previous ? 1 : 0);
  if (selected >= kHistoryLimit) selected = 0;
  const QSignalBlocker blocker(history_);
  history_->insertItem(position, heading, preview);
  history_->setItemData(position, stamp_ns, kStampRole);
  if (history_->count() > kHistoryLimit) history_->removeItem(kHistoryLimit);
  history_->setCurrentIndex(selected);
  if (selected == 0 && (position == 0 || !follow_latest))
    original_->setPlainText(history_->currentData().toString());
  if (position == 0) {
    latest_->setText(heading);
    result_->setText(messageResult(packet));
  }
}
}  // namespace autolabor_operator_gui
