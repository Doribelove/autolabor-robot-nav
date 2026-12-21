#include <autolabor_operator_gui/overview_targets.h>

#include <QHash>
#include <QJsonArray>
#include <QSet>
#include <cmath>

namespace autolabor_operator_gui
{
namespace
{
QString number(const QJsonValue& value)
{
  const double n = value.toDouble(-1);
  return n > 0 && n <= 9007199254740991. && std::floor(n) == n ? QString::number(n, 'f', 0) : QString();
}

bool sameReceipt(const QJsonObject& first, const QJsonObject& second)
{
  return first.value("received_ns").toDouble() > 0 && first.value("received_ns") == second.value("received_ns");
}
}

QVector<OverviewTarget> overviewTargets(const QJsonObject& platform,
                                        const QJsonObject& selectedGroup,
                                        const QJsonObject& manualPoint)
{
  QVector<OverviewTarget> targets;
  int queued = 0;
  const auto append = [&](const QJsonObject& point, OverviewTarget::Kind kind, int order = 0) {
    const double lat = point.value("latitude").toDouble(100.);
    const double lon = point.value("longitude").toDouble(200.);
    if (!std::isfinite(lat) || !std::isfinite(lon) || std::abs(lat) > 90. || std::abs(lon) > 180.) return;
    // A selected preview must not cover a live marker. Separate assignments
    // can legitimately share a position, so do not merge live work by GPS.
    if (kind == OverviewTarget::Selected)
      for (const auto& t : targets)
        if (t.latitude == lat && t.longitude == lon) return;
    auto id = number(point.value("fod_id"));
    const auto report = number(point.value("report_id"));
    if (id.isEmpty() && !report.isEmpty()) id = "#" + report;
    if (id.isEmpty()) id = point.value("name").toString().simplified().right(12);
    targets.append({kind, lat, lon, kind == OverviewTarget::Queued ? ++queued : order, id});
  };

  if (!platform.value("simulation").toBool() &&
      platform.value("vehicle_id").toString("FOD-102") == "FOD-102") {
    const auto run = platform.value("group_task").toObject();
    const auto group = run.value("group").toObject();
    const auto phase = run.value("state").toString();
    const bool active = run.value("active").toBool() && run.value("owns_status").toBool(true);
    const bool assigned = group.value("source").toString() == "platform_assignment";
    const auto report = assigned ? number(group.value("report_id")) : QString();
    const auto points = group.value("points").toArray();
    auto order = run.value("plan").toObject().value("order").toArray();
    if (order.isEmpty()) for (int i = 0; i < points.size(); ++i) order.append(i);
    const int visit = run.value("point_index").toInt() - 1;
    const int planned = visit >= 0 && visit < order.size() ? order.at(visit).toInt(-1) : -1;
    int current = run.value("original_index").toInt(planned);
    QSet<int> finished;
    for (const auto& value : run.value("results").toArray())
      finished.insert(value.toObject().value("original_index").toInt(-1));

    if (active && phase == "RECOVERING" && !finished.contains(current)) {
      auto point = run.value("current_point").toObject();
      if (point.isEmpty() && current >= 0 && current < points.size()) point = points.at(current).toObject();
      if (current < 0 && !point.isEmpty())
        for (int i = 0; i < points.size(); ++i)
          if (points.at(i).toObject() == point) { current = i; break; }
      if (assigned) point.insert("report_id", group.value("report_id"));
      append(point, OverviewTarget::Active);
    }
    if (active && !assigned && (phase == "RECOVERING" || phase == "REPORTING" ||
                               phase == "PLANNING" || phase == "NAVIGATING_TO_SYNC")) {
      for (int i = 0; i < order.size(); ++i) {
        const int index = order.at(i).toInt(-1);
        if (i <= visit || index == current || finished.contains(index) || index < 0 || index >= points.size()) continue;
        finished.insert(index);
        append(points.at(index).toObject(), OverviewTarget::Queued);
      }
    }

    // Each delivery includes completed siblings. The edited global order can
    // interleave several deliveries and is authoritative even after deletions.
    const auto queue = platform.value("detector_queue").toObject();
    QHash<QString, QJsonObject> pending;
    for (const auto& delivery : queue.value("assignments").toArray())
      for (const auto& entry : delivery.toObject().value("points").toArray()) {
        const auto point = entry.toObject();
        const auto key = number(point.value("report_id"));
        if (!key.isEmpty() && point.value("state").toString() == "queued" && !(active && key == report))
          pending.insert(key, point);
      }
    for (const auto& key : queue.value("pending_order").toArray())
      append(pending.take(number(key)), OverviewTarget::Queued);

    // A combo box can retain its previous selection after completion. In
    // particular an automatic single-point run has a different group key.
    const auto key = selectedGroup.value("key").toString();
    if (!active && queued == 0 && (key.isEmpty() || key != group.value("key").toString()) &&
        !(assigned && sameReceipt(selectedGroup, group)) &&
        !sameReceipt(selectedGroup, queue.value("latest").toObject()) &&
        platform.value("latest_fod").toObject().value("source").toString() != "local_cache") {
      int index = 0;
      for (const auto& point : selectedGroup.value("points").toArray())
        append(point.toObject(), OverviewTarget::Selected, ++index);
    }
  }
  append(manualPoint, OverviewTarget::Selected);
  return targets;
}
}
