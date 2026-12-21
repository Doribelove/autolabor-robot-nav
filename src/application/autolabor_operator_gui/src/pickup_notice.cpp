#include <autolabor_operator_gui/pickup_notice.h>

#include <QStringList>
#include <QVariant>
#include <cmath>

namespace autolabor_operator_gui
{
bool needsRawReview(const QJsonObject& mode)
{
  const auto check = mode.value("verification").toObject();
  return mode.value("group_profile").toBool() && mode.value("state").toString() == "FOD_COMPLETE_STOP" &&
         mode.value("pickup_review_required").toBool() &&
         (check.value("side_review").toBool() || check.value("uncertain_review").toBool());
}

ReviewPreview reviewPreview(const QImage& raw, double raw_age, const QImage& debug,
                            double debug_age, double elapsed)
{
  // Never use a frame received before the stop. Five missed 10 Hz updates
  // invalidate the review picture, even if normal monitoring still shows it.
  const auto fresh = [elapsed](double age) { return age >= 0. && age <= .5 && age <= elapsed; };
  if (!raw.isNull() && fresh(raw_age))
    return {raw, QStringLiteral("现场复查 · 实时原图 /fod_camera/image_raw")};
  if (!debug.isNull() && fresh(debug_age))
    return {debug, QStringLiteral("原图未更新 · 回退至 YOLO11 标注 /fod/debug/image")};
  return {QImage(), QStringLiteral("现场复查 · 等待停车后的新画面")};
}

PickupNotice pickupNotice(const QJsonObject& mode, const QJsonObject& visual,
                          const QJsonObject& task)
{
  PickupNotice notice;
  const bool grouped = mode.value("group_profile").toBool();
  const auto state = mode.value("state").toString();
  const bool using_servo = grouped && state == "FOD_ACTIVE";
  const bool task_review = task.value("owns_status").toBool() &&
                           task.value("pickup_review_required").toBool();
  const auto check = mode.value("verification").toObject();
  const bool side = grouped && check.value("side_review").toBool();
  notice.review = task_review || mode.value("pickup_review_required").toBool() ||
                  (using_servo && visual.value("pickup_review_required").toBool());
  if (!grouped && !notice.review)
    return notice;

  QStringList parts;
  if (notice.review)
    parts << QStringLiteral("请保持停车，待现场确认，勿自动重试");
  const auto fod_id = task.value("current_point").toObject().value("fod_id");
  if (task_review && fod_id.isDouble())
    parts << QStringLiteral("FOD ID %1").arg(fod_id.toVariant().toString());
  const bool working = grouped && (mode.value("recovery_armed").toBool() || using_servo ||
                                  state == "ENTERING_FOD" || state == "FOD_VERIFY");
  if (working || (grouped && notice.review))
  {
    if (mode.value("person_detected").toBool())
      parts << QStringLiteral("检测到人员，请核查现场");
    else if (mode.contains("person_monitor_available") &&
             !mode.value("person_monitor_available").toBool())
      parts << QStringLiteral("人员识别不可用，请人工观察");
    else if (mode.contains("person_detected") && !mode.value("person_detected").isBool())
      parts << QStringLiteral("人员识别状态未知");
  }
  if (side)
  {
    const int track = check.value("side_track_id").toInt();
    parts << (track > 0 ? QStringLiteral("侧区疑似残留 #%1").arg(track) : QStringLiteral("侧区疑似残留"));
  }
  notice.attention = !parts.isEmpty();
  if (task_review)
    parts << task.value("pickup_hint").toString().simplified();
  if (working || notice.review)
    parts << mode.value("pickup_hint").toString().simplified();
  if (using_servo)
  {
    const QString phase = visual.value("state").toString();
    QString hint = visual.value("pickup_hint").toString().simplified();
    const double wait = visual.value("pickup_wait_sec").toDouble(-1.);
    if (phase == "ACQUIRE" && std::isfinite(wait) && wait >= 2.)
    {
      // Use the live timer even if the last detection frame predates this status.
      if (hint.startsWith(QStringLiteral("寻框已等待 ")) && hint.contains(QStringLiteral(" 秒，")))
        hint = hint.section(QStringLiteral(" 秒，"), 1);
      parts << QStringLiteral("寻框 %1 秒").arg(wait, 0, 'f', 1);
      notice.attention = true;
    }
    const int track = visual.value("target_track_id").toInt();
    const bool locked = visual.value("target_locked").toBool() && track > 0;
    if (!locked || hint != QStringLiteral("已锁定框 %1").arg(track))
      parts << hint;
    const int seed = mode.value("group_handoff_track_id").toInt();
    if (seed > 0)
      parts << QStringLiteral("交接 #%1").arg(seed);
    if (locked)
      parts << QStringLiteral("锁定 #%1").arg(track);

    const double width = visual.value("pickup_width_m").toDouble(-1.);
    const double shift = visual.value("pickup_shift_m").toDouble(-1.);
    if (width > 0. && std::isfinite(width))
      parts << QStringLiteral("估宽 %1 cm").arg(100. * width, 0, 'f', 1);
    if (shift >= 0. && std::isfinite(shift))
      parts << QStringLiteral("短时位移 %1 cm").arg(100. * shift, 0, 'f', 1);
  }
  const double stop = mode.value("predicted_stop_m").toDouble(-1.);
  if (working && !notice.review && stop >= 0. && std::isfinite(stop))
    parts << QStringLiteral("预计滑行 %1 m").arg(stop, 0, 'f', 2);
  parts.removeAll(QString());
  parts.removeDuplicates();
  notice.text = parts.join(QStringLiteral("  ·  "));
  return notice;
}
}
