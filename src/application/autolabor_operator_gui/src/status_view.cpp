#include <autolabor_operator_gui/status_view.h>

#include <cmath>

namespace autolabor_operator_gui
{
CardStatus rabbitStatus(const QJsonObject& platform, bool platformReceived, bool platformFresh,
                        bool legacyReceived, bool legacyFresh, bool legacyConnected, qint64 nowMs)
{
  // Never let the optional legacy queue mask a lost platform connection.
  if (!platformReceived)
  {
    if (!legacyReceived)
      return {Health::Idle, QStringLiteral("等待状态"), QStringLiteral("平台通信")};
    if (!legacyFresh)
      return {Health::Warning, QStringLiteral("状态过期"), QStringLiteral("旧桥接")};
    return {legacyConnected ? Health::Good : Health::Bad,
            legacyConnected ? QStringLiteral("已连接") : QStringLiteral("已断开"),
            QStringLiteral("旧桥接")};
  }
  if (!platformFresh)
    return {Health::Warning, QStringLiteral("状态过期"), QStringLiteral("平台未更新")};
  const QString vehicle = platform.value("vehicle_id").toString();
  if (!platform.value("connected").isBool() || vehicle.isEmpty())
    return {Health::Warning, QStringLiteral("状态异常"), QStringLiteral("平台通信")};
  if (vehicle != QStringLiteral("FOD-102"))
    return {Health::Warning, QStringLiteral("车辆不符"), vehicle.left(10)};
  if (!platform.value("connected").toBool())
    return {Health::Bad, QStringLiteral("已断开"), QStringLiteral("102 · 重连中")};
  if (platform.value("simulation").toBool())
    return {Health::Warning, QStringLiteral("模拟连接"), QStringLiteral("102 · 演示")};
  if (!platform.value("gps_available").toBool())
    return {Health::Warning, QStringLiteral("已连接"), QStringLiteral("102 · 等定位")};
  const double elapsed = nowMs - platform.value("last_confirmed_ms").toDouble();
  if (platform.value("position_publishing").toBool() && elapsed >= 0 && elapsed < 3000)
    return {Health::Good, QStringLiteral("已连接"), QStringLiteral("102 · 上报中")};
  return {Health::Warning, QStringLiteral("已连接"), QStringLiteral("102 · 待上报")};
}

GnssStatus gnssStatus(const QJsonObject& gga, double ggaAge, double rosNow,
                      bool fixReceived, bool fixCurrent, bool fixValid)
{
  GnssStatus view;
  const auto show = [&view](Health health, const QString& state, const QString& detail) {
    view.health = health;
    view.state = state;
    view.detail = detail;
    return view;
  };
  const double stamp = gga.value("stamp").toDouble();
  if (!std::isfinite(ggaAge) && !fixReceived)
    return show(Health::Idle, QStringLiteral("无数据"), QStringLiteral("等待 GNSS"));
  if (std::isfinite(ggaAge) && (ggaAge > 2.0 || (stamp > 0 && std::abs(rosNow - stamp) > 2.0)))
    return show(Health::Bad, QStringLiteral("GGA 超时"), QStringLiteral("质量未知"));

  const int quality = gga.value("fix_quality").toInt(-1);
  if (stamp > 0 && quality >= 0 && quality <= 9)
  {
    view.qualityCode = quality;
    const int satellites = gga.value("satellites").toInt(-1);
    if (satellites >= 0 && satellites <= 999)
      view.satellites = QString::number(satellites);
    const double age = gga.value("differential_age_s").toDouble(-1);
    if (age >= 0 && std::isfinite(age))
      view.correctionAge = QString::number(age, 'f', 1) + QStringLiteral(" s");
  }
  const QString detail = QStringLiteral("%1星 · 差分%2").arg(view.satellites, view.correctionAge);
  // A no-fix GGA may have no coordinates, so /gps/fix can still contain an earlier position.
  if (quality == 0 || (fixCurrent && !fixValid))
    return show(Health::Bad, QStringLiteral("无定位"), detail);
  if (!fixReceived)
    return show(Health::Idle, QStringLiteral("等待坐标"), detail);
  if (!fixCurrent)
    return show(Health::Bad, QStringLiteral("定位超时"), QStringLiteral("坐标未更新"));
  if (!std::isfinite(ggaAge))
    return show(Health::Idle, QStringLiteral("有定位"), QStringLiteral("RTK 未知"));
  if (view.qualityCode < 0)
    return show(Health::Warning, QStringLiteral("质量未知"), QStringLiteral("GGA 异常"));

  switch (quality)
  {
    case 4: return show(Health::Good, QStringLiteral("RTK 固定解"), detail);
    case 5: return show(Health::Warning, QStringLiteral("RTK 浮点解"), detail);
    case 1: return show(Health::Limited, QStringLiteral("单点定位"), detail);
    case 2: return show(Health::Limited, QStringLiteral("差分定位"), detail);
    case 6: return show(Health::Limited, QStringLiteral("推算位置"), detail);
    default: return show(Health::Warning, QStringLiteral("质量码 %1").arg(quality), detail);
  }
}
}
