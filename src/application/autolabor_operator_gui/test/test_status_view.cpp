#include <autolabor_operator_gui/status_view.h>
#include <QtTest>
#include <limits>

using namespace autolabor_operator_gui;

class StatusViewTest : public QObject
{
  Q_OBJECT
  const QJsonObject fixed{{"stamp", 100.}, {"fix_quality", 4}, {"satellites", 39},
                          {"differential_age_s", 1.2}};
  const QJsonObject online{{"vehicle_id", "FOD-102"}, {"connected", true},
                           {"gps_available", true}, {"position_publishing", true},
                           {"last_confirmed_ms", 99500.}};
private Q_SLOTS:
  void solution_data()
  {
    QTest::addColumn<int>("code");
    QTest::addColumn<QString>("label");
    QTest::addColumn<int>("color");
    QTest::newRow("fixed") << 4 << QStringLiteral("RTK 固定解") << int(Health::Good);
    QTest::newRow("float") << 5 << QStringLiteral("RTK 浮点解") << int(Health::Warning);
    QTest::newRow("single") << 1 << QStringLiteral("单点定位") << int(Health::Limited);
    QTest::newRow("differential") << 2 << QStringLiteral("差分定位") << int(Health::Limited);
    QTest::newRow("invalid-with-older-fix") << 0 << QStringLiteral("无定位") << int(Health::Bad);
  }
  void solution()
  {
    QFETCH(int, code);
    QFETCH(QString, label);
    QFETCH(int, color);
    auto msg = fixed;
    msg["fix_quality"] = code;
    const auto view = gnssStatus(msg, .1, 100.1, true, true, true);
    QCOMPARE(view.state, label);
    QCOMPARE(int(view.health), color);
    QCOMPARE(view.qualityCode, code);
    QCOMPARE(view.satellites, QStringLiteral("39"));
    QCOMPARE(view.correctionAge, QStringLiteral("1.2 s"));
  }
  void emptyAndZeroAreDifferent()
  {
    auto msg = fixed;
    msg["differential_age_s"] = QJsonValue::Null;
    msg["satellites"] = 0;
    msg["fix_quality"] = 0;
    const auto noFix = gnssStatus(msg, .1, 100.1, false, false, false);
    QCOMPARE(noFix.state, QStringLiteral("无定位"));
    QCOMPARE(noFix.satellites, QStringLiteral("0"));
    QCOMPARE(noFix.correctionAge, QStringLiteral("--"));
    msg["differential_age_s"] = 0;
    QCOMPARE(gnssStatus(msg, .1, 100.1, true, true, true).correctionAge, QStringLiteral("0.0 s"));
  }
  void noStaleGreen()
  {
    const double never = std::numeric_limits<double>::infinity();
    QCOMPARE(gnssStatus({}, never, 100., true, true, true).detail, QStringLiteral("RTK 未知"));
    QCOMPARE(gnssStatus({}, .1, 100., true, true, true).state, QStringLiteral("质量未知"));
    QCOMPARE(gnssStatus(fixed, .1, 111., true, true, true).state, QStringLiteral("GGA 超时"));
    QCOMPARE(gnssStatus(fixed, 3., 100., true, true, true).satellites, QStringLiteral("--"));
    QVERIFY(gnssStatus(fixed, .1, 100., true, false, true).health != Health::Good);
    QVERIFY(gnssStatus(fixed, .1, 100., true, true, false).health != Health::Good);
    QVERIFY(gnssStatus(fixed, .1, 100., false, false, false).health != Health::Good);
  }
  void platformWithoutOldBridge()
  {
    auto status = rabbitStatus(online, true, true, false, false, false, 100000);
    QCOMPARE(status.health, Health::Good);
    QCOMPARE(status.detail, QStringLiteral("102 · 上报中"));
    status = rabbitStatus(online, true, true, false, false, false, 102500);
    QCOMPARE(status.detail, QStringLiteral("102 · 待上报"));
    auto msg = online;
    msg["gps_available"] = false;
    QCOMPARE(rabbitStatus(msg, true, true, false, false, false, 100000).detail, QStringLiteral("102 · 等定位"));
    msg["connected"] = false;
    QCOMPARE(rabbitStatus(msg, true, true, true, true, true, 100000).health, Health::Bad);
    QCOMPARE(rabbitStatus(online, true, false, true, true, true, 100000).state, QStringLiteral("状态过期"));
    QCOMPARE(rabbitStatus(online, true, true, true, true, false, 100000).health, Health::Good);
  }
  void noFalseLivePlatform()
  {
    QCOMPARE(rabbitStatus({}, false, false, true, true, true, 100000).detail, QStringLiteral("旧桥接"));
    QCOMPARE(rabbitStatus({}, false, false, false, false, false, 100000).health, Health::Idle);
    QVERIFY(rabbitStatus({}, true, true, true, true, true, 100000).health != Health::Good);
    auto msg = online;
    msg["simulation"] = true;
    QVERIFY(rabbitStatus(msg, true, true, false, false, false, 100000).health != Health::Good);
    msg["vehicle_id"] = "FOD-100";
    QCOMPARE(rabbitStatus(msg, true, true, false, false, false, 100000).state, QStringLiteral("车辆不符"));
  }
};

QTEST_APPLESS_MAIN(StatusViewTest)
#include "test_status_view.moc"
