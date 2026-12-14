#include <autolabor_operator_gui/overview_targets.h>
#include <QJsonArray>
#include <QtTest>

using namespace autolabor_operator_gui;

namespace
{
QJsonObject point(int id, int report = 0, const QString& state = "queued")
{
  return {{"latitude",30.0},{"longitude",104. + id * .001},{"fod_id",id},
          {"report_id",report},{"state",state}};
}

QJsonObject group()
{
  return {{"key","G"},{"received_ns",100},{"points",QJsonArray{point(1),point(2),point(3)}}};
}
}

class OverviewTargetsTest : public QObject
{
  Q_OBJECT
private slots:
  void editedQueueAcrossDeliveries()
  {
    const QJsonObject a{{"points",QJsonArray{point(1,11,"running"),point(2,12),point(3,13,"FAILED")}}};
    const QJsonObject b{{"points",QJsonArray{point(2,14),point(4,15),point(5,16,"COMPLETED")}}};
    const QJsonObject queue{{"assignments",QJsonArray{a,b}},{"pending_order",QJsonArray{14,12,15,14,13,16,99}}};
    const QJsonObject assignment{{"source","platform_assignment"},{"report_id",11}};
    const QJsonObject run{{"active",true},{"state","RECOVERING"},{"group",assignment},{"current_point",point(1)}};
    const auto result = overviewTargets({{"detector_queue",queue},{"group_task",run}},group(),point(1));
    QCOMPARE(result.size(), 4);
    QCOMPARE(result.at(0).kind, OverviewTarget::Active);
    QCOMPARE(result.at(0).id, QString("1"));
    for (int i = 1; i <= 2; ++i) {
      QCOMPARE(result.at(i).kind, OverviewTarget::Queued);
      QCOMPARE(result.at(i).order, i);
      QCOMPARE(result.at(i).id, QString("2"));
    }
    QCOMPARE(result.last().id, QString("4"));
    QCOMPARE(result.last().order, 3);
  }

  void manualGroupOrderAndPhases()
  {
    QJsonObject run{{"active",true},{"group",group()},{"state","NAVIGATING_TO_SYNC"},
                    {"current_point",point(99)},{"plan",QJsonObject{{"order",QJsonArray{2,0,1}}}}};
    auto view = [&]() { return overviewTargets({{"group_task",run}},group(),{}); };
    auto result = view();
    QCOMPARE(result.size(), 3);
    QCOMPARE(result.first().kind, OverviewTarget::Queued);
    QCOMPARE(result.first().id, QString("3"));
    run["state"] = "RECOVERING";
    run["results"] = QJsonArray{QJsonObject{{"original_index",2},{"success",false}}};
    run["point_index"] = 2;
    run["current_point"] = point(1);
    result = view();
    QCOMPARE(result.size(), 2);
    QCOMPARE(result.first().kind, OverviewTarget::Active);
    QCOMPARE(result.first().id, QString("1"));
    QCOMPARE(result.last().id, QString("2"));
    run["state"] = "REPORTING";
    QCOMPARE(view().size(), 1);
    run["state"] = "RETURNING";
    QVERIFY(view().isEmpty());
    run["active"] = false;
    QVERIFY(view().isEmpty());
  }

  void explicitSelectionAndNoHistory()
  {
    QJsonObject platform{{"vehicle_id","FOD-102"},{"routes",QJsonArray{group()}},{"groups",QJsonArray{group()}}};
    QVERIFY(overviewTargets(platform,{},{}).isEmpty());
    const auto preview = overviewTargets(platform,group(),point(1));
    QCOMPARE(preview.size(), 3);
    QCOMPARE(preview.at(1).kind, OverviewTarget::Selected);
    QCOMPARE(preview.at(1).order, 2);
    platform["detector_queue"] = QJsonObject{{"latest",QJsonObject{{"received_ns",100}}}};
    QVERIFY(overviewTargets(platform,group(),{}).isEmpty());
    const QJsonObject local{{"name","P1"},{"latitude",31.},{"longitude",104.}};
    const auto manual = overviewTargets({}, {}, local);
    QCOMPARE(manual.size(), 1);
    QCOMPARE(manual.first().id, QString("P1"));
    QCOMPARE(manual.first().order, 0);
  }

  void rejectsOtherVehiclesAndMalformedCoordinates()
  {
    QVERIFY(overviewTargets({{"vehicle_id","FOD-100"}},group(),{}).isEmpty());
    QVERIFY(overviewTargets({{"simulation",true}},group(),{}).isEmpty());
    QVERIFY(overviewTargets({{"latest_fod",QJsonObject{{"source","local_cache"}}}},group(),{}).isEmpty());
    QVERIFY(overviewTargets({}, {}, {{"latitude",30.}}).isEmpty());
    QVERIFY(overviewTargets({}, {}, {{"latitude",91.},{"longitude",104.}}).isEmpty());
  }
};

QTEST_APPLESS_MAIN(OverviewTargetsTest)
#include "test_overview_targets.moc"
