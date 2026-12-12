#include <autolabor_operator_gui/platform_message_panel.h>
#include <autolabor_operator_gui/platform_task_view.h>

#include <QComboBox>
#include <QDialog>
#include <QJsonArray>
#include <QJsonObject>
#include <QLabel>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTimer>
#include <QTreeWidget>
#include <QtTest>

using autolabor_operator_gui::PlatformMessagePanel;

namespace
{
QJsonObject receipt(double stamp, const QString& cmd, const QString& device, const QString& handling)
{
  return {{"system_ns", stamp}, {"document", QJsonObject{{"CMD", cmd}, {"DEVICE", device}}},
          {"kind", cmd == "1007" ? "fod_targets" : "other_json"}, {"valid", true},
          {"exchange", "field"}, {"raw_base64", QString::fromLatin1(cmd.toUtf8().toBase64())},
          {"task_handling", handling}};
}
}

class PlatformMessageTest : public QObject
{
  Q_OBJECT
private slots:
  void editPendingPointsUsesExecutionOrderAndOnlyAppliesOnConfirmation()
  {
    autolabor_operator_gui::PlatformTaskView view("等待");
    const auto point = [](int id, int position) {
      return QJsonObject{{"report_id",id},{"fod_id",id + 100},{"queue_position",position},
                         {"state",position ? "queued" : "running"},{"latitude",30.},{"longitude",104.}};
    };
    const QJsonObject a{{"first_id",1},{"mission_id","A"},{"points",QJsonArray{point(1,0),point(2,2)}}};
    const QJsonObject b{{"first_id",3},{"mission_id","B"},{"points",QJsonArray{point(4,1),point(3,3)}}};
    QJsonObject queue{{"assignments",QJsonArray{a,b}},{"pending",3},{"pending_order",QJsonArray{4,2,3}}};
    view.showRecovery({{"detector_queue",queue}}, true);
    view.setPosition(true, 30., 104.);
    const auto* tree = view.findChild<QTreeWidget*>();
    QVERIFY(tree->topLevelItem(0)->child(1)->text(0).contains("待收第 2 位"));
    const auto button = [](QDialog* dialog, const QString& text) -> QPushButton* {
      for (auto* b : dialog->findChildren<QPushButton*>())
        if (b->text() == text) return b;
      return nullptr;
    };
    QTimer::singleShot(0, &view, [&]() {
      auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
      Q_ASSERT(dialog);
      QTimer::singleShot(1000, dialog, &QDialog::reject);
      auto* list = dialog->findChild<QListWidget*>();
      QCOMPARE(list->count(), 3);
      QCOMPARE(list->item(0)->data(Qt::UserRole).toInt(), 4);
      QVERIFY(list->item(0)->text().contains("FOD ID 104"));
      QVERIFY(list->item(0)->text().contains("0.0 米"));
      QVERIFY(!button(dialog, "应用")->isEnabled());
      QVERIFY(!button(dialog, "上移")->isEnabled());
      list->setCurrentRow(2);
      QVERIFY(!button(dialog, "下移")->isEnabled());
      button(dialog, "上移")->click();  // 4, 3, 2
      button(dialog, "下移")->click();  // restore initial order
      QVERIFY(!button(dialog, "应用")->isEnabled());
      button(dialog, "置顶")->click();  // 3, 4, 2
      list->setCurrentRow(1);
      button(dialog, "移出队列")->click();  // 3, 2
      const QJsonObject c{{"first_id",5},{"mission_id","C"},{"points",QJsonArray{point(5,4)}}};
      queue["assignments"] = QJsonArray{a,b,c};
      queue["pending_order"] = QJsonArray{4,2,3,5};
      queue["pending"] = 4;
      view.showRecovery({{"detector_queue",queue}}, true);
      button(dialog, "应用")->click();
    });
    const auto selection = view.editPendingQueue();
    QCOMPARE(selection.value("original_ids").toArray(), QJsonArray({4,2,3}));
    QCOMPARE(selection.value("ordered_ids").toArray(), QJsonArray({3,2}));
    QTimer::singleShot(0, &view, [&]() {
      auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
      Q_ASSERT(dialog);
      QTimer::singleShot(1000, dialog, &QDialog::reject);
      QCOMPARE(dialog->findChild<QListWidget*>()->count(), 4);
      button(dialog, "移出队列")->click();
      button(dialog, "取消")->click();
    });
    QVERIFY(view.editPendingQueue().isEmpty());
  }

  void recoveryListsEveryBatchAndRefreshesEveryDistance()
  {
    autolabor_operator_gui::PlatformTaskView view("等待");
    view.show();
    auto* tree = view.findChild<QTreeWidget*>();
    QJsonObject a{{"report_id",8},{"fod_id",210005},{"state","running"},{"latitude",30.0},{"longitude",104.0}};
    QJsonObject b{{"report_id",9},{"fod_id",210006},{"state","queued"},{"latitude",30.001},{"longitude",104.0}};
    QJsonObject c = b;
    c["report_id"] = 10;
    c["fod_id"] = 3;
    QJsonObject first{{"mission_id","MISSION-001-0"},{"received_ns",1e9},{"first_id",8},{"points",QJsonArray{a,b}}};
    QJsonObject second{{"mission_id","MISSION-001-0"},{"received_ns",2e9},{"first_id",10},{"points",QJsonArray{c}}};
    QJsonObject platform{{"detector_queue",QJsonObject{{"pending",2},{"assignments",QJsonArray{first,second}}}},
                         {"group_task",QJsonObject{{"active",true},{"group",QJsonObject{{"source","platform_assignment"},{"report_id",8}}}}}};
    view.showRecovery(platform, true);
    QCOMPARE(tree->topLevelItemCount(), 2);
    auto* row = tree->topLevelItem(0);
    QCOMPARE(row->text(2), QString("2"));
    QCOMPARE(tree->topLevelItem(1)->text(2), QString("1"));
    QCOMPARE(row->child(0)->text(1), QString("回收中"));
    QCOMPARE(row->child(1)->text(1), QString("排队中"));
    QVERIFY(row->child(0)->text(0).contains("210005"));
    QVERIFY(row->child(1)->text(0).contains("210006"));
    QCOMPARE(row->child(0)->text(3), QString("等待有效 GPS"));
    view.setPosition(true, 30., 104.);
    QCOMPARE(row->child(0)->text(3), QString("0.0 米"));
    QCOMPARE(row->child(1)->text(3), QString("111.2 米"));
    row->setExpanded(false);
    view.setPosition(true, 30.001, 104.);
    QCOMPARE(row->child(1)->text(3), QString("0.0 米"));
    QCOMPARE(tree->topLevelItem(1)->child(0)->text(3), QString("0.0 米"));
    QVERIFY(!row->isExpanded());
    view.setPosition(false, 30.001, 104.);
    QCOMPARE(row->child(1)->text(3), QString("等待有效 GPS"));
    view.showRecovery(platform, false);
    QCOMPARE(tree->topLevelItemCount(), 0);
  }

  void showsQueuedRoutesAndStopProgressWithoutRepeatingFodTasks()
  {
    autolabor_operator_gui::PlatformTaskView view("等待");
    QJsonObject stop{{"latitude",30.},{"longitude",104.},{"action","stop"}};
    QJsonObject route{{"key","r1"},{"mission_id","M1"},{"points",QJsonArray{stop,stop}}};
    QJsonObject next = route; next["key"] = "r2";
    QJsonObject run{{"active",true},{"state","WAITING_NEXT"},{"point_index",1},{"results",QJsonArray{stop}},
                    {"route",route},{"pending_routes",QJsonArray{next}}};
    view.showRecovery(QJsonObject{{"route_task",run}}, true);
    auto* tree = view.findChild<QTreeWidget*>();
    QCOMPARE(tree->topLevelItemCount(), 2);
    QCOMPARE(tree->topLevelItem(0)->child(0)->text(1), QString("等待 next"));
    QCOMPARE(tree->topLevelItem(1)->text(1), QString("排队中"));
    QCOMPARE(tree->topLevelItem(1)->text(2), QString("2"));
  }

  void detectorShowsOnlyThisSessionsReportsFrom100AndKeepsAllPoints()
  {
    autolabor_operator_gui::PlatformTaskView view("等待");
    view.show();
    auto* tree = view.findChild<QTreeWidget*>();
    QJsonObject report = receipt(3e9,"1007","100","上报");
    report["exchange"] = "FOD_CAR_TARGET_CLIENT";
    QJsonObject point{{"latitude",30.0},{"longitude",104.0}};
    report["points"] = QJsonArray{point,point};
    view.receiveDetectorReport(report, 4e9);
    QCOMPARE(tree->topLevelItemCount(), 0);
    view.receiveDetectorReport(report, 1e9);
    view.receiveDetectorReport(report, 1e9);
    auto other = report;
    other["system_ns"] = 4e9; other["document"] = QJsonObject{{"DEVICE",105}};
    view.receiveDetectorReport(other, 1e9);
    other["document"] = QJsonObject{{"DEVICE",100}}; other["exchange"] = "autopilot.mission.direct";
    view.receiveDetectorReport(other, 1e9);
    other["exchange"] = "FOD_CAR_TARGET_CLIENT"; other["kind"] = "route_information";
    view.receiveDetectorReport(other, 1e9);
    QCOMPARE(tree->topLevelItemCount(), 1);
    QCOMPARE(tree->topLevelItem(0)->childCount(), 2);
    view.setPosition(true,30.,104.);
    QCOMPARE(tree->topLevelItem(0)->child(1)->text(3), QString("0.0 米"));
    autolabor_operator_gui::PlatformTaskView recovery("等待");
    auto* latest = recovery.findChild<QLabel*>("latestRecoveryReceipt");
    recovery.receiveRecoveryMessage(report, 1e9);
    QVERIFY(latest->text().isEmpty());
    auto dispatch = report; dispatch["exchange"] = "autopilot.mission.direct"; dispatch["vehicle_id"] = "FOD-102";
    recovery.receiveRecoveryMessage(dispatch, 1e9);
    QVERIFY(latest->text().contains("回收派单"));
    report["system_ns"] = 5e9;
    recovery.receiveRecoveryMessage(report, 1e9);
    QVERIFY(latest->text().contains("回收派单"));
  }

  void distancesUseTheCurrentFixAndShowMissingData()
  {
    using autolabor_operator_gui::platformTargetDistance;
    QJsonObject point{{"latitude", 30.0}, {"longitude", 104.0}};
    QCOMPARE(platformTargetDistance(point, true, 30.0, 104.0), QStringLiteral("0.0 米"));
    QCOMPARE(platformTargetDistance(point, true, 30.001, 104.0), QStringLiteral("111.2 米"));
    QCOMPARE(platformTargetDistance(point, true, 30.0, 104.001), QStringLiteral("96.3 米"));
    QCOMPARE(platformTargetDistance(point, false, 30.0, 104.0), QStringLiteral("等待有效 GPS"));
    QCOMPARE(platformTargetDistance(point, true, 91.0, 104.0), QStringLiteral("等待有效 GPS"));
    QCOMPARE(platformTargetDistance(QJsonObject(), true, 30.0, 104.0), QStringLiteral("等待有效目标"));
  }

  void distinguishesDetectorFromControlRecipient()
  {
    PlatformMessagePanel panel(1);
    auto* latest = panel.findChild<QLabel*>("latestPlatformMessage");
    auto* result = panel.findChild<QLabel*>("latestPlatformResult");
    auto report = receipt(1000000, "1007", "100", "已保存");
    report["exchange"] = "FOD_CAR_TARGET_CLIENT";
    report["points"] = QJsonArray{QJsonObject{{"latitude", 30.33160843}, {"longitude", 104.43763323}}};
    panel.receive(report);
    QVERIFY(latest->text().contains("CMD1007"));
    QVERIFY(latest->text().contains("探测车上报平台"));
    QVERIFY(latest->text().contains("报点设备 100"));
    QVERIFY(latest->text().contains("共享点位"));
    QVERIFY(result->text().contains("1 个点"));
    QVERIFY(result->text().contains("30.33160843"));
    QVERIFY(result->text().contains("104.43763323"));
    QVERIFY(result->text().contains("已保存"));
    panel.receive(QJsonObject{{"system_ns", 1500000}, {"kind", "fod_point_groups"}, {"datatype", "FOD_TARGETS"},
                              {"points", QJsonArray{QJsonObject{{"fod_id",1}}, QJsonObject{{"fod_id",299900}}}},
                              {"vehicle_id", "FOD-102"}, {"exchange", "autopilot.mission.direct"}});
    QVERIFY(latest->text().contains("平台下发 FOD"));
    QVERIFY(result->text().contains("FOD ID 1、299900"));
    QVERIFY(latest->text().contains("接收车 FOD-102"));
    panel.receive(receipt(2000000, "1002", "100", "启停命令未明确发给本车 FOD-102"));
    QVERIFY(latest->text().contains("制动"));
    QVERIFY(latest->text().contains("指令对象 100"));
    QVERIFY(result->text().contains("未明确发给本车"));
    panel.receive(receipt(3000000, "1001", "FOD-102", "收到继续指令"));
    QVERIFY(latest->text().contains("指令对象 FOD-102"));
    QVERIFY(latest->text().contains("继续"));
    QJsonObject next{{"system_ns", 4000000}, {"kind", "route_control"}, {"datatype", "ROUTE_GUIDANCE"},
                     {"document", QJsonObject{{"type", "next"}}}, {"mission_id", "TEST-2"}, {"vehicle_id", "FOD-102"}};
    panel.receive(next);
    QVERIFY(latest->text().contains("ROUTE_GUIDANCE"));
    QVERIFY(latest->text().contains("next"));
    QVERIFY(latest->text().contains("接收车 FOD-102"));
    QVERIFY(result->text().contains("TEST-2"));
  }

  void rendersRawErrorsAndBothFormsOfFodCode()
  {
    using autolabor_operator_gui::platformHeartbeatText;
    QJsonObject heartbeat{{"status",6},{"error_code",299900},{"fod_id",299900}};
    QVERIFY(platformHeartbeatText(heartbeat).contains("FOD ID 299900 · 回收成功"));
    QVERIFY(platformHeartbeatText(heartbeat).contains("原因 00"));
    heartbeat["error_code"] = 29990000;
    QVERIFY(platformHeartbeatText(heartbeat).contains("原因 00"));
    heartbeat["status"] = 7;
    heartbeat["error_code"] = 29990001;
    QVERIFY(platformHeartbeatText(heartbeat).contains("原因 01（复查仍有 FOD）"));
    QVERIFY(platformHeartbeatText(heartbeat).contains("回收失败"));
    heartbeat.remove("fod_id");
    heartbeat["error_code"] = 1003;
    QCOMPARE(platformHeartbeatText(heartbeat), QStringLiteral("设备 ERRORCODE 1003 · STATUS 7"));
  }

  void latestStaysPinnedAndHistoryKeepsSelection()
  {
    PlatformMessagePanel panel(2000000000);
    panel.show();
    auto* history = panel.findChild<QComboBox*>();
    auto* latest = panel.findChild<QLabel*>("latestPlatformMessage");
    auto* original = panel.findChild<QPlainTextEdit*>();
    const auto old = receipt(1000000000, "1002", "100", "旧会话");
    panel.receive(old);
    QCOMPARE(history->count(), 0);
    QVERIFY(!original->isVisible());
    const auto first = receipt(2000000000, "1007", "100", "第一条");
    const auto recent = receipt(2005000000, "1001", "FOD-102", "第三条");
    panel.receive(first);
    panel.receive(recent);
    panel.receive(receipt(2002000000, "1005", "100", "第二条"));
    panel.receive(recent);
    QCOMPARE(history->count(), 3);
    QVERIFY(latest->text().contains("CMD1001"));
    QVERIFY(latest->text().contains(".005"));
    QVERIFY(original->toPlainText().contains("第三条"));
    panel.findChild<QPushButton*>()->click();
    QVERIFY(original->isVisible());
    history->setCurrentIndex(2);
    panel.receive(receipt(2006000000, "1002", "100", "第四条"));
    QVERIFY(latest->text().contains("CMD1002"));
    QVERIFY(original->toPlainText().contains("第一条"));
    QCOMPARE(history->currentIndex(), 3);
    history->setCurrentIndex(0);
    QVERIFY(original->toPlainText().contains("第四条"));
    for (int i = 0; i < 55; ++i)
      panel.receive(receipt(3000000000.0 + i * 1000000.0, "1007", "100", QString::number(i)));
    QCOMPARE(history->count(), 50);
    QCOMPARE(history->currentIndex(), 0);
    QVERIFY(original->toPlainText().endsWith("54"));
  }
};

QTEST_MAIN(PlatformMessageTest)
#include "test_platform_message_panel.moc"
