#include <autolabor_operator_gui/platform_message_panel.h>
#include <autolabor_operator_gui/platform_task_view.h>
#include <autolabor_operator_gui/pickup_notice.h>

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
  void cancelTargetsOnlyTheAssignmentShownAtPress()
  {
    autolabor_operator_gui::CancelFodRow row;
    row.show();
    auto* button = row.button();
    auto* status = row.findChild<QLabel*>();
    QJsonObject sent;
    connect(button, &QPushButton::clicked, &row, [&]() { sent = row.takeSelection(); });
    QJsonObject group{{"source","platform_assignment"},{"report_id",8},{"points",QJsonArray{QJsonObject{{"fod_id",262017}}}}};
    QJsonObject task{{"active",true},{"cancel_fod_available",true},{"run_id","first"},{"group",group}};
    auto refresh = [&]() { row.refresh({{"group_task", task}}, true, false, 100); };
    QVERIFY(!button->isEnabled());
    refresh();
    QVERIFY(button->isEnabled());
    QVERIFY(status->text().contains("262017"));
    QTest::mousePress(button, Qt::LeftButton);
    group["report_id"] = 9;
    task["group"] = group;
    task["run_id"] = "next";
    refresh();
    QTest::mouseRelease(button, Qt::LeftButton);
    QVERIFY(sent.isEmpty());
    button->click();
    const QJsonObject expected{{"run_id","next"},{"report_id",9}};
    QCOMPARE(sent, expected);
    refresh();
    QVERIFY(!button->isEnabled());
    row.requestFailed();
    refresh();
    QVERIFY(button->isEnabled());
    row.refresh({{"group_task",task}}, false, false, 100);
    QVERIFY(!button->isEnabled());
    row.refresh({{"group_task",task}}, true, true, 100);
    QVERIFY(!button->isEnabled());
    row.refresh({{"group_task",task},{"simulation",true}}, true, false, 100);
    QVERIFY(!button->isEnabled());
    for (const QString key : {"return_home", "route_task"}) {
      row.refresh({{"group_task",task},{key,QJsonObject{{"active",true}}}}, true, false, 100);
      QVERIFY(!button->isEnabled());
    }
    for (const QString key : {"active", "run_id", "cancel_fod_available"}) {
      auto missing = task;
      missing.remove(key);
      row.refresh({{"group_task",missing}}, true, false, 100);
      QVERIFY(!button->isEnabled());
    }
    for (const QString source : {"platform_group", "qt_fod_target", "manual_return"}) {
      task["group"] = QJsonObject{{"source",source},{"report_id",9}};
      refresh();
      QVERIFY(!button->isEnabled());
    }
    group["report_id"] = 0;
    task["group"] = group;
    refresh();
    QVERIFY(!button->isEnabled());
  }

  void cancelKeepsNextAssignmentQueuedUntilCleanupFinishes()
  {
    autolabor_operator_gui::CancelFodRow row;
    autolabor_operator_gui::PlatformTaskView view("等待");
    view.show();
    auto* tree = view.findChild<QTreeWidget*>();
    QJsonObject run{{"active",true},{"cancel_fod_requested",true},{"started_ns",110},
                    {"group",QJsonObject{{"source","platform_assignment"},{"report_id",8}}}};
    QJsonObject point{{"report_id",8},{"fod_id",262017},{"state","running"}};
    QJsonObject next{{"report_id",9},{"fod_id",262018},{"state","queued"}};
    auto refresh = [&]() {
      QJsonObject delivery{{"first_id",8},{"points",QJsonArray{point,next}}};
      QJsonObject queue{{"assignments",QJsonArray{delivery}},{"listening",true},{"enabled",false},{"next_id",9},{"pending",1}};
      QJsonObject platform{{"group_task",run},{"detector_queue",queue}};
      row.refresh(platform, true, false, 100);
      view.showRecovery(platform, true);
    };
    refresh();
    QVERIFY(!row.button()->isEnabled());
    QCOMPARE(tree->topLevelItem(0)->child(0)->text(1), QString("取消中"));
    QCOMPARE(tree->topLevelItem(0)->child(1)->text(1), QString("排队中"));
    run["active"] = false;
    run["state"] = "CANCELED";
    run["reason"] = "已取消当前点";
    point["state"] = "CANCELED";
    refresh();
    QVERIFY(!row.button()->isEnabled());
    QVERIFY(row.findChild<QLabel*>()->text().contains("已取消当前点"));
    QCOMPARE(tree->topLevelItem(0)->child(0)->text(1), QString("已取消"));
    QCOMPARE(tree->topLevelItem(0)->child(1)->text(1), QString("待手动启动"));
  }

  void returnHomeRequiresFreshAvailableOriginAndExplicitClick()
  {
    autolabor_operator_gui::ReturnHomeRow row;
    auto* button = row.button();
    auto* status = row.findChild<QLabel*>();
    QSignalSpy clicks(button, &QPushButton::clicked);
    QVERIFY(!button->isEnabled());
    row.refresh({}, true, false, {});
    QVERIFY(!button->isEnabled());
    QJsonObject home{{"available",true},{"active",false},{"latitude",30.0}};
    row.refresh({{"return_home",home}}, true, false, {});
    QVERIFY(!button->isEnabled());
    home["longitude"] = 104.0;
    const QJsonObject platform{{"return_home",home}};
    row.refresh(platform, true, false, "111.2 米");
    QVERIFY(button->isEnabled());
    QVERIFY(status->text().contains("111.2 米"));
    QVERIFY(status->toolTip().contains("104.00000000"));
    QCOMPARE(clicks.count(), 0);
    button->click();
    QCOMPARE(clicks.count(), 1);
    row.refresh(platform, false, false, "111.2 米");
    QVERIFY(!button->isEnabled());
    QVERIFY(status->toolTip().isEmpty());
    QVERIFY(!status->text().contains("111.2 米"));
    row.refresh(platform, true, true, {});
    QVERIFY(!button->isEnabled());
    for (const QString key : {"group_task", "route_task"}) {
      row.refresh({{"return_home",home},{key,QJsonObject{{"active",true}}}}, true, false, {});
      QVERIFY(!button->isEnabled());
    }
    row.refresh({{"return_home",home},{"simulation",true}}, true, false, {});
    QVERIFY(!button->isEnabled());
    row.refresh({{"return_home",home},{"navigation",QJsonObject{{"remote_paused",true}}}}, true, false, {});
    QVERIFY(!button->isEnabled());
    home["available"] = false;
    home["reason"] = "等待定位";
    row.refresh({{"return_home",home}}, true, false, {});
    QVERIFY(!button->isEnabled());
    QVERIFY(status->text().contains("等待定位"));
    home["active"] = true;
    row.refresh({{"return_home",home}}, true, false, {});
    QVERIFY(!button->isEnabled());
    QVERIFY(status->text().contains("停止返航"));
    button->click();
    QCOMPARE(clicks.count(), 1);
  }

  void newAssignmentsStayQueuedUntilReturnHomeFinishes()
  {
    autolabor_operator_gui::PlatformTaskView view("等待");
    view.show();
    auto* tree = view.findChild<QTreeWidget*>();
    QJsonObject home{{"latitude",30.0},{"longitude",104.0},{"active",true}};
    QJsonObject run{{"group",QJsonObject{{"source","manual_return"}}},{"active",true},
                    {"state","RETURNING"},{"current_point",home},{"point_count",0}};
    QJsonObject point{{"report_id",8},{"fod_id",210005},{"state","queued"},{"latitude",30.001},{"longitude",104.0}};
    QJsonObject delivery{{"first_id",8},{"points",QJsonArray{point}}};
    QJsonObject queue{{"listening",true},{"enabled",false},{"next_id",8},{"pending",1},
                      {"assignments",QJsonArray{delivery}}};
    view.showRecovery({{"return_home",home},{"group_task",run},{"detector_queue",queue}}, true);
    view.setPosition(true, 30.001, 104.);
    QCOMPARE(tree->topLevelItemCount(), 2);
    QCOMPARE(tree->topLevelItem(0)->text(0), QString("手动返航"));
    QCOMPARE(tree->topLevelItem(0)->text(1), QString("返航中"));
    QCOMPARE(tree->topLevelItem(0)->childCount(), 1);
    QCOMPARE(tree->topLevelItem(0)->child(0)->text(3), QString("111.2 米"));
    QCOMPARE(tree->topLevelItem(1)->child(0)->text(1), QString("排队中"));
    home["active"] = false;
    run["active"] = false;
    run["state"] = "COMPLETED";
    view.showRecovery({{"return_home",home},{"group_task",run},{"detector_queue",queue}}, true);
    QCOMPARE(tree->topLevelItemCount(), 1);
    QVERIFY(tree->topLevelItem(0)->child(0)->text(0).contains("210005"));
    QCOMPARE(tree->topLevelItem(0)->child(0)->text(1), QString("待手动启动"));
  }

  void rawReviewOnlyForStoppedGroupsWithUncertainOrSideEvidence()
  {
    using autolabor_operator_gui::needsRawReview;
    QJsonObject mode{{"group_profile",true},{"state","FOD_COMPLETE_STOP"},{"pickup_review_required",true}};
    QVERIFY(!needsRawReview({}));
    QVERIFY(!needsRawReview(mode));
    mode["verification"] = QJsonObject{{"side_review",true}};
    QVERIFY(needsRawReview(mode));
    mode["verification"] = QJsonObject{{"uncertain_review",true}};
    QVERIFY(needsRawReview(mode));
    mode["state"] = "FOD_VERIFY";
    QVERIFY(!needsRawReview(mode));
    mode["state"] = "FOD_COMPLETE_STOP";
    mode["pickup_review_required"] = false;
    QVERIFY(!needsRawReview(mode));
    mode["pickup_review_required"] = true;
    mode["group_profile"] = false;
    QVERIFY(!needsRawReview(mode));
  }

  void rawReviewUpdatesAndNeverReusesAnOldBoxOrFrame()
  {
    using autolabor_operator_gui::reviewPreview;
    QImage raw(16,16,QImage::Format_RGB32), debug(16,16,QImage::Format_RGB32);
    raw.fill(Qt::red);
    debug.fill(Qt::blue);
    const auto live = reviewPreview(raw,.08,debug,.01,.10);
    QCOMPARE(live.image,raw);
    QVERIFY(live.source.contains("实时原图"));
    raw.fill(Qt::green);
    const auto next = reviewPreview(raw,.01,debug,.02,.20);
    QCOMPARE(next.image,raw);
    QVERIFY(next.image != live.image);
    const auto fallback = reviewPreview(raw,.51,debug,.1,1.);
    QCOMPARE(fallback.image,debug);
    QVERIFY(fallback.source.contains("回退"));
    QVERIFY(fallback.source.contains("/fod/debug/image"));
    const auto stale = reviewPreview(raw,.7,debug,.6,2.);
    QVERIFY(stale.image.isNull());
    QVERIFY(stale.source.contains("等待"));
    QVERIFY(reviewPreview(raw,.1,debug,.1,.05).image.isNull());
    QVERIFY(reviewPreview({},.01,{},.01,2.).image.isNull());
  }

  void pickupUsesOnlyFreshGroupSignalsAndShowsActualMeasurements()
  {
    using autolabor_operator_gui::pickupNotice;
    QJsonObject mode{{"state","FOD_ACTIVE"},{"group_profile",true},{"group_handoff_track_id",808},
                     {"person_detected",false},{"person_monitor_available",true},{"predicted_stop_m",0.37}};
    QJsonObject visual{{"state","APPROACH"},{"target_track_id",816},{"target_locked",true},
                       {"pickup_hint","已锁定框 816"},
                       {"pickup_width_m",.036},{"pickup_shift_m",.022}};
    const auto on = pickupNotice(mode,visual,{});
    QVERIFY(!on.attention);
    QVERIFY(on.text.contains("交接 #808"));
    QVERIFY(on.text.contains("锁定 #816"));
    QCOMPARE(on.text.count("816"),1);
    QVERIFY(on.text.contains("估宽 3.6 cm"));
    QVERIFY(on.text.contains("短时位移 2.2 cm"));
    QVERIFY(on.text.contains("预计滑行 0.37 m"));
    QVERIFY(!on.text.contains("无人"));
    QVERIFY(!pickupNotice(mode,{},{}).text.contains("816"));
    QVERIFY(pickupNotice({},visual,{}).text.isEmpty());
    mode["group_profile"] = false;
    QVERIFY(pickupNotice(mode,visual,{}).text.isEmpty());
  }

  void acquisitionExplainsWaitWithoutInventingDepthOrPersonnel()
  {
    using autolabor_operator_gui::pickupNotice;
    QJsonObject mode{{"state","FOD_ACTIVE"},{"group_profile",true},{"predicted_stop_m",QJsonValue::Null}};
    QJsonObject visual{{"state","ACQUIRE"},{"pickup_wait_sec",1.9},{"pickup_width_m",QJsonValue::Null}};
    QVERIFY(pickupNotice(mode,visual,{}).text.isEmpty());
    visual["pickup_wait_sec"]=2.1;
    mode["person_monitor_available"]=false;
    visual["pickup_hint"]="未获得有效深度";
    const auto wait = pickupNotice(mode,visual,{});
    QVERIFY(wait.attention && !wait.review);
    QVERIFY(wait.text.contains("寻框 2.1 秒"));
    QVERIFY(wait.text.contains("未获得有效深度"));
    QVERIFY(wait.text.contains("人员识别不可用"));
    QVERIFY(!wait.text.contains("滑行"));
    QVERIFY(!wait.text.contains("估宽"));
    visual["pickup_hint"]="寻框已等待 2.0 秒，未获得有效深度";
    QCOMPARE(pickupNotice(mode,visual,{}).text, wait.text);
    mode["person_monitor_available"]=true;
    mode["person_detected"]=QJsonValue::Null;
    QVERIFY(pickupNotice(mode,visual,{}).text.contains("状态未知"));
    mode["person_detected"]=true;
    QVERIFY(pickupNotice(mode,visual,{}).text.contains("检测到人员"));
  }

  void reviewPersistsOnlyWhileOwnedAndSuppressesOldMeasurements()
  {
    using autolabor_operator_gui::pickupNotice;
    QJsonObject mode{{"state","FOD_COMPLETE_STOP"},{"group_profile",true},{"pickup_review_required",true},
                     {"verification",QJsonObject{{"side_review",true},{"side_track_id",1868}}}};
    const QJsonObject visual{{"pickup_wait_sec",10},{"pickup_hint","过期视觉提示"},{"state","ACQUIRE"}};
    const auto review = pickupNotice(mode,visual,{});
    QVERIFY(review.review && review.attention);
    QVERIFY(review.text.contains("侧区疑似残留 #1868"));
    QVERIFY(review.text.contains("待现场确认"));
    QVERIFY(review.text.contains("勿自动重试"));
    QVERIFY(!review.text.contains("过期视觉提示"));
    QJsonObject task{{"owns_status",true},{"pickup_review_required",true},{"pickup_hint","复核区域有目标"},
                     {"current_point",QJsonObject{{"fod_id",299900}}}};
    QVERIFY(pickupNotice({}, {}, task).review);
    QVERIFY(pickupNotice({}, {}, task).text.contains("复核区域有目标"));
    QVERIFY(pickupNotice({}, {}, task).text.contains("FOD ID 299900"));
    task["owns_status"]=false;
    QVERIFY(!pickupNotice({},visual,task).review);
    QVERIFY(pickupNotice({},visual,task).text.isEmpty());
  }

  void pendingReviewIsBoundToTheRightReport()
  {
    autolabor_operator_gui::PlatformTaskView view("等待");
    auto* tree = view.findChild<QTreeWidget*>();
    QJsonObject run{{"owns_status",true},{"pickup_review_required",true},
                    {"group",QJsonObject{{"source","platform_assignment"},{"report_id",8}}}};
    QJsonObject delivery{{"first_id",7},{"points",QJsonArray{
        QJsonObject{{"report_id",7},{"state","FAILED"}},QJsonObject{{"report_id",8},{"state","FAILED"}},
        QJsonObject{{"report_id",9},{"state","queued"}}}}};
    QJsonObject queue{{"assignments",QJsonArray{delivery}},{"listening",true},{"next_id",9},{"pending",1}};
    view.showRecovery({{"group_task",run},{"detector_queue",queue}}, true);
    QCOMPARE(tree->topLevelItemCount(), 1);
    const auto* row = tree->topLevelItem(0);
    QCOMPARE(row->child(0)->text(1), QString("回收失败"));
    QCOMPARE(row->child(1)->text(1), QString("待现场确认"));
    QCOMPARE(row->child(2)->text(1), QString("待手动启动"));
    run["owns_status"]=false;
    view.showRecovery({{"group_task",run},{"detector_queue",queue}}, true);
    QCOMPARE(tree->topLevelItem(0)->child(1)->text(1), QString("回收失败"));
  }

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
