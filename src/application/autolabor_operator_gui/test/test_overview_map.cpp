#include <autolabor_operator_gui/overview_map.h>
#include <QtTest>
#include <cmath>

using namespace autolabor_operator_gui;
using Marker = visualization_msgs::Marker;
class OverviewMapTest: public QObject
{
  Q_OBJECT
  OverviewInput in;
  sensor_msgs::CameraInfo info;
  geometry_msgs::Transform tf;
  nav_msgs::Odometry odom;
  static Marker find(const OverviewScene& scene, const std::string& ns)
  {
    for (auto& m : scene.markers.markers) if (m.ns==ns) return m;
    return {};
  }
  void setGoal(double x, double y)
  {
    const double unit=180./M_PI/6378137.;
    in.targets={{OverviewTarget::Active,in.latitude+y*unit,
                 in.longitude+x*unit/std::cos(in.latitude*M_PI/180.),0,"137"}};
  }
private Q_SLOTS:
  void init()
  {
    in={};
    info.width=1280; info.height=720;
    info.P[0]=info.P[5]=523.78271484;
    info.P[2]=634.91711426; info.P[6]=366.09924316;
    tf.translation.x=.96; tf.translation.y=0.; tf.translation.z=.07;
    tf.rotation.x=-.5; tf.rotation.y=.5; tf.rotation.z=-.5; tf.rotation.w=.5;
    odom.header.frame_id="camera_init"; odom.child_frame_id="base_link";
    odom.pose.pose.orientation.z=0.; odom.pose.pose.orientation.w=1.;
    in.haveOrigin=in.imageLive=true;
    in.latitude=30.; in.longitude=104.;
    in.camera=&info; in.lens=&tf; in.odom=&odom;
  }
  void measuredLensAndRoad()
  {
    const auto s=makeOverview(in);
    QVERIFY(s.caption.contains("101.4°"));
    const auto lens=find(s,"left_lens");
    QCOMPARE(lens.pose.position.x,.96);
    QCOMPARE(lens.pose.position.y,0.);
    const auto rim=find(s,"camera_edge");
    QVERIFY(rim.points.size()>45);
    double near=10., far=0., left=0., right=0.;
    for (const auto& p : rim.points) {
      near=std::min(near,p.x); far=std::max(far,p.x);
      left=std::max(left,p.y); right=std::min(right,p.y);
      QVERIFY(std::hypot(p.x-.96,p.y) <= 5.00001);
    }
    QVERIFY(std::abs(near-1.43495)<.001);
    QVERIFY(std::abs(left-3.857)<.002);
    QVERIFY(std::abs(right+3.882)<.002);
    QVERIFY(std::abs(far-5.96)<.001);
    for (const auto& m : s.markers.markers) {
      QVERIFY(m.frame_locked);
      QVERIFY(m.header.frame_id=="base_link");
      QVERIFY(m.lifetime.toSec()>0.);
    }
  }
  void newExtrinsicsAndIntrinsicsMoveTheSector()
  {
    // Left optical camera is turned 90 degrees left in this fixture.
    tf.rotation.x=-std::sqrt(.5); tf.rotation.y=0.; tf.rotation.z=0.; tf.rotation.w=std::sqrt(.5);
    tf.translation.y=.3;
    info.P[0]=640.; info.P[2]=640.;
    auto s=makeOverview(in);
    const auto edge=find(s,"camera_edge");
    QVERIFY(s.caption.contains("90.0°"));
    QVERIFY(!edge.points.empty());
    for (const auto& p : edge.points) {
      QVERIFY(p.y>.77);
      QVERIFY(std::abs(p.x-.96)<=p.y-.3+1e-6);
    }
  }
  void stationaryGpsAndRotatingChassis()
  {
    setGoal(4.1,1.15);
    auto s=makeOverview(in);
    auto goal=find(s,"pin");
    QVERIFY(!goal.frame_locked && goal.header.frame_id=="camera_init");
    QVERIFY(std::abs(goal.pose.position.x-4.1)<1e-7);
    QVERIFY(std::abs(goal.pose.position.y-1.15)<1e-7);
    QVERIFY(s.caption.contains("3.3 m") && s.caption.contains("左20°") && s.caption.contains("扇区内"));
    odom.pose.pose.orientation.z=1.; odom.pose.pose.orientation.w=0.;
    s=makeOverview(in);
    QVERIFY(s.caption.contains("后方"));
    QCOMPARE(find(s,"pin").pose.position.x,goal.pose.position.x);
    in.mapYaw=M_PI/2.;
    const auto rotated=find(makeOverview(in),"pin");
    QVERIFY(std::abs(rotated.pose.position.x+1.15)<1e-7);
    QVERIFY(std::abs(rotated.pose.position.y-4.1)<1e-7);
  }
  void visibilityAndStaleInputs()
  {
    setGoal(1.2,0.);
    QVERIFY(makeOverview(in).caption.contains("扇区外"));
    setGoal(6.1,0.);
    QVERIFY(makeOverview(in).caption.contains("超出 5 m"));
    setGoal(4.,-1.);
    QVERIFY(makeOverview(in).caption.contains("右18°"));
    in.odom=nullptr;
    QVERIFY(!makeOverview(in).caption.contains("扇区内"));
    in.imageLive=false;
    QVERIFY(makeOverview(in).caption.contains("图像中断"));
    in.haveOrigin=false;
    QVERIFY(find(makeOverview(in),"pin").ns.empty());
    in.haveOrigin=true;
    in.lens=nullptr;
    QVERIFY(find(makeOverview(in),"camera_edge").ns.empty());
    QVERIFY(!find(makeOverview(in),"pin").ns.empty());
    in.lens=&tf;
    info.P[0]=NAN;
    QVERIFY(find(makeOverview(in),"left_lens").ns.empty());
    QVERIFY(makeOverview({}).markers.markers.empty());
  }
  void deleteStaleMarkersImmediately()
  {
    setGoal(3.,1.);
    std::vector<std::string> previous;
    auto first=makeOverview(in);
    first.removeExpired(previous);
    const auto pin=find(first,"pin");
    const auto total=previous.size();
    in.targets.clear();
    auto next=makeOverview(in);
    next.removeExpired(previous);
    QVERIFY(previous.size()<total);
    QCOMPARE(find(next,"pin").id,pin.id);
    QVERIFY(find(next,"pin").action==Marker::DELETE);
    auto stable=makeOverview(in);
    stable.removeExpired(previous);
    QCOMPARE(stable.markers.markers.size(),previous.size());
    auto empty=makeOverview({});
    empty.removeExpired(previous);
    QVERIFY(find(empty,"camera_surface").action==Marker::DELETE);
    QVERIFY(previous.empty());
  }
  void labelsAndOptionalLibrary()
  {
    setGoal(3.,0.);
    in.targets.append({OverviewTarget::Queued,in.latitude,in.longitude,1,"5"});
    in.targets.append({OverviewTarget::Queued,in.latitude,in.longitude,2,"6"});
    in.targets.append({OverviewTarget::Selected,30.001,104.,0,"trial"});
    const auto s=makeOverview(in);
    QVERIFY(s.caption.contains("待收 2"));
    QVERIFY(find(s,"saved").ns.empty());
    int count=0;
    for (const auto& m : s.markers.markers) if (m.ns=="pin_label") ++count;
    QCOMPARE(count,3);
    in.library.append(QJsonObject{{"latitude",30.},{"longitude",104.}});
    in.library.append(QJsonObject{{"name","invalid"}});
    QCOMPARE(int(find(makeOverview(in),"saved").points.size()),1);
  }
};
QTEST_APPLESS_MAIN(OverviewMapTest)
#include "test_overview_map.moc"
