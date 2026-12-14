#include <autolabor_operator_gui/overview_map.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <QColor>
#include <QPolygonF>
#include <algorithm>
#include <cmath>

namespace autolabor_operator_gui
{
namespace
{
using Marker = visualization_msgs::Marker;
using Point = geometry_msgs::Point;
constexpr double kRange = 5.0;  // Map reference radius, independent of recovery thresholds.
constexpr double kBaseHeight = .25;  // robot_bringup/launch/zed2_camera.launch
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.;
constexpr double kMetresPerDegree = 6378137. * kDeg;

Point point(QPointF p, double height)
{
  Point result;
  result.x = p.x();
  result.y = p.y();
  result.z = height;
  return result;
}

QPointF rotate(QPointF v, double angle)
{
  return {v.x()*std::cos(angle) - v.y()*std::sin(angle),
          v.y()*std::cos(angle) + v.x()*std::sin(angle)};
}

bool coordinates(double lat, double lon)
{
  return std::abs(lat) <= 90. && std::abs(lon) <= 180.;
}

QPointF project(const OverviewInput& in, double lat, double lon)
{
  return rotate({kMetresPerDegree * (lon-in.longitude) * std::cos(in.latitude*kDeg),
                 kMetresPerDegree * (lat-in.latitude)}, in.mapYaw);
}

// The camera rays intersect a level road. Clip a 5 m disc in the vehicle
// plane against the four image edges. This also cuts out the near blind strip,
// including the greater radial distance to the two lower image corners.
struct Footprint
{
  QPointF lens;
  double yaw = 0., degrees = 0.;
  QPolygonF area;
};

Footprint footprint(const OverviewInput& in)
{
  if (!in.camera || !in.lens) return {};
  const auto& info = *in.camera;
  const auto& p = info.P;
  const auto& t = in.lens->translation;
  const auto& r = in.lens->rotation;
  tf2::Quaternion q(r.x, r.y, r.z, r.w);
  if (!(info.width > 1 && info.height > 1 && p[0] > 0 && p[5] > 0 &&
        p[2] > 0 && p[2] < info.width && p[6] > 0 && p[6] < info.height &&
        std::isfinite(p[0]+p[5]+t.x+t.y+t.z) && t.z+kBaseHeight > 0 &&
        std::abs(q.length2()-1.) < .01)) return {};
  const tf2::Matrix3x3 rotation(q);
  const auto axis = rotation.getColumn(2);
  Footprint result;
  result.lens = {t.x,t.y};
  result.yaw = std::atan2(axis.y(),axis.x());
  result.degrees = (std::atan2(p[2],p[0]) + std::atan2(info.width-p[2],p[0])) / kDeg;
  for (int i=0; i<180; ++i)
    result.area << result.lens + rotate({kRange,0.},result.yaw + i*2*kDeg);

  const tf2::Vector3 planes[] = {{p[0],0,p[2]}, {-p[0],0,info.width-p[2]},
                                 {0,p[5],p[6]}, {0,-p[5],info.height-1.-p[6]}};
  for (const auto& edge : planes) {
    const auto n = rotation*edge;
    const auto side = [&](QPointF a) {
      return n.x()*(a.x()-t.x) + n.y()*(a.y()-t.y) - n.z()*(kBaseHeight+t.z);
    };
    QPolygonF clipped;
    if (result.area.isEmpty()) break;
    QPointF a = result.area.last();
    for (QPointF b : result.area) {
      const double sa=side(a), sb=side(b);
      if ((sa >= 0) != (sb >= 0)) clipped << a + (b-a)*(sa/(sa-sb));
      if (sb >= 0) clipped << b;
      a=b;
    }
    result.area.swap(clipped);
  }
  return result;
}

Marker& add(OverviewScene& scene, const char* ns, int type, const QColor& color,
            double size, bool onVehicle=false, double alpha=1.)
{
  auto& items=scene.markers.markers;
  items.emplace_back();
  auto& m=items.back();
  m.header.frame_id=onVehicle ? "base_link" : "camera_init";
  m.frame_locked=onVehicle;
  m.ns=ns;
  m.id=static_cast<int>(items.size());
  m.type=type;
  m.pose.orientation.w=1.;
  m.scale.x=m.scale.y=m.scale.z=size;
  m.color.r=color.redF();
  m.color.g=color.greenF();
  m.color.b=color.blueF();
  m.color.a=alpha;
  m.lifetime=ros::Duration(1.);
  return m;
}

void addFan(OverviewScene& scene, const Footprint& f, bool live)
{
  const QColor color(live ? "#36dfc6" : "#93a6b6");
  auto& fill=add(scene,"camera_surface",Marker::TRIANGLE_LIST,color,1.,true,live ? .16 : .07);
  for (int i=2;i<f.area.size();++i)
    for (int index : {0,i-1,i}) fill.points.push_back(point(f.area[index],.008));
  auto& rim=add(scene,"camera_edge",Marker::LINE_STRIP,color,.043,true,.88);
  for (auto v : f.area) rim.points.push_back(point(v,.014));
  rim.points.push_back(rim.points.front());
  auto& sight=add(scene,"optical_axis",Marker::LINE_LIST,color,.023,true,.85);
  for (double d=0.;d<kRange;d+=.40) {
    for (double x : {d,std::min(d+.19,kRange)})
      sight.points.push_back(point(f.lens+rotate({x,0.},f.yaw),.022));
  }
  auto& bezel=add(scene,"lens_border",Marker::CYLINDER,"#0b1925",.24,true);
  bezel.pose.position=point(f.lens,.19);
  bezel.scale.z=.012;
  auto& lens=add(scene,"left_lens",Marker::CYLINDER,color,.16,true);
  lens.pose.position=point(f.lens,.22);
  lens.scale.z=.015;
}

QString chip(QString color, QString value)
{
  return QStringLiteral("<span style='color:%1'>%2</span>").arg(color,value.toHtmlEscaped());
}

void markTargets(OverviewScene& scene, const OverviewInput& in, const Footprint& f)
{
  const auto& targets=in.targets;
  if (targets.isEmpty() && in.library.isEmpty()) {
    scene.caption+=QStringLiteral("&nbsp; &nbsp; 等待 FOD 目标");
    return;
  }
  if (!in.haveOrigin || !coordinates(in.latitude,in.longitude) || !std::isfinite(in.mapYaw)) {
    scene.caption+=QStringLiteral("&nbsp; &nbsp; 等待 GPS 原点");
    return;
  }
  if (!in.library.isEmpty()) {
    auto& dots=add(scene,"saved",Marker::SPHERE_LIST,"#9aacbe",.13,false,.82);
    for (auto item : in.library) {
      const auto p=item.toObject();
      double lat=p["latitude"].toDouble(100.), lon=p["longitude"].toDouble(200.);
      if (coordinates(lat,lon)) dots.points.push_back(point(project(in,lat,lon),.15));
    }
    if (dots.points.empty()) scene.markers.markers.pop_back();
  }

  const auto queueCount=std::count_if(targets.begin(),targets.end(),
                                    [](const auto& t){return t.kind==OverviewTarget::Queued;});
  QVector<QPointF> labels;
  for (int i=0;i<targets.size();++i) {
    const auto& target=targets[i];
    const bool active=target.kind==OverviewTarget::Active;
    const bool queued=target.kind==OverviewTarget::Queued;
    const QColor color(active ? "#ffb43e" : queued ? "#c7a3ff" : "#72cdff");
    const auto xy=project(in,target.latitude,target.longitude);
    const double z=active ? .55 : queued ? .42 : .28;
    auto& base=add(scene,"pin_border",Marker::CYLINDER,"#101824",active ? .38 : .27);
    base.pose.position=point(xy,z);
    base.scale.z=.01;
    auto& dot=add(scene,"pin",Marker::CYLINDER,color,active ? .28 : .19);
    dot.pose.position=point(xy,z+.02);
    dot.scale.z=.01;
    if (active || (i==0 && !queued)) {
      auto& ring=add(scene,"focus",Marker::LINE_STRIP,color,.045);
      for (int k=0;k<=40;++k)
        ring.points.push_back(point(xy+rotate({.29,0.},k*kPi/20),z+.04));
    }
    // Keep numbered labels sparse when several assignments share a location.
    const bool crowded=std::any_of(labels.begin(),labels.end(),[xy](QPointF p) {
      return std::hypot((xy-p).x(),(xy-p).y()) < .74;
    });
    if (!crowded && labels.size()<24) {
      labels << xy;
      auto& text=add(scene,"pin_label",Marker::TEXT_VIEW_FACING,color,.48);
      text.pose.position=point(xy+QPointF(0.,active ? .65 : .48),z+.08);
      text.text=active ? "FOD" : queued ? std::to_string(target.order)
                                      : target.order ? "P"+std::to_string(target.order) : "P";
    }
    if (i!=0) continue;
    QString role=active ? QStringLiteral("当前") : queued ? QStringLiteral("队首") : QStringLiteral("预览");
    if (!target.id.isEmpty()) role+=" "+target.id.left(12);
    scene.caption+=QStringLiteral("&nbsp; &nbsp; ")+chip(color.name(),QStringLiteral("● ")+role);
    scene.detail+=QStringLiteral("\n%1  %2, %3").arg(role).arg(target.latitude,0,'f',8).arg(target.longitude,0,'f',8);
    if (!in.odom || in.odom->header.frame_id!="camera_init" || in.odom->child_frame_id!="base_link" ||
        f.area.size()<3) continue;
    const auto& pose=in.odom->pose.pose;
    const auto& q=pose.orientation;
    if (!(std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<.01 &&
          std::isfinite(pose.position.x+pose.position.y))) continue;
    const double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1.-2*(q.y*q.y+q.z*q.z));
    const auto body=rotate(xy-QPointF(pose.position.x,pose.position.y),-yaw);
    const auto uv=rotate(body-f.lens,-f.yaw);
    const double distance=std::hypot(uv.x(),uv.y());
    const double bearing=std::atan2(uv.y(),uv.x())/kDeg;
    const QString direction=std::abs(bearing)<.5 ? QStringLiteral("正前") :
        QStringLiteral("%1%2°").arg(bearing>0 ? "左" : "右").arg(std::abs(bearing),0,'f',0);
    const QString region=uv.x()<0 ? QStringLiteral("后方") : distance>kRange ? QStringLiteral("超出 5 m") :
        f.area.containsPoint(body,Qt::OddEvenFill) ? QStringLiteral("扇区内") : QStringLiteral("扇区外");
    scene.caption+=QStringLiteral("&nbsp; &nbsp; 距镜头 %1 m · %2 · %3").arg(distance,0,'f',1).arg(direction,region);
  }
  if (queueCount) scene.caption+=QStringLiteral("&nbsp; &nbsp; ")+chip("#c7a3ff",QStringLiteral("● 待收 %1").arg(queueCount));
}
}  // namespace

void OverviewScene::removeExpired(std::vector<std::string>& previous)
{
  // RViz identifies each marker by (namespace, id). When an item disappears
  // or changes role, erase its old marker in the same refresh.
  std::vector<std::string> current;
  for (const auto& m : markers.markers) current.push_back(m.ns);
  for (size_t i=0; i<previous.size(); ++i) {
    if (i<current.size() && previous[i]==current[i]) continue;
    Marker remove;
    remove.header.frame_id="camera_init";
    remove.action=Marker::DELETE;
    remove.id=static_cast<int>(i+1);
    remove.ns=previous[i];
    markers.markers.push_back(remove);
  }
  previous.swap(current);
}

OverviewScene makeOverview(const OverviewInput& in)
{
  OverviewScene scene;
  const Footprint view=footprint(in);
  if (view.area.size()>=3) {
    addFan(scene,view,in.imageLive);
    const auto label=QStringLiteral("%1  %2° · %3 m").arg(in.imageLive ? "相机视野" : "图像中断 · 标定")
        .arg(view.degrees,0,'f',1).arg(kRange,0,'f',0);
    scene.caption=chip(in.imageLive ? "#47e5d1" : "#afbecd",label);
  } else scene.caption=in.camera ? QStringLiteral("等待镜头 TF 或有效内参") : QStringLiteral("等待相机内参");
  scene.detail=QStringLiteral("扇形按平地估算，距离和左右角度以左镜头为准。落在扇区内不代表已识别。"
                              "\n金色为当前回收点，紫色数字为待收顺序，蓝色 P 为预览。");
  markTargets(scene,in,view);
  return scene;
}
}  // namespace autolabor_operator_gui
