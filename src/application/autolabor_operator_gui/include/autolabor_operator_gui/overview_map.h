#pragma once

#include <autolabor_operator_gui/overview_targets.h>
#include <geometry_msgs/Transform.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/CameraInfo.h>
#include <visualization_msgs/MarkerArray.h>
#include <QJsonArray>
#include <QPointF>
#include <string>
#include <vector>

namespace autolabor_operator_gui
{
// One GUI refresh. The lens transform maps the rectified optical frame to base_link.
struct OverviewInput
{
  const sensor_msgs::CameraInfo* camera = nullptr;
  const geometry_msgs::Transform* lens = nullptr;
  const nav_msgs::Odometry* odom = nullptr;
  bool imageLive = false;
  bool haveOrigin = false;
  double latitude = 0., longitude = 0., mapYaw = 0.;
  QVector<OverviewTarget> targets;
  QJsonArray library;
};

struct OverviewScene
{
  visualization_msgs::MarkerArray markers;
  QString caption;
  QString detail;
  void removeExpired(std::vector<std::string>& previousNamespaces);
};

OverviewScene makeOverview(const OverviewInput& input);
}
