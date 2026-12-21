#include <costmap_2d/cost_values.h>
#include <costmap_2d/obstacle_layer.h>
#include <pluginlib/class_list_macros.h>

#include <cmath>

namespace autolabor_gps_keepout
{
class RangeLimitedObstacleLayer : public costmap_2d::ObstacleLayer
{
public:
  void onInitialize() override
  {
    ObstacleLayer::onInitialize();
    ros::NodeHandle scan("~/" + getName() + "/scan");
    scan.getParam("obstacle_range", observation_radius_);
  }

  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double* min_x, double* min_y, double* max_x, double* max_y) override
  {
    ObstacleLayer::updateBounds(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
    if (!enabled_ || !rolling_window_ || !std::isfinite(observation_radius_) || observation_radius_ <= 0.0)
      return;

    // Scans in base_link never reach past this radius. A dynamic mark can
    // move outside it as the vehicle rolls, leaving no ray that can clear it.
    // Restore only this layer's default there. The master then recomputes
    // inflation and still applies the separate map boundary/keepout layer.
    boost::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*getMutex());
    const double radius = observation_radius_ + getResolution() / std::sqrt(2.0);
    const double radius_sq = radius * radius;
    for (unsigned int y = 0; y < getSizeInCellsY(); ++y)
      for (unsigned int x = 0; x < getSizeInCellsX(); ++x)
      {
        if (getCost(x, y) != costmap_2d::LETHAL_OBSTACLE)
          continue;
        double wx, wy;
        mapToWorld(x, y, wx, wy);
        const double dx = wx - robot_x, dy = wy - robot_y;
        if (dx * dx + dy * dy <= radius_sq)
          continue;
        setCost(x, y, getDefaultValue());
        touch(wx, wy, min_x, min_y, max_x, max_y);
      }
  }

private:
  double observation_radius_ = 0.0;
};
}

PLUGINLIB_EXPORT_CLASS(autolabor_gps_keepout::RangeLimitedObstacleLayer, costmap_2d::Layer)
