#include "my_bot_nav2_plugins/keepout_layer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace my_bot_nav2_plugins
{

// simple throttle: log first 3 calls, then every 200th
#define LOGTH(logger, ...) do { \
    static int _n = 0; \
    if (_n < 3 || (_n % 200) == 0) { RCLCPP_INFO(logger, __VA_ARGS__); } \
    ++_n; \
  } while (0)

void KeepOutLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("KeepOutLayer: node pointer is null");
  }

  default_value_ = nav2_costmap_2d::FREE_SPACE;

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("center_x", rclcpp::ParameterValue(0.0));
  declareParameter("center_y", rclcpp::ParameterValue(0.0));
  declareParameter("radius", rclcpp::ParameterValue(1.0));
  declareParameter("keepout_cost", rclcpp::ParameterValue(254));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".center_x", center_x_);
  node->get_parameter(name_ + ".center_y", center_y_);
  node->get_parameter(name_ + ".radius", radius_);

  int c = 254;
  node->get_parameter(name_ + ".keepout_cost", c);
  c = std::max(1, std::min(c, 254));
  cost_ = static_cast<unsigned char>(c);

  RCLCPP_INFO(
    logger_, "KeepOutLayer(v3) init: center(%.2f, %.2f) r=%.2f cost=%d enabled=%d",
    center_x_, center_y_, radius_, static_cast<int>(cost_),
    static_cast<int>(enabled_));
}

void KeepOutLayer::matchSize()
{
  CostmapLayer::matchSize();
  std::fill(
    costmap_, costmap_ + (getSizeInCellsX() * getSizeInCellsY()),
    static_cast<unsigned char>(nav2_costmap_2d::FREE_SPACE));
  drawZone();
  RCLCPP_INFO(
    logger_, "matchSize: self %u x %u res %.3f origin(%.2f, %.2f)",
    getSizeInCellsX(), getSizeInCellsY(), getResolution(), getOriginX(), getOriginY());
}

void KeepOutLayer::drawZone()
{
  const unsigned int size_x = getSizeInCellsX();
  const unsigned int size_y = getSizeInCellsY();
  if (size_x == 0 || size_y == 0) {
    return;
  }

  unsigned int mx = 0;
  unsigned int my = 0;
  if (!worldToMap(center_x_, center_y_, mx, my)) {
    return;
  }

  const double res = getResolution();
  const unsigned int cell_radius =
    static_cast<unsigned int>(std::ceil(radius_ / res)) + 1u;

  const unsigned int i0 = (mx > cell_radius) ? (mx - cell_radius) : 0u;
  const unsigned int j0 = (my > cell_radius) ? (my - cell_radius) : 0u;
  const unsigned int i1 = std::min(mx + cell_radius, size_x - 1);
  const unsigned int j1 = std::min(my + cell_radius, size_y - 1);

  const double r2 = radius_ * radius_;
  for (unsigned int j = j0; j <= j1; ++j) {
    for (unsigned int i = i0; i <= i1; ++i) {
      double wx = 0.0;
      double wy = 0.0;
      mapToWorld(i, j, wx, wy);
      const double dx = wx - center_x_;
      const double dy = wy - center_y_;
      if (dx * dx + dy * dy <= r2) {
        setCost(i, j, cost_);
      }
    }
  }
}

void KeepOutLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  (void)robot_x;
  (void)robot_y;
  (void)robot_yaw;

  if (!enabled_) {
    return;
  }

  LOGTH(
    logger_, "updateBounds IN: (%.2f,%.2f)-(%.2f,%.2f) self %u x %u",
    *min_x, *min_y, *max_x, *max_y, getSizeInCellsX(), getSizeInCellsY());

  drawZone();

  touch(center_x_, center_y_, min_x, min_y, max_x, max_y);
  touch(center_x_ - radius_, center_y_ - radius_, min_x, min_y, max_x, max_y);
  touch(center_x_ + radius_, center_y_ + radius_, min_x, min_y, max_x, max_y);

  LOGTH(
    logger_, "updateBounds OUT: (%.2f,%.2f)-(%.2f,%.2f)",
    *min_x, *min_y, *max_x, *max_y);
}

void KeepOutLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }

  LOGTH(
    logger_, "updateCosts IN: window [%d,%d]-[%d,%d] master %u x %u self %u x %u",
    min_i, min_j, max_i, max_j,
    master_grid.getSizeInCellsX(), master_grid.getSizeInCellsY(),
    getSizeInCellsX(), getSizeInCellsY());

  updateWithMax(master_grid, min_i, min_j, max_i, max_j);

  LOGTH(logger_, "updateCosts OUT");
}

}  // namespace my_bot_nav2_plugins

PLUGINLIB_EXPORT_CLASS(my_bot_nav2_plugins::KeepOutLayer, nav2_costmap_2d::Layer)



