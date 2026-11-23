#ifndef MY_BOT_NAV2_PLUGINS__KEEPOUT_LAYER_HPP_
#define MY_BOT_NAV2_PLUGINS__KEEPOUT_LAYER_HPP_

#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp/rclcpp.hpp"

namespace my_bot_nav2_plugins
{

/**
 * 禁区层（v2，CostmapLayer 版）
 * - 继承 CostmapLayer：自带一张和 master 同尺寸的内部代价图
 * - 每周期只在内部图上画圆，再用 updateWithMax 合并进 master
 * - 因为它在 plugins 列表里排在 inflation_layer 之前，
 *   inflation 会把我们画的 254 当成真实障碍去膨胀，规划自然留出车体半径
 */
class KeepOutLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  KeepOutLayer() = default;

  void onInitialize() override;

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  void matchSize() override;

  void reset() override {}

  bool isClearable() override { return false; }

private:
  void drawZone();

  double center_x_{0.0};
  double center_y_{0.0};
  double radius_{1.0};
  unsigned char cost_{254};
};

}  // namespace my_bot_nav2_plugins

#endif  // MY_BOT_NAV2_PLUGINS__KEEPOUT_LAYER_HPP_
