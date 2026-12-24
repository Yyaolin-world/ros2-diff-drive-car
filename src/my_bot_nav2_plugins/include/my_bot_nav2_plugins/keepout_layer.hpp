#ifndef MY_BOT_NAV2_PLUGINS__KEEPOUT_LAYER_HPP_
#define MY_BOT_NAV2_PLUGINS__KEEPOUT_LAYER_HPP_

#include <string>
#include <vector>

#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"

namespace my_bot_nav2_plugins
{

/**
 * 禁区层（v5：global_costmap / local_costmap 双图通用版）
 * - 排在 inflation_layer 之前，使虚拟禁区同样获得平滑膨胀梯度
 * - 支持 reset() 与运行期动态改参（含旧区域残影清除与互斥锁保护）
 * - 支持 zone_frame -> costmap global_frame 实时 TF 变换（如 map -> odom）
 * - 支持 rolling_window 滚动窗口与“圆心在窗外、圆弧进窗”裁切绘制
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

  void reset() override;

  bool isClearable() override { return false; }

private:
  bool transformCenterToCostmapFrame(double & out_x, double & out_y) const;

  rcl_interfaces::msg::SetParametersResult dynamicParametersCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  std::string zone_frame_{"map"};
  double center_x_{0.0};
  double center_y_{0.0};
  double radius_{1.0};
  unsigned char cost_{254};

  // 当前周期已换算到本 costmap 坐标系下的圆心
  bool has_cached_center_{false};
  double cached_cx_{0.0};
  double cached_cy_{0.0};

  // 上一帧在本 costmap 坐标系下实际涂过的边界框（用于跨坐标系清残影）
  bool has_last_bounds_{false};
  double last_min_x_{0.0};
  double last_min_y_{0.0};
  double last_max_x_{0.0};
  double last_max_y_{0.0};

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;
};

}  // namespace my_bot_nav2_plugins

#endif  // MY_BOT_NAV2_PLUGINS__KEEPOUT_LAYER_HPP_
