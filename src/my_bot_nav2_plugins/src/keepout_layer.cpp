#include "my_bot_nav2_plugins/keepout_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace my_bot_nav2_plugins
{

void KeepOutLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("KeepOutLayer: node pointer is null");
  }

  default_value_ = nav2_costmap_2d::NO_INFORMATION;

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("zone_frame", rclcpp::ParameterValue(std::string("map")));
  declareParameter("center_x", rclcpp::ParameterValue(0.0));
  declareParameter("center_y", rclcpp::ParameterValue(0.0));
  declareParameter("radius", rclcpp::ParameterValue(1.0));
  declareParameter("keepout_cost", rclcpp::ParameterValue(254));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".zone_frame", zone_frame_);
  node->get_parameter(name_ + ".center_x", center_x_);
  node->get_parameter(name_ + ".center_y", center_y_);
  node->get_parameter(name_ + ".radius", radius_);
  if (radius_ <= 0.0) {
    radius_ = 1.0;
  }

  int c = 254;
  node->get_parameter(name_ + ".keepout_cost", c);
  c = std::max(1, std::min(c, 254));
  cost_ = static_cast<unsigned char>(c);

  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&KeepOutLayer::dynamicParametersCallback, this, std::placeholders::_1));

  const std::string costmap_frame =
    layered_costmap_ ? layered_costmap_->getGlobalFrameID() : "";
  RCLCPP_INFO(
    logger_,
    "KeepOutLayer(v5) init: zone_frame=%s costmap_frame=%s rolling=%d "
    "center(%.2f, %.2f) r=%.2f cost=%d enabled=%d",
    zone_frame_.c_str(), costmap_frame.c_str(),
    static_cast<int>(layered_costmap_ && layered_costmap_->isRolling()),
    center_x_, center_y_, radius_, static_cast<int>(cost_),
    static_cast<int>(enabled_));
  current_ = true;
}

void KeepOutLayer::matchSize()
{
  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());
  CostmapLayer::matchSize();
  RCLCPP_INFO(
    logger_, "matchSize: %u x %u res %.3f origin(%.2f, %.2f)",
    getSizeInCellsX(), getSizeInCellsY(), getResolution(), getOriginX(), getOriginY());
}

void KeepOutLayer::reset()
{
  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());
  if (has_last_bounds_) {
    addExtraBounds(last_min_x_, last_min_y_, last_max_x_, last_max_y_);
  }
  matchSize();
  current_ = true;
  RCLCPP_INFO(logger_, "KeepOutLayer reset complete");
}

bool KeepOutLayer::transformCenterToCostmapFrame(double & out_x, double & out_y) const
{
  if (!layered_costmap_) {
    return false;
  }

  const std::string target_frame = layered_costmap_->getGlobalFrameID();
  if (zone_frame_.empty() || zone_frame_ == target_frame) {
    out_x = center_x_;
    out_y = center_y_;
    return true;
  }

  if (tf_ == nullptr) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000,
      "KeepOutLayer: tf buffer is null, cannot transform %s -> %s",
      zone_frame_.c_str(), target_frame.c_str());
    return false;
  }

  geometry_msgs::msg::PointStamped pt_in;
  pt_in.header.frame_id = zone_frame_;
  pt_in.header.stamp = rclcpp::Time(0);  // 取最新可用 TF，避免仿真时间微小滞后报错
  pt_in.point.x = center_x_;
  pt_in.point.y = center_y_;
  pt_in.point.z = 0.0;

  try {
    geometry_msgs::msg::PointStamped pt_out;
    tf_->transform(pt_in, pt_out, target_frame);
    out_x = pt_out.point.x;
    out_y = pt_out.point.y;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000,
      "KeepOutLayer: TF %s -> %s unavailable (%s)",
      zone_frame_.c_str(), target_frame.c_str(), ex.what());
    return false;
  }
}

rcl_interfaces::msg::SetParametersResult KeepOutLayer::dynamicParametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  bool new_enabled = enabled_;
  std::string new_zone_frame = zone_frame_;
  double new_center_x = center_x_;
  double new_center_y = center_y_;
  double new_radius = radius_;
  unsigned char new_cost = cost_;
  bool changed = false;

  for (const auto & param : parameters) {
    const auto & pname = param.get_name();
    const auto ptype = param.get_type();

    if (pname == name_ + ".enabled" && ptype == rclcpp::ParameterType::PARAMETER_BOOL) {
      new_enabled = param.as_bool();
      changed = true;
    } else if (pname == name_ + ".zone_frame" && ptype == rclcpp::ParameterType::PARAMETER_STRING) {
      const std::string f = param.as_string();
      if (f.empty()) {
        result.successful = false;
        result.reason = "keepout_layer.zone_frame must not be empty";
        return result;
      }
      new_zone_frame = f;
      changed = true;
    } else if (pname == name_ + ".center_x" && ptype == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      new_center_x = param.as_double();
      changed = true;
    } else if (pname == name_ + ".center_y" && ptype == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      new_center_y = param.as_double();
      changed = true;
    } else if (pname == name_ + ".radius" && ptype == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      const double r = param.as_double();
      if (r <= 0.0) {
        result.successful = false;
        result.reason = "keepout_layer.radius must be > 0";
        return result;
      }
      new_radius = r;
      changed = true;
    } else if (pname == name_ + ".keepout_cost" && ptype == rclcpp::ParameterType::PARAMETER_INTEGER) {
      const int64_t c = param.as_int();
      if (c < 1 || c > 254) {
        result.successful = false;
        result.reason = "keepout_layer.keepout_cost must be in [1, 254]";
        return result;
      }
      new_cost = static_cast<unsigned char>(c);
      changed = true;
    }
  }

  if (changed) {
    if (has_last_bounds_) {
      addExtraBounds(last_min_x_, last_min_y_, last_max_x_, last_max_y_);
    }

    enabled_ = new_enabled;
    zone_frame_ = new_zone_frame;
    center_x_ = new_center_x;
    center_y_ = new_center_y;
    radius_ = new_radius;
    cost_ = new_cost;
    current_ = true;

    RCLCPP_INFO(
      logger_,
      "KeepOutLayer dynamic update: zone_frame=%s center(%.2f, %.2f) r=%.2f cost=%d enabled=%d",
      zone_frame_.c_str(), center_x_, center_y_, radius_,
      static_cast<int>(cost_), static_cast<int>(enabled_));
  }

  return result;
}

void KeepOutLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  (void)robot_x;
  (void)robot_y;
  (void)robot_yaw;

  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());

  // 1) 无论是否启用，先把额外脏区和上一帧画过的旧区域报给管家，确保零残影
  useExtraBounds(min_x, min_y, max_x, max_y);
  if (has_last_bounds_) {
    touch(last_min_x_, last_min_y_, min_x, min_y, max_x, max_y);
    touch(last_max_x_, last_max_y_, min_x, min_y, max_x, max_y);
  }

  has_cached_center_ = false;
  if (!enabled_) {
    has_last_bounds_ = false;
    return;
  }

  // 2) 把禁区圆心从 zone_frame 换算到本 costmap 坐标系（map 或 odom）
  double cx = 0.0;
  double cy = 0.0;
  if (!transformCenterToCostmapFrame(cx, cy)) {
    has_last_bounds_ = false;
    return;
  }

  cached_cx_ = cx;
  cached_cy_ = cy;
  has_cached_center_ = true;

  // 3) 只把“禁区圆外接框”与“当前 costmap 窗口”的交集报给管家
  auto * master = layered_costmap_->getCostmap();
  const double res = master->getResolution();
  const double win_min_x = master->getOriginX();
  const double win_min_y = master->getOriginY();
  const double win_max_x = win_min_x + master->getSizeInCellsX() * res;
  const double win_max_y = win_min_y + master->getSizeInCellsY() * res;

  const double pad = res;
  const double inter_min_x = std::max(win_min_x, cx - radius_ - pad);
  const double inter_min_y = std::max(win_min_y, cy - radius_ - pad);
  const double inter_max_x = std::min(win_max_x, cx + radius_ + pad);
  const double inter_max_y = std::min(win_max_y, cy + radius_ + pad);

  if (inter_min_x < inter_max_x && inter_min_y < inter_max_y) {
    touch(inter_min_x, inter_min_y, min_x, min_y, max_x, max_y);
    touch(inter_max_x, inter_max_y, min_x, min_y, max_x, max_y);
    last_min_x_ = inter_min_x;
    last_min_y_ = inter_min_y;
    last_max_x_ = inter_max_x;
    last_max_y_ = inter_max_y;
    has_last_bounds_ = true;
  } else {
    has_last_bounds_ = false;
  }
}

void KeepOutLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<Costmap2D::mutex_t> lock(*getMutex());

  current_ = true;
  if (!enabled_ || !has_cached_center_) {
    return;
  }

  // 直接按 master_grid 当前实时原点算圆的外接框（允许圆心在窗外得负下标）
  int box_i0 = 0;
  int box_j0 = 0;
  int box_i1 = 0;
  int box_j1 = 0;
  master_grid.worldToMapNoBounds(cached_cx_ - radius_, cached_cy_ - radius_, box_i0, box_j0);
  master_grid.worldToMapNoBounds(cached_cx_ + radius_, cached_cy_ + radius_, box_i1, box_j1);

  const int size_x = static_cast<int>(master_grid.getSizeInCellsX());
  const int size_y = static_cast<int>(master_grid.getSizeInCellsY());
  const int i_start = std::max({0, min_i, box_i0 - 1});
  const int j_start = std::max({0, min_j, box_j0 - 1});
  const int i_end = std::min({size_x, max_i, box_i1 + 2});
  const int j_end = std::min({size_y, max_j, box_j1 + 2});

  if (i_start >= i_end || j_start >= j_end) {
    return;
  }

  const double r2 = radius_ * radius_;
  for (int j = j_start; j < j_end; ++j) {
    for (int i = i_start; i < i_end; ++i) {
      double wx = 0.0;
      double wy = 0.0;
      master_grid.mapToWorld(
        static_cast<unsigned int>(i), static_cast<unsigned int>(j), wx, wy);
      const double dx = wx - cached_cx_;
      const double dy = wy - cached_cy_;
      if (dx * dx + dy * dy <= r2) {
        const unsigned char old_cost =
          master_grid.getCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j));
        if (old_cost == nav2_costmap_2d::NO_INFORMATION || old_cost < cost_) {
          master_grid.setCost(
            static_cast<unsigned int>(i), static_cast<unsigned int>(j), cost_);
        }
      }
    }
  }
}

}  // namespace my_bot_nav2_plugins

PLUGINLIB_EXPORT_CLASS(my_bot_nav2_plugins::KeepOutLayer, nav2_costmap_2d::Layer)
