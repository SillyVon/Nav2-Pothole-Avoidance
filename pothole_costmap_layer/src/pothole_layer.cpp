#include "pothole_costmap_layer/pothole_layer.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <cmath>

namespace pothole_costmap_layer
{

void PotholeLayer::onInitialize()
{
  auto node = node_;  // In Foxy, node_ is already a shared_ptr, not weak_ptr
  if (!node) {
    throw std::runtime_error("PotholeLayer: node handle is null");
  }

  // Declare parameters using rclcpp::ParameterValue
  node->declare_parameter("topic", rclcpp::ParameterValue("/pothole_tracker/objects"));
  node->declare_parameter("pothole_frame", rclcpp::ParameterValue("zed_left_camera_frame"));
  node->declare_parameter("alpha", rclcpp::ParameterValue(0.30));
  node->declare_parameter("ttl_min", rclcpp::ParameterValue(1.0));
  node->declare_parameter("ttl_max", rclcpp::ParameterValue(8.0));
  node->declare_parameter("tau", rclcpp::ParameterValue(1.5));
  node->declare_parameter("d0", rclcpp::ParameterValue(1.5));
  node->declare_parameter("d1", rclcpp::ParameterValue(5.0));
  node->declare_parameter("w_conf", rclcpp::ParameterValue(0.7));
  node->declare_parameter("w_dist", rclcpp::ParameterValue(0.3));
  node->declare_parameter("r_min", rclcpp::ParameterValue(0.10));
  node->declare_parameter("r_max", rclcpp::ParameterValue(0.40));
  node->declare_parameter("cost_min", rclcpp::ParameterValue(50));
  node->declare_parameter("cost_max", rclcpp::ParameterValue(180));
  node->declare_parameter("sigma_factor", rclcpp::ParameterValue(0.30));
  node->declare_parameter("use_distance_factor", rclcpp::ParameterValue(true));
  node->declare_parameter("clamp_cost_below_inscribed", rclcpp::ParameterValue(true));

  // Get parameters
  node->get_parameter("topic", enabled_topic_);
  node->get_parameter("pothole_frame", pothole_frame_);
  node->get_parameter("alpha", alpha_);
  node->get_parameter("ttl_min", ttl_min_);
  node->get_parameter("ttl_max", ttl_max_);
  node->get_parameter("tau", tau_);
  node->get_parameter("d0", d0_);
  node->get_parameter("d1", d1_);
  node->get_parameter("w_conf", w_conf_);
  node->get_parameter("w_dist", w_dist_);
  node->get_parameter("r_min", r_min_);
  node->get_parameter("r_max", r_max_);
  node->get_parameter("cost_min", cost_min_);
  node->get_parameter("cost_max", cost_max_);
  node->get_parameter("sigma_factor", sigma_factor_);
  node->get_parameter("use_distance_factor", use_distance_factor_);
  node->get_parameter("clamp_cost_below_inscribed", clamp_cost_below_inscribed_);

  last_max_radius_ = r_max_;

  // Subscribe
  sub_ = node->create_subscription<std_msgs::msg::Float32MultiArray>(
    enabled_topic_, 
    rclcpp::SystemDefaultsQoS(),
    std::bind(&PotholeLayer::objectsCallback, this, std::placeholders::_1));

  current_ = true;
  enabled_ = true;

  RCLCPP_INFO(node->get_logger(),
    "PotholeLayer initialized. topic=%s pothole_frame=%s",
    enabled_topic_.c_str(), pothole_frame_.c_str());
}

void PotholeLayer::objectsCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
{
  auto node = node_;
  if (!node) return;

  const auto now = node->now();

  const auto & data = msg->data;
  if (data.size() < 9) {
    return;
  }

  std::lock_guard<std::mutex> lk(tracks_mutex_);

  for (size_t i = 0; i + 8 < data.size(); i += 9) {
    int id = static_cast<int>(std::lround(data[i + 0]));
    double conf_raw = static_cast<double>(data[i + 2]);
    double x = static_cast<double>(data[i + 3]);
    double y = static_cast<double>(data[i + 4]);
    // Ignore Z - treat all potholes as ground-level 2D obstacles
    double z = 0.0;

    if (!std::isfinite(conf_raw) || !std::isfinite(x) || !std::isfinite(y)) {
      continue;
    }

    conf_raw = clamp(conf_raw, 0.0, 1.0);

    auto it = tracks_.find(id);
    if (it == tracks_.end()) {
      Track t;
      t.id = id;
      t.x = x; t.y = y; t.z = 0.0;  // Always ground level
      t.conf = conf_raw;
      t.last_seen = now;
      tracks_[id] = t;
    } else {
      it->second.x = x; it->second.y = y; it->second.z = 0.0;  // Always ground level
      it->second.conf = (1.0 - alpha_) * it->second.conf + alpha_ * conf_raw;
      it->second.last_seen = now;
    }
  }
}

bool PotholeLayer::transformPointToGlobal(
  double x, double y, double z,
  const std::string & from_frame,
  double & out_x, double & out_y, double & out_z)
{
  if (!tf_) return false;

  geometry_msgs::msg::PointStamped pin;
  pin.header.frame_id = from_frame;
  pin.header.stamp = rclcpp::Time(0);
  pin.point.x = x;
  pin.point.y = y;
  pin.point.z = z;

  geometry_msgs::msg::PointStamped pout;

  const std::string global_frame = layered_costmap_->getGlobalFrameID();

  try {
    pout = tf_->transform(pin, global_frame, tf2::durationFromSec(0.1));
  } catch (const tf2::TransformException &) {
    return false;
  }

  out_x = pout.point.x;
  out_y = pout.point.y;
  out_z = pout.point.z;
  return std::isfinite(out_x) && std::isfinite(out_y) && std::isfinite(out_z);
}

void PotholeLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) return;

  std::lock_guard<std::mutex> lk(tracks_mutex_);

  if (tracks_.empty()) return;

  for (const auto & kv : tracks_) {
    const Track & t = kv.second;

    double gx, gy, gz;
    if (!transformPointToGlobal(t.x, t.y, t.z, pothole_frame_, gx, gy, gz)) {
      continue;
    }

    (void)robot_x; (void)robot_y; (void)gz;

    *min_x = std::min(*min_x, gx - last_max_radius_);
    *min_y = std::min(*min_y, gy - last_max_radius_);
    *max_x = std::max(*max_x, gx + last_max_radius_);
    *max_y = std::max(*max_y, gy + last_max_radius_);
  }
}

void PotholeLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) return;

  auto node = node_;
  if (!node) return;

  const auto now = node->now();
  const double resolution = master_grid.getResolution();

  // Get robot pose in global frame
  double robot_x = 0.0, robot_y = 0.0;
  {
    const std::string global_frame = layered_costmap_->getGlobalFrameID();
    
    // In Foxy, there's no getBaseFrameID(), use "base_link" or get from parameter
    std::string base_frame = "base_link";
    node->get_parameter_or("robot_base_frame", base_frame, std::string("base_link"));

    geometry_msgs::msg::PointStamped p_base;
    p_base.header.frame_id = base_frame;
    p_base.header.stamp = rclcpp::Time(0);
    p_base.point.x = 0.0;
    p_base.point.y = 0.0;
    p_base.point.z = 0.0;

    geometry_msgs::msg::PointStamped p_global;
    try {
      p_global = tf_->transform(p_base, global_frame, tf2::durationFromSec(0.1));
      robot_x = p_global.point.x;
      robot_y = p_global.point.y;
    } catch (const tf2::TransformException &) {
      robot_x = 0.0;
      robot_y = 0.0;
    }
  }

  // Copy tracks
  std::unordered_map<int, Track> tracks_copy;
  {
    std::lock_guard<std::mutex> lk(tracks_mutex_);
    tracks_copy = tracks_;
  }

  // Prune old tracks
  {
    std::lock_guard<std::mutex> lk(tracks_mutex_);
    for (auto it = tracks_.begin(); it != tracks_.end(); ) {
      const double age = (now - it->second.last_seen).seconds();
      const double ttl = ttl_min_ + it->second.conf * (ttl_max_ - ttl_min_);
      if (age > (ttl + 3.0 * tau_)) {
        it = tracks_.erase(it);
      } else {
        ++it;
      }
    }
  }

  // Paint each pothole
  for (const auto & kv : tracks_copy) {
    const Track & tr = kv.second;

    double gx, gy, gz;
    if (!transformPointToGlobal(tr.x, tr.y, tr.z, pothole_frame_, gx, gy, gz)) {
      continue;
    }

    (void)gz;

    // Time decay
    const double age = (now - tr.last_seen).seconds();
    const double ttl = ttl_min_ + tr.conf * (ttl_max_ - ttl_min_);

    double f_time = 1.0;
    if (age > ttl) {
      f_time = std::exp(-(age - ttl) / std::max(1e-3, tau_));
    }
    double c_eff = clamp(tr.conf * f_time, 0.0, 1.0);

    // Distance factor
    // Distance factor (only affects cost, not size)
    double f_dist = 0.0;
    if (use_distance_factor_) {
      const double d = std::hypot(gx - robot_x, gy - robot_y);
      f_dist = clamp((d1_ - d) / std::max(1e-3, (d1_ - d0_)), 0.0, 1.0);
    }

    // Radius is driven by confidence only (physical size estimate)
    const double R = r_min_ + c_eff * (r_max_ - r_min_);
    const double sigma = std::max(1e-3, sigma_factor_ * R);

    // Cost is driven by both confidence and distance urgency
    double risk_cost = c_eff;
    if (use_distance_factor_) {
      risk_cost = clamp(w_conf_ * c_eff + w_dist_ * f_dist, 0.0, 1.0);
    }
    int C_peak = static_cast<int>(std::lround(
        cost_min_ + risk_cost * (cost_max_ - cost_min_)));
    C_peak = std::max(0, std::min(252, C_peak));


    if (clamp_cost_below_inscribed_) {
      C_peak = std::min(C_peak, 252);
    }

    // Convert to map cell
    unsigned int mx, my;
    if (!master_grid.worldToMap(gx, gy, mx, my)) {
      continue;
    }

    const int radius_cells = static_cast<int>(std::ceil(R / resolution));

    const int start_i = std::max(min_i, static_cast<int>(mx) - radius_cells);
    const int end_i   = std::min(max_i, static_cast<int>(mx) + radius_cells);
    const int start_j = std::max(min_j, static_cast<int>(my) - radius_cells);
    const int end_j   = std::min(max_j, static_cast<int>(my) + radius_cells);

    for (int i = start_i; i <= end_i; ++i) {
      for (int j = start_j; j <= end_j; ++j) {
        double wx, wy;
        master_grid.mapToWorld(i, j, wx, wy);
        const double d_cell = std::hypot(wx - gx, wy - gy); 

        if (d_cell > R) continue;

        const double val = static_cast<double>(C_peak) *
          std::exp(-(d_cell * d_cell) / (2.0 * sigma * sigma));

        int c = static_cast<int>(std::lround(val));
        c = std::max(0, std::min(252, c));

        const unsigned char old_cost = master_grid.getCost(i, j);
        const unsigned char new_cost = static_cast<unsigned char>(std::max<int>(old_cost, c));
        master_grid.setCost(i, j, new_cost);
      }
    }
  }
}

void PotholeLayer::reset()
{
  std::lock_guard<std::mutex> lk(tracks_mutex_);
  tracks_.clear();
}

}  // namespace pothole_costmap_layer

PLUGINLIB_EXPORT_CLASS(pothole_costmap_layer::PotholeLayer, nav2_costmap_2d::Layer)