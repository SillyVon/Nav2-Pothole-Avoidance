#pragma once

#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav2_costmap_2d/costmap_layer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <unordered_map>
#include <mutex>
#include <string>

namespace pothole_costmap_layer
{

struct Track
{
  int id{0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double conf{0.0};
  rclcpp::Time last_seen;
};

class PotholeLayer : public nav2_costmap_2d::Layer
{
public:
  PotholeLayer() = default;
  ~PotholeLayer() override = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  void reset() override;

  // Note: isClearable() not in Foxy API

private:
  void objectsCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);

  bool transformPointToGlobal(
    double x, double y, double z,
    const std::string & from_frame,
    double & out_x, double & out_y, double & out_z);

  static inline double clamp(double v, double lo, double hi)
  {
    return std::max(lo, std::min(hi, v));
  }

  // Parameters
  std::string enabled_topic_;
  std::string pothole_frame_;

  double alpha_;
  double ttl_min_;
  double ttl_max_;
  double tau_;
  double d0_;
  double d1_;
  double w_conf_;
  double w_dist_;

  double r_min_;
  double r_max_;
  int cost_min_;
  int cost_max_;
  double sigma_factor_;

  bool use_distance_factor_;
  bool clamp_cost_below_inscribed_;

  // Internal state
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_;
  std::unordered_map<int, Track> tracks_;
  std::mutex tracks_mutex_;

  double last_max_radius_{1.0};
};

}  // namespace pothole_costmap_layer