#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

class RouteMapper : public rclcpp::Node {
public:
  RouteMapper() : Node("route_mapper") {
    auto wp = declare_parameter<std::vector<double>>(
        "waypoints", {6.0, 0.0, 6.0, 6.0, 0.0, 6.0, 0.0, 0.0});
    v_max_ = declare_parameter<double>("v_max", 0.3);
    w_max_ = declare_parameter<double>("w_max", 0.5);
    tol_   = declare_parameter<double>("tolerance", 0.10);
    k_lin_ = declare_parameter<double>("k_lin", 0.5);
    k_ang_ = declare_parameter<double>("k_ang", 1.5);

    for (size_t i = 0; i + 1 < wp.size(); i += 2) {
      route_.push_back({wp[i], wp[i + 1]});
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          x_ = msg->pose.pose.position.x;
          y_ = msg->pose.pose.position.y;
          const auto & q = msg->pose.pose.orientation;
          yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                            1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          if (!have_odom_) {
            RCLCPP_INFO(get_logger(), "Odometria recebida! Indo para waypoint 1 (%.1f, %.1f)",
                        route_[0].x, route_[0].y);
            have_odom_ = true;
          }
        });

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    timer_ = create_wall_timer(100ms, std::bind(&RouteMapper::step, this));
    RCLCPP_INFO(get_logger(), "RouteMapper pronto (%zu waypoints)", route_.size());
  }

private:
  struct Point { double x, y; };

  void step() {
    geometry_msgs::msg::Twist cmd;

    if (!have_odom_ || idx_ >= route_.size()) {
      if (have_odom_ && !done_) {
        RCLCPP_INFO(get_logger(), "Percurso concluído!");
        done_ = true;
      }
      cmd_pub_->publish(cmd);
      return;
    }

    double dx = route_[idx_].x - x_;
    double dy = route_[idx_].y - y_;
    double dist = std::hypot(dx, dy);
    double target_yaw = std::atan2(dy, dx);
    double err = std::atan2(std::sin(target_yaw - yaw_), std::cos(target_yaw - yaw_));

    if (dist < tol_) {
      RCLCPP_INFO(get_logger(), "Waypoint %zu/%zu alcançado (%.2f, %.2f)",
                  idx_ + 1, route_.size(), route_[idx_].x, route_[idx_].y);
      ++idx_;
    } else if (std::abs(err) > 0.2) {
      cmd.angular.z = std::clamp(k_ang_ * err, -w_max_, w_max_);
    } else {
      cmd.linear.x = std::min(k_lin_ * dist, v_max_);
      cmd.angular.z = std::clamp(k_ang_ * err, -w_max_, w_max_);
    }

    cmd_pub_->publish(cmd);
  }

  std::vector<Point> route_;
  size_t idx_ = 0;
  double x_ = 0, y_ = 0, yaw_ = 0;
  double v_max_ = 0, w_max_ = 0, tol_ = 0, k_lin_ = 0, k_ang_ = 0;
  bool have_odom_ = false, done_ = false;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RouteMapper>());
  rclcpp::shutdown();
  return 0;
}
