#include <cmath>
#include <algorithm>
#include <limits>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"

struct Waypoint {
  double x;     // relatif dari titik spawn (meter)
  double y;     // relatif dari titik spawn (meter)
  double yaw;   // target sudut akhir relatif terhadap heading awal (radian)
};

class GoToStairsNode : public rclcpp::Node {
public:
  GoToStairsNode() : Node("goto_stairs") {
    // Target waypoint relatif terhadap titik spawn & heading awal (0 deg)
    waypoints_ = {
      {2.20, 0.00, 0.00},       // WP 1: maju sejajar anak tangga, jaga heading awal (0 deg)
      {2.20, 0.00, -M_PI / 2.0} // WP 2: belok kanan 90 deg dari heading awal (-90 deg)
    };

    max_linear_speed_ = 0.45;
    max_angular_speed_ = 0.80;
    pos_tolerance_ = 0.08;
    yaw_tolerance_ = 0.03;  // ~1.7 derajat biar lebih presisi lurus ke tangga

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/br/cmd_vel", 10);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/br/odom", 10, std::bind(&GoToStairsNode::odomCallback, this, std::placeholders::_1));

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/br/imu", 10, std::bind(&GoToStairsNode::imuCallback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&GoToStairsNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(), "Node C++ goto_stairs aktif! Total WP: %zu", waypoints_.size());
  }

private:
  static double quaternionToYaw(const geometry_msgs::msg::Quaternion & q) {
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  static double normalizeAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;
    if (!has_odom_) {
      start_x_ = current_x_;
      start_y_ = current_y_;
      has_odom_ = true;
      RCLCPP_INFO(this->get_logger(), "Titik spawn terekam: x=%.2f, y=%.2f", start_x_, start_y_);
    }
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    current_yaw_ = quaternionToYaw(msg->orientation);
    if (!has_imu_) {
      start_yaw_ = current_yaw_;
      has_imu_ = true;
      RCLCPP_INFO(this->get_logger(), "Heading awal terekam: %.1f deg", start_yaw_ * 180.0 / M_PI);
    }
  }

  void controlLoop() {
    if (!has_odom_ || !has_imu_) {
      return;
    }

    double rel_x = current_x_ - start_x_;
    double rel_y = current_y_ - start_y_;
    // Heading sekarang relatif terhadap heading awal (start_yaw_)
    double rel_yaw = normalizeAngle(current_yaw_ - start_yaw_);

    if (wp_index_ >= waypoints_.size()) {
      if (!finished_) {
        RCLCPP_INFO(
          this->get_logger(),
          "=== STOP: Semua waypoint selesai! Posisi akhir: (x=%.2f, y=%.2f) | Heading akhir: %.1f deg (dari awal) ===",
          rel_x, rel_y, rel_yaw * 180.0 / M_PI);
        finished_ = true;
      }
      cmd_pub_->publish(geometry_msgs::msg::Twist());
      return;
    }

    const auto & wp = waypoints_[wp_index_];
    double dx = wp.x - rel_x;
    double dy = wp.y - rel_y;
    double dist = std::hypot(dx, dy);

    geometry_msgs::msg::Twist cmd;

    if (dist > pos_tolerance_) {
      // Fase jalan menuju posisi waypoint
      double target_heading = std::atan2(dy, dx);
      double heading_err = normalizeAngle(target_heading - rel_yaw);

      if (std::abs(heading_err) > 0.25) {
        cmd.linear.x = 0.0;
      } else {
        cmd.linear.x = std::clamp(0.8 * dist, 0.15, max_linear_speed_);
      }
      cmd.angular.z = std::clamp(1.8 * heading_err, -max_angular_speed_, max_angular_speed_);

      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "[WP %zu - JALAN] pos=(%.2f, %.2f) | sisa=%.2f m | heading=%.1f deg | err=%.1f deg",
        wp_index_ + 1, rel_x, rel_y, dist, rel_yaw * 180.0 / M_PI, heading_err * 180.0 / M_PI);
    } else {
      // Fase koreksi heading relatif terhadap heading awal
      double target_yaw = normalizeAngle(wp.yaw);
      double yaw_err = normalizeAngle(target_yaw - rel_yaw);

      if (std::abs(yaw_err) <= yaw_tolerance_) {
        RCLCPP_INFO(
          this->get_logger(),
          "=== WP %zu STOP & LURUS! pos=(%.2f, %.2f) | heading=%.1f deg | target=%.1f deg | err=%.1f deg ===",
          wp_index_ + 1, rel_x, rel_y,
          rel_yaw * 180.0 / M_PI, target_yaw * 180.0 / M_PI, yaw_err * 180.0 / M_PI);
        wp_index_++;
        cmd_pub_->publish(geometry_msgs::msg::Twist());
        return;
      }

      cmd.linear.x = 0.0;
      cmd.angular.z = std::clamp(1.8 * yaw_err, -max_angular_speed_, max_angular_speed_);

      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "[WP %zu - KOREKSI HEADING] heading=%.1f deg | target=%.1f deg | err=%.1f deg",
        wp_index_ + 1, rel_yaw * 180.0 / M_PI, target_yaw * 180.0 / M_PI, yaw_err * 180.0 / M_PI);
    }

    cmd_pub_->publish(cmd);
  }

  std::vector<Waypoint> waypoints_;
  size_t wp_index_{0};
  bool finished_{false};

  double max_linear_speed_;
  double max_angular_speed_;
  double pos_tolerance_;
  double yaw_tolerance_;

  bool has_odom_{false};
  bool has_imu_{false};
  double start_x_{0.0}, start_y_{0.0}, start_yaw_{0.0};
  double current_x_{0.0}, current_y_{0.0}, current_yaw_{0.0};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GoToStairsNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
