#include <cmath>
#include <algorithm>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/bool.hpp"

class DriveNode : public rclcpp::Node {
public:
  DriveNode() : Node("drive_node") {
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/br/cmd_vel", 10);
    done_pub_ = this->create_publisher<std_msgs::msg::Bool>("/br/drive/done", 10);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/br/odom", 10, std::bind(&DriveNode::odomCallback, this, std::placeholders::_1));

    compass_sub_ = this->create_subscription<std_msgs::msg::Float64>(
      "/br/compass/relative_heading", 10, std::bind(&DriveNode::compassCallback, this, std::placeholders::_1));

    goal_sub_ = this->create_subscription<geometry_msgs::msg::Pose2D>(
      "/br/drive/cmd_pose", 10, std::bind(&DriveNode::goalCallback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&DriveNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(), "Drive Node (Mecanum / Holonomic) aktif! Menunggu target di /br/drive/cmd_pose...");
  }

private:
  static double normalizeAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;
    if (!has_odom_) {
      start_x_ = current_x_;
      start_y_ = current_y_;
      const auto & q = msg->pose.pose.orientation;
      double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
      double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
      start_yaw_odom_ = std::atan2(siny_cosp, cosy_cosp);
      has_odom_ = true;
      RCLCPP_INFO(this->get_logger(), "Odom awal terekam: x=%.2f, y=%.2f, yaw=%.1f deg",
                  start_x_, start_y_, start_yaw_odom_ * 180.0 / M_PI);
    }
  }

  void compassCallback(const std_msgs::msg::Float64::SharedPtr msg) {
    current_yaw_ = msg->data * M_PI / 180.0;  // konversi deg ke rad
    has_compass_ = true;
  }

  void goalCallback(const geometry_msgs::msg::Pose2D::SharedPtr msg) {
    goal_x_ = msg->x;
    goal_y_ = msg->y;
    goal_yaw_ = msg->theta;
    has_goal_ = true;
    RCLCPP_INFO(this->get_logger(), "Target baru diterima: x=%.2f, y=%.2f, yaw=%.1f deg",
                goal_x_, goal_y_, goal_yaw_ * 180.0 / M_PI);
  }

  void controlLoop() {
    if (!has_odom_ || !has_compass_ || !has_goal_) {
      return;
    }

    // 1. Konversi posisi dari frame odom dunia ke frame lokal awal robot
    double dx_world = current_x_ - start_x_;
    double dy_world = current_y_ - start_y_;
    double rel_x =  dx_world * std::cos(start_yaw_odom_) + dy_world * std::sin(start_yaw_odom_);
    double rel_y = -dx_world * std::sin(start_yaw_odom_) + dy_world * std::cos(start_yaw_odom_);

    // 2. Error posisi di frame awal & error sudut
    double dx = goal_x_ - rel_x;
    double dy = goal_y_ - rel_y;
    double dist = std::hypot(dx, dy);
    double yaw_err = normalizeAngle(goal_yaw_ - current_yaw_);

    geometry_msgs::msg::Twist cmd;

    // 3. Jika posisi dan heading sudah tercapai -> stop & kirim done
    if (dist <= pos_tolerance_ && std::abs(yaw_err) <= yaw_tolerance_) {
      cmd_pub_->publish(geometry_msgs::msg::Twist());
      has_goal_ = false;
      std_msgs::msg::Bool done_msg;
      done_msg.data = true;
      done_pub_->publish(done_msg);
      RCLCPP_INFO(this->get_logger(), "Target tercapai! (x=%.2f, y=%.2f, yaw=%.1f deg)",
                  rel_x, rel_y, current_yaw_ * 180.0 / M_PI);
      return;
    }

    // 4. Putar error (dx, dy) ke frame bodi robot saat ini untuk gerak Mecanum (vx, vy)
    double local_dx =  dx * std::cos(current_yaw_) + dy * std::sin(current_yaw_);
    double local_dy = -dx * std::sin(current_yaw_) + dy * std::cos(current_yaw_);

    double vx = kp_pos_ * local_dx;
    double vy = kp_pos_ * local_dy;

    // Batasi kecepatan total agar tidak melebihi max_linear_speed_
    double v_mag = std::hypot(vx, vy);
    if (v_mag > max_linear_speed_) {
      vx = (vx / v_mag) * max_linear_speed_;
      vy = (vy / v_mag) * max_linear_speed_;
    }

    // 5. Kirim perintah holonomic (maju/mundur, geser kiri/kanan, sekaligus jaga heading)
    cmd.linear.x = (dist > pos_tolerance_) ? vx : 0.0;
    cmd.linear.y = (dist > pos_tolerance_) ? vy : 0.0;
    cmd.angular.z = std::clamp(kp_yaw_ * yaw_err, -max_angular_speed_, max_angular_speed_);

    cmd_pub_->publish(cmd);
  }

  double max_linear_speed_{0.45};
  double max_angular_speed_{0.80};
  double kp_pos_{1.2};
  double kp_yaw_{1.8};
  double pos_tolerance_{0.05};
  double yaw_tolerance_{0.03};  // ~1.7 deg

  bool has_odom_{false};
  bool has_compass_{false};
  bool has_goal_{false};

  double start_x_{0.0}, start_y_{0.0}, start_yaw_odom_{0.0};
  double current_x_{0.0}, current_y_{0.0};
  double current_yaw_{0.0};
  double goal_x_{0.0}, goal_y_{0.0}, goal_yaw_{0.0};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr compass_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr goal_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriveNode>());
  rclcpp::shutdown();
  return 0;
}
