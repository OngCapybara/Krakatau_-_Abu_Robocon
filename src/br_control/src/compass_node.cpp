#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float64.hpp"

class CompassNode : public rclcpp::Node {
public:
  CompassNode() : Node("compass_node") {
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/br/imu", 10, std::bind(&CompassNode::imuCallback, this, std::placeholders::_1));

    heading_pub_ = this->create_publisher<std_msgs::msg::Float64>("/br/compass/heading", 10);
    rel_heading_pub_ = this->create_publisher<std_msgs::msg::Float64>("/br/compass/relative_heading", 10);

    RCLCPP_INFO(this->get_logger(), "Compass Node (Heading Lock / Deadband) aktif!");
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

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    double raw_yaw = quaternionToYaw(msg->orientation);
    double wz = msg->angular_velocity.z;

    if (!has_ref_) {
      ref_yaw_rad_ = raw_yaw;
      locked_yaw_rad_ = raw_yaw;
      last_raw_yaw_ = raw_yaw;
      has_ref_ = true;
      RCLCPP_INFO(this->get_logger(), "Arah referensi kompas (0 deg) terkunci di yaw Gazebo: %.1f deg",
                  ref_yaw_rad_ * 180.0 / M_PI);
    }

    // Hitung perubahan yaw sejak frame sebelumnya
    double dyaw = normalizeAngle(raw_yaw - last_raw_yaw_);
    last_raw_yaw_ = raw_yaw;

    // DEADBAND: Hanya update sudut jika robot benar-benar berputar
    // (abaikan drift pelan saat robot diam)
    const double gyro_deadband_rad_s = 0.015;  // ~0.85 deg/s
    if (std::abs(wz) > gyro_deadband_rad_s) {
      locked_yaw_rad_ = normalizeAngle(locked_yaw_rad_ + dyaw);
    }

    // 1. Absolute Heading (0 - 360 derajat)
    double abs_deg = locked_yaw_rad_ * 180.0 / M_PI;
    if (abs_deg < 0.0) abs_deg += 360.0;

    // 2. Relative Heading dari titik start (-180 s/d +180 derajat)
    double rel_deg = normalizeAngle(locked_yaw_rad_ - ref_yaw_rad_) * 180.0 / M_PI;

    std_msgs::msg::Float64 abs_msg;
    abs_msg.data = abs_deg;
    heading_pub_->publish(abs_msg);

    std_msgs::msg::Float64 rel_msg;
    rel_msg.data = rel_deg;
    rel_heading_pub_->publish(rel_msg);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Compass | Abs: %.1f deg | Rel (dari start): %.1f deg | %s",
      abs_deg, rel_deg, (std::abs(wz) > gyro_deadband_rad_s ? "ROTATING" : "LOCKED"));
  }

  bool has_ref_{false};
  double ref_yaw_rad_{0.0};
  double locked_yaw_rad_{0.0};
  double last_raw_yaw_{0.0};

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr rel_heading_pub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CompassNode>());
  rclcpp::shutdown();
  return 0;
}
