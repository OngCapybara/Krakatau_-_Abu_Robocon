#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"

class StairsNode : public rclcpp::Node {
public:
  StairsNode() : Node("stairs_node") {
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/br/imu", 10, std::bind(&StairsNode::imuCallback, this, std::placeholders::_1));

    cmd_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/br/stairs/cmd", 10, std::bind(&StairsNode::cmdCallback, this, std::placeholders::_1));

    done_pub_ = this->create_publisher<std_msgs::msg::Bool>("/br/stairs/done", 10);

    RCLCPP_INFO(this->get_logger(), "Stairs Node aktif! Menunggu perintah di /br/stairs/cmd...");
  }

private:
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const auto & q = msg->orientation;
    double sinp = 2.0 * (q.w * q.y - q.z * q.x);
    if (std::abs(sinp) >= 1.0)
      current_pitch_deg_ = std::copysign(90.0, sinp);
    else
      current_pitch_deg_ = std::asin(sinp) * 180.0 / M_PI;
  }

  void cmdCallback(const std_msgs::msg::String::SharedPtr msg) {
    const std::string & cmd = msg->data;
    RCLCPP_INFO(this->get_logger(), "Eksekusi stairs: %s (pitch saat ini: %.1f deg)",
                cmd.c_str(), current_pitch_deg_);

    // TODO: Kontrol joint kaki prismatic (ext_l0 - ext_r3) + kompensasi pitch

    std_msgs::msg::Bool done_msg;
    done_msg.data = true;
    done_pub_->publish(done_msg);
  }

  double current_pitch_deg_{0.0};

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StairsNode>());
  rclcpp::shutdown();
  return 0;
}
