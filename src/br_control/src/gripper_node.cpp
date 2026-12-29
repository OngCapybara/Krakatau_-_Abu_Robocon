#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"

class GripperNode : public rclcpp::Node {
public:
  GripperNode() : Node("gripper_node") {
    cmd_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/br/gripper/cmd", 10, std::bind(&GripperNode::cmdCallback, this, std::placeholders::_1));

    done_pub_ = this->create_publisher<std_msgs::msg::Bool>("/br/gripper/done", 10);

    RCLCPP_INFO(this->get_logger(), "Gripper Node aktif! Menunggu perintah di /br/gripper/cmd...");
  }

private:
  void cmdCallback(const std_msgs::msg::String::SharedPtr msg) {
    const std::string & cmd = msg->data;
    RCLCPP_INFO(this->get_logger(), "Eksekusi gripper: %s", cmd.c_str());

    // TODO: Sambungkan ke joint controller Gazebo / servo fisik (open, close, up, down)

    std_msgs::msg::Bool done_msg;
    done_msg.data = true;
    done_pub_->publish(done_msg);
  }

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GripperNode>());
  rclcpp::shutdown();
  return 0;
}
