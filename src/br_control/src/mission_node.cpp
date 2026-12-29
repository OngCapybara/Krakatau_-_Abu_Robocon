#include <cmath>
#include <vector>
#include <memory>
#include <string>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

enum StepType { DRIVE, STAIRS, GRIPPER };

struct MissionStep {
  std::string name;
  StepType type;
  double x;
  double y;
  double yaw_deg;
  std::string action_cmd;
};

class MissionNode : public rclcpp::Node {
public:
  MissionNode() : Node("mission_node") {
    this->declare_parameter<std::vector<std::string>>("mission_steps", std::vector<std::string>{});
    auto raw_steps = this->get_parameter("mission_steps").as_string_array();

    for (const auto & line : raw_steps) {
      std::stringstream ss(line);
      std::string name, type_str, x_str, y_str, yaw_str, cmd;
      if (std::getline(ss, name, '|') &&
          std::getline(ss, type_str, '|') &&
          std::getline(ss, x_str, '|') &&
          std::getline(ss, y_str, '|') &&
          std::getline(ss, yaw_str, '|')) {
        std::getline(ss, cmd, '|');  // opsional

        MissionStep step;
        step.name = name;
        step.x = std::stod(x_str);
        step.y = std::stod(y_str);
        step.yaw_deg = std::stod(yaw_str);
        step.action_cmd = cmd;

        if (type_str == "DRIVE") step.type = DRIVE;
        else if (type_str == "STAIRS") step.type = STAIRS;
        else if (type_str == "GRIPPER") step.type = GRIPPER;
        else {
          RCLCPP_WARN(this->get_logger(), "Tipe tidak dikenal: %s (dilewati)", type_str.c_str());
          continue;
        }
        steps_.push_back(step);
      }
    }

    drive_pub_   = this->create_publisher<geometry_msgs::msg::Pose2D>("/br/drive/cmd_pose", 10);
    stairs_pub_  = this->create_publisher<std_msgs::msg::String>("/br/stairs/cmd", 10);
    gripper_pub_ = this->create_publisher<std_msgs::msg::String>("/br/gripper/cmd", 10);

    drive_done_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/br/drive/done", 10, std::bind(&MissionNode::doneCallback, this, std::placeholders::_1));
    stairs_done_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/br/stairs/done", 10, std::bind(&MissionNode::doneCallback, this, std::placeholders::_1));
    gripper_done_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/br/gripper/done", 10, std::bind(&MissionNode::doneCallback, this, std::placeholders::_1));

    start_timer_ = this->create_wall_timer(
      std::chrono::seconds(2), [this]() {
        start_timer_->cancel();
        sendCurrentStep();
      });

    RCLCPP_INFO(this->get_logger(), "Mission Node aktif! Total step dari launch: %zu", steps_.size());
  }

private:
  void sendCurrentStep() {
    if (step_idx_ >= steps_.size()) {
      RCLCPP_INFO(this->get_logger(), "=== SEMUA MISI SELESAI! ===");
      return;
    }

    const auto & s = steps_[step_idx_];
    RCLCPP_INFO(this->get_logger(), "[MISI %zu/%zu] Menjalankan: %s",
                step_idx_ + 1, steps_.size(), s.name.c_str());

    if (s.type == DRIVE) {
      geometry_msgs::msg::Pose2D msg;
      msg.x = s.x;
      msg.y = s.y;
      msg.theta = s.yaw_deg * M_PI / 180.0;
      drive_pub_->publish(msg);
    } else if (s.type == STAIRS) {
      std_msgs::msg::String msg;
      msg.data = s.action_cmd;
      stairs_pub_->publish(msg);
    } else if (s.type == GRIPPER) {
      std_msgs::msg::String msg;
      msg.data = s.action_cmd;
      gripper_pub_->publish(msg);
    }
  }

  void doneCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    if (!msg->data) return;
    RCLCPP_INFO(this->get_logger(), "[MISI %zu/%zu] SELESAI!", step_idx_ + 1, steps_.size());
    step_idx_++;
    sendCurrentStep();
  }

  std::vector<MissionStep> steps_;
  size_t step_idx_{0};

  rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr drive_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stairs_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gripper_pub_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr drive_done_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stairs_done_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gripper_done_sub_;

  rclcpp::TimerBase::SharedPtr start_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionNode>());
  rclcpp::shutdown();
  return 0;
}
