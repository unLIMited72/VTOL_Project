#include <memory>
#include "joint_order.hpp"
#include <string>
#include <vector>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "actuator_msgs/msg/actuators.hpp"

class VtolMotorCmdBridge : public rclcpp::Node
{
public:
  VtolMotorCmdBridge()
  : Node("vtol_motor_cmd_bridge")
  {
    input_topic_ = this->declare_parameter<std::string>(
      "input_topic", "/simulink/motor_speed_raw");

    output_topic_ = this->declare_parameter<std::string>(
      "output_topic", "/tiltrotor/motor_speed_cmd");

    mode_ = this->declare_parameter<std::string>(
      "mode", "velocity");   // velocity / normalized / position

    num_channels_ = this->declare_parameter<int>(
      "num_channels", 4);

    pub_ = this->create_publisher<actuator_msgs::msg::Actuators>(
      output_topic_, 10);

    sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
      input_topic_, 10,
      std::bind(&VtolMotorCmdBridge::callbackRawCmd, this, std::placeholders::_1));

    if(this->declare_parameter<bool>("normalize_joint_states",false)){
      joint_pub_=create_publisher<sensor_msgs::msg::JointState>("/tiltrotor/joint_states",rclcpp::QoS(1).reliable());
      joint_sub_=create_subscription<sensor_msgs::msg::JointState>("/tiltrotor/joint_states_raw",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::JointState::ConstSharedPtr msg){
        try{joint_pub_->publish(normalized_joints(*msg));}
        catch(const std::exception &e){RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),5000,"Joint state rejected: %s",e.what());}
      });
    }
    RCLCPP_INFO(
      this->get_logger(),
      "Started bridge: %s -> %s | mode=%s | num_channels=%d",
      input_topic_.c_str(),
      output_topic_.c_str(),
      mode_.c_str(),
      num_channels_);
  }

private:
  void callbackRawCmd(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    std::vector<double> data = msg->data;

    if (static_cast<int>(data.size()) < num_channels_) {
      RCLCPP_WARN(
        this->get_logger(),
        "Input size (%zu) is smaller than num_channels (%d). Ignored.",
        data.size(), num_channels_);
      return;
    }

    if (static_cast<int>(data.size()) > num_channels_) {
      data.resize(num_channels_);
    }

    actuator_msgs::msg::Actuators out_msg;
    out_msg.header.stamp = this->now();
    out_msg.header.frame_id = "";

    if (mode_ == "velocity") {
      out_msg.velocity = data;
    } else if (mode_ == "normalized") {
      out_msg.normalized = data;
    } else if (mode_ == "position") {
      out_msg.position = data;
    } else {
      RCLCPP_ERROR(this->get_logger(), "Unknown mode: %s", mode_.c_str());
      return;
    }

    pub_->publish(out_msg);
  }

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  std::string input_topic_;
  std::string output_topic_;
  std::string mode_;
  int num_channels_;

  rclcpp::Publisher<actuator_msgs::msg::Actuators>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VtolMotorCmdBridge>());
  rclcpp::shutdown();
  return 0;
}