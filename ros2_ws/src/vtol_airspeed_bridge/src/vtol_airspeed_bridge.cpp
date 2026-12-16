#include <memory>
#include <mutex>
#include <string>
#include <stdexcept>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <gz/transport/Node.hh>
#include <gz/msgs/air_speed.pb.h>

class VtolAirspeedBridge : public rclcpp::Node
{
public:
  VtolAirspeedBridge()
  : Node("vtol_airspeed_bridge")
  {
    // Parameters
    this->declare_parameter<std::string>(
      "gz_topic",
      "/world/tiltrotor_test/model/tiltrotor/link/airspeed_link/sensor/air_speed/air_speed");

    this->declare_parameter<std::string>(
      "ros_diff_pressure_topic",
      "/tiltrotor/air_speed/diff_pressure");

    this->declare_parameter<std::string>(
      "ros_temperature_topic",
      "/tiltrotor/air_speed/temperature");

    this->declare_parameter<double>("publish_rate_hz", 50.0);

    gz_topic_ = this->get_parameter("gz_topic").as_string();
    ros_diff_pressure_topic_ = this->get_parameter("ros_diff_pressure_topic").as_string();
    ros_temperature_topic_ = this->get_parameter("ros_temperature_topic").as_string();

    double publish_rate_hz = this->get_parameter("publish_rate_hz").as_double();
    if (publish_rate_hz <= 0.0) {
      publish_rate_hz = 50.0;
    }

    diff_pressure_pub_ =
      this->create_publisher<std_msgs::msg::Float64>(ros_diff_pressure_topic_, 10);

    temperature_pub_ =
      this->create_publisher<std_msgs::msg::Float64>(ros_temperature_topic_, 10);

    // Subscribe to Gazebo Transport topic
    const bool ok = gz_node_.Subscribe(
      gz_topic_,
      &VtolAirspeedBridge::OnAirspeedMsg,
      this);

    if (!ok) {
      throw std::runtime_error("Failed to subscribe to Gazebo topic: " + gz_topic_);
    }

    // Publish cached data on ROS timer
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / publish_rate_hz));

    timer_ = this->create_wall_timer(
      period,
      std::bind(&VtolAirspeedBridge::PublishLatestRosMessages, this));

    RCLCPP_INFO(this->get_logger(), "vtol_airspeed_bridge started");
    RCLCPP_INFO(this->get_logger(), "Gazebo topic: %s", gz_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "ROS diff_pressure topic: %s", ros_diff_pressure_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "ROS temperature topic: %s", ros_temperature_topic_.c_str());
  }

private:
  void OnAirspeedMsg(const gz::msgs::AirSpeed &_msg)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_diff_pressure_ = _msg.diff_pressure();
    latest_temperature_ = _msg.temperature();
    has_data_ = true;
  }

  void PublishLatestRosMessages()
  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!has_data_) {
      return;
    }

    std_msgs::msg::Float64 diff_msg;
    diff_msg.data = latest_diff_pressure_;

    std_msgs::msg::Float64 temp_msg;
    temp_msg.data = latest_temperature_;

    diff_pressure_pub_->publish(diff_msg);
    temperature_pub_->publish(temp_msg);
  }

private:
  gz::transport::Node gz_node_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr diff_pressure_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr temperature_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string gz_topic_;
  std::string ros_diff_pressure_topic_;
  std::string ros_temperature_topic_;

  std::mutex data_mutex_;
  double latest_diff_pressure_{0.0};
  double latest_temperature_{0.0};
  bool has_data_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<VtolAirspeedBridge>();
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    fprintf(stderr, "vtol_airspeed_bridge exception: %s\n", e.what());
  }

  rclcpp::shutdown();
  return 0;
}