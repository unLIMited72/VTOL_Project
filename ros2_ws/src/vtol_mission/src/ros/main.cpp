#include "vtol_mission/mission_node.hpp"
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<vtol_mission::MissionNode>());
  } catch (const std::exception &e) {
    fprintf(stderr, "vtol_mission: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
