#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "metrox_ros2/metrox_node.hpp"

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<metrox_ros2::MetroxNode>();
    rclcpp::spin(node);
  } catch (const std::exception & exc) {
    RCLCPP_FATAL(rclcpp::get_logger("metrox_node"), "Fatal error: %s", exc.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
