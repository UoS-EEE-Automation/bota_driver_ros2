// Standalone executable for bota_driver::BotaDriverLCNode.
// The node itself lives in the bota_driver_lcnode_component library, which can also
// be loaded into a component container (see launch/bota_driver_composable.launch.py).

#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "bota_driver/bota_driver_lcnode.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  int exit_code = 0;
  try
  {
    // Name, namespace, parameters and remappings come from --ros-args
    auto node = std::make_shared<bota_driver::BotaDriverLCNode>(rclcpp::NodeOptions());

    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(node->get_node_base_interface());
    exec.spin();
  }
  catch (const std::exception &)
  {
    // The constructor already logged the reason with the node's logger
    exit_code = 1;
  }

  rclcpp::shutdown();
  return exit_code;
}
