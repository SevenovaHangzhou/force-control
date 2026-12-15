#include "integ_surface_alignment/node.hpp"

#include <csignal>
#include <iostream>

namespace
{
volatile std::sig_atomic_t stop_requested = 0;
void request_stop(int) { stop_requested = 1; }
}  // namespace

int main(int argc, char ** argv)
{
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  int result = 0;
  try {
    auto node = std::make_shared<integ_surface_alignment::SurfaceAlignmentNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    RCLCPP_INFO(node->get_logger(), "Surface alignment probe ready: unconfigured, no motion connection");
    while (rclcpp::ok() && !stop_requested) { executor.spin_once(std::chrono::milliseconds(100)); }
    if (rclcpp::ok() && node->get_current_state().label() != "finalized") { node->shutdown(); }
    executor.remove_node(node->get_node_base_interface());
  } catch (const std::exception & error) {
    std::cerr << "Surface alignment stopped: " << error.what() << '\n'; result = 1;
  }
  rclcpp::shutdown();
  return result;
}
