// Entry point. rclcpp's default signal handler shuts the context down before main() regains control,
// which would make it impossible to publish a final zero velocity. We therefore install our own
// SIGINT/SIGTERM handler, leave the loop, publish an explicit stop, and only then shut down.
#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <thread>

#include "ar_controller/controller_node.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
std::atomic<bool> g_stop_requested{false};
void on_signal(int) {g_stop_requested.store(true);}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  int exit_code = 0;
  try {
    auto node = std::make_shared<ar_controller::ObstacleAvoidanceNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    while (rclcpp::ok() && !g_stop_requested.load()) {
      executor.spin_once(std::chrono::milliseconds(50));
    }

    RCLCPP_INFO(node->get_logger(), "Shutting down: publishing zero velocity");
    node->publish_safe_stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));  // let DDS flush the message
    executor.remove_node(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("obstacle_avoidance"), "Fatal: %s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
