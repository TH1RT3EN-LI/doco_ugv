#include <chrono>
#include <string>

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class UgvBaseDriverStubNode : public rclcpp::Node
{
public:
  UgvBaseDriverStubNode()
  : Node("ugv_base_driver")
  {
    timer_ = this->create_wall_timer(
      5s,
      [this]() {
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          5000,
          "ugv_base_driver was built without serial_driver/io_context. "
          "This stub is for sim-only workspaces; install the missing ROS packages "
          "to use the real chassis serial driver.");
      });
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<UgvBaseDriverStubNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
