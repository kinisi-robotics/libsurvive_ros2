// Copyright 2022 Andrew Symington
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

// C++ system
#include <exception>
#include <memory>

// Others
#include "libsurvive_ros2/component.hpp"
#include "libsurvive_ros2/tracking_health.hpp"
#include "rclcpp/rclcpp.hpp"


// Main entry point of application.
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor exec;
  // Keep the node alive for the whole spin: add_node() only stores a weak
  // reference, so passing the temporary shared_ptr destroyed the Component right
  // away and main() sat in its destructor (worker_thread_.join()) forever —
  // the worker thread kept publishing, but no service or parameter request on
  // this node was ever served.
  std::shared_ptr<libsurvive_ros2::Component> node;
  try {
    node = std::make_shared<libsurvive_ros2::Component>(rclcpp::NodeOptions{});
  } catch (const std::exception & e) {
    // Exit non-zero, so a launch file with respawn=True tries again.
    RCLCPP_FATAL(rclcpp::get_logger("libsurvive_ros2"), "%s", e.what());
    rclcpp::shutdown();
    return libsurvive_ros2::kInitFailedExitCode;
  }
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
