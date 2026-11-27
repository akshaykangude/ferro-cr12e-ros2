// FERRO C++ client example: any rclcpp node can drive the arm through the ferro_api services.
//   ros2 run ferro_examples_cpp move_client
#include <chrono>
#include <memory>

#include "ferro_msgs/msg/robot_state.hpp"
#include "ferro_msgs/srv/move_named.hpp"
#include "ferro_msgs/srv/move_pose.hpp"
#include "ferro_msgs/srv/set_gripper.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

template <typename SrvT>
typename SrvT::Response::SharedPtr call(const rclcpp::Node::SharedPtr & node,
                                        typename rclcpp::Client<SrvT>::SharedPtr client,
                                        typename SrvT::Request::SharedPtr req)
{
  if (!client->wait_for_service(10s)) {
    RCLCPP_ERROR(node->get_logger(), "service %s not available", client->get_service_name());
    return nullptr;
  }
  auto fut = client->async_send_request(req);
  if (rclcpp::spin_until_future_complete(node, fut, 120s) != rclcpp::FutureReturnCode::SUCCESS) {
    return nullptr;
  }
  return fut.get();
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("ferro_cpp_client");

  ferro_msgs::msg::RobotState::SharedPtr last;
  auto sub = node->create_subscription<ferro_msgs::msg::RobotState>(
    "/ferro/state", 10, [&last](ferro_msgs::msg::RobotState::SharedPtr m) {last = m;});

  auto named = node->create_client<ferro_msgs::srv::MoveNamed>("/ferro/move_named");
  auto pose = node->create_client<ferro_msgs::srv::MovePose>("/ferro/move_pose");
  auto grip = node->create_client<ferro_msgs::srv::SetGripper>("/ferro/gripper");

  // 1. named pose
  auto r1 = std::make_shared<ferro_msgs::srv::MoveNamed::Request>();
  r1->name = "ready";
  r1->speed = 0.4;
  if (auto res = call<ferro_msgs::srv::MoveNamed>(node, named, r1)) {
    RCLCPP_INFO(node->get_logger(), "ready: %s (%s, %.2f s)", res->success ? "OK" : "FAILED",
                res->message.c_str(), res->duration);
  }

  // 2. straight line 5 cm down along the TOOL axis (relative, frame "tcp")
  auto r2 = std::make_shared<ferro_msgs::srv::MovePose::Request>();
  r2->target.header.frame_id = "tcp";
  r2->target.pose.position.z = 0.05;
  r2->target.pose.orientation.w = 1.0;
  r2->relative = true;
  r2->linear = true;
  r2->speed = 0.2;
  if (auto res = call<ferro_msgs::srv::MovePose>(node, pose, r2)) {
    RCLCPP_INFO(node->get_logger(), "tool +z 5 cm: %s (%s)", res->success ? "OK" : "FAILED", res->message.c_str());
  }

  // 3. gripper (ignored gracefully when no gripper is fitted)
  auto r3 = std::make_shared<ferro_msgs::srv::SetGripper::Request>();
  r3->command = "close";
  if (auto res = call<ferro_msgs::srv::SetGripper>(node, grip, r3)) {
    RCLCPP_INFO(node->get_logger(), "gripper: %s", res->message.c_str());
  }

  // 4. read the state topic
  for (int i = 0; i < 50 && !last; ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(20ms);
  }
  if (last) {
    const auto & p = last->tcp_pose.position;
    RCLCPP_INFO(node->get_logger(), "mode=%s ready=%d TCP x=%.3f y=%.3f z=%.3f", last->mode.c_str(),
                last->ready, p.x, p.y, p.z);
  }
  rclcpp::shutdown();
  return 0;
}
