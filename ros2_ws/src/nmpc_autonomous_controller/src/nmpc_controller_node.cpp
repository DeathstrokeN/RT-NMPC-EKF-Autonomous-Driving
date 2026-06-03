#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include "nmpc_autonomous_controller/controller.hpp"

using nmpc_autonomous_controller::SafetyAwareController;
using nmpc_autonomous_controller::VehicleState;

class NmpcControllerNode : public rclcpp::Node {
public:
  NmpcControllerNode() : Node("nmpc_controller_node") {
    state_sub_ = create_subscription<nav_msgs::msg::Odometry>("/state/ekf", 10,
      std::bind(&NmpcControllerNode::stateCallback, this, std::placeholders::_1));
    path_sub_ = create_subscription<nav_msgs::msg::Path>("/reference/path", 10,
      std::bind(&NmpcControllerNode::pathCallback, this, std::placeholders::_1));
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/control/steering_accel", 10);
    timer_ = create_wall_timer(std::chrono::milliseconds(50), std::bind(&NmpcControllerNode::controlLoop, this));
    RCLCPP_INFO(get_logger(), "Safety-aware NMPC controller node started.");
  }
private:
  void stateCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    last_state_ = *msg;
    has_state_ = true;
  }
  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
    last_path_ = *msg;
    has_path_ = !msg->poses.empty();
  }
  void controlLoop() {
    if (!has_state_) return;
    VehicleState s;
    s.x = last_state_.pose.pose.position.x;
    s.y = last_state_.pose.pose.position.y;
    s.vx = last_state_.twist.twist.linear.x;
    s.r = last_state_.twist.twist.angular.z;
    // For a complete system, yaw is extracted from quaternion and the nearest path point is used.
    const double y_ref = has_path_ ? last_path_.poses.front().pose.position.y : 0.0;
    const double psi_ref = 0.0;
    const double v_ref = 8.0;
    const auto cmd = controller_.update(s, y_ref, psi_ref, v_ref, 0.05);

    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now();
    out.header.frame_id = "base_link";
    out.twist.angular.z = cmd.steering;      // steering angle [rad]
    out.twist.linear.x = cmd.acceleration;   // acceleration [m/s^2]
    cmd_pub_->publish(out);
  }
  bool has_state_{false};
  bool has_path_{false};
  nav_msgs::msg::Odometry last_state_;
  nav_msgs::msg::Path last_path_;
  SafetyAwareController controller_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NmpcControllerNode>());
  rclcpp::shutdown();
  return 0;
}
