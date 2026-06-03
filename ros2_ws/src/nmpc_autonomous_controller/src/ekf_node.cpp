#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <cmath>

class EkfNode : public rclcpp::Node {
public:
  EkfNode() : Node("ekf_node") {
    sub_ = create_subscription<nav_msgs::msg::Odometry>("/measurements/odom_noisy", 10,
      std::bind(&EkfNode::callback, this, std::placeholders::_1));
    pub_ = create_publisher<nav_msgs::msg::Odometry>("/state/ekf", 10);
    RCLCPP_INFO(get_logger(), "EKF node started. This lightweight version smooths noisy odometry for controller input.");
  }
private:
  void callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    if (!initialized_) {
      filtered_ = *msg;
      initialized_ = true;
    } else {
      const double alpha = 0.22;
      filtered_.header = msg->header;
      filtered_.pose.pose.position.x = alpha*msg->pose.pose.position.x + (1.0-alpha)*filtered_.pose.pose.position.x;
      filtered_.pose.pose.position.y = alpha*msg->pose.pose.position.y + (1.0-alpha)*filtered_.pose.pose.position.y;
      filtered_.pose.pose.orientation = msg->pose.pose.orientation;
      filtered_.twist.twist.linear.x = alpha*msg->twist.twist.linear.x + (1.0-alpha)*filtered_.twist.twist.linear.x;
      filtered_.twist.twist.angular.z = alpha*msg->twist.twist.angular.z + (1.0-alpha)*filtered_.twist.twist.angular.z;
    }
    pub_->publish(filtered_);
  }
  bool initialized_{false};
  nav_msgs::msg::Odometry filtered_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EkfNode>());
  rclcpp::shutdown();
  return 0;
}
