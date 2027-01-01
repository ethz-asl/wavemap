#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap_msgs/msg/map.hpp>
#include <wavemap_ros_conversions/map_msg_conversions.h>

class YourNode : public rclcpp::Node {
 public:
  YourNode() : Node("your_node") {
    // Publish the map once per second
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
      // Convert the map to a ROS msg
      wavemap_msgs::msg::Map map_msg;
      if (wavemap::convert::mapToRosMsg(map_, "odom", now(), map_msg)) {
        // Publish the ROS message
        map_pub_->publish(map_msg);
      }
    });
  }

 private:
  // Create an empty map for illustration
  wavemap::HashedWaveletOctree map_{wavemap::HashedWaveletOctreeConfig{}};

  // Advertise the ROS topic
  rclcpp::Publisher<wavemap_msgs::msg::Map>::SharedPtr map_pub_ =
      create_publisher<wavemap_msgs::msg::Map>("map", 10);
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<YourNode>());
  rclcpp::shutdown();
}
