#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <wavemap_msgs/msg/map.hpp>
#include <wavemap_ros_conversions/map_msg_conversions.h>

class YourNode : public rclcpp::Node {
 public:
  YourNode() : Node("your_node") {
    // Subscribe to the ROS topic
    map_sub_ = create_subscription<wavemap_msgs::msg::Map>(
        "map", 10, [this](wavemap_msgs::msg::Map::ConstSharedPtr msg) {
          // Load the received map, or update the map that was received earlier
          wavemap::convert::rosMsgToMap(*msg, map_);
        });
  }

 private:
  // Smart pointer that will own the received map
  wavemap::MapBase::Ptr map_;
  rclcpp::Subscription<wavemap_msgs::msg::Map>::SharedPtr map_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<YourNode>());
  rclcpp::shutdown();
}
