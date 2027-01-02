#include "wavemap_ros/ros_server.h"

#include "wavemap_ros/utils/ros_log_sink.h"

int main(int argc, char** argv) {
  ros::init(argc, argv, "wavemap_ros_server");
  wavemap::logging::setSink(wavemap::logToRosConsole);

  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");
  wavemap::RosServer wavemap_server(nh, nh_private);

  ros::spin();
  return 0;
}
