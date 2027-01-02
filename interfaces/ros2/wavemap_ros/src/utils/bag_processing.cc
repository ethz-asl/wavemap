#include "wavemap_ros/utils/bag_processing.h"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <exception>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <wavemap/core/utils/profile/profiler_interface.h>
#include <wavemap/core/utils/time/map_time.h>

namespace wavemap {
namespace {
using BagMessagePtr = std::shared_ptr<rosbag2_storage::SerializedBagMessage>;

struct Input {
  RosInputBase* input;
  size_t num_messages = 0;
};
using InputMap = std::multimap<std::string, Input>;

struct Bag {
  std::unique_ptr<rosbag2_cpp::Reader> reader;
  BagMessagePtr next_message;

  void readNextMessage() {
    next_message = reader->has_next() ? reader->read_next() : nullptr;
  }
};

Bag openBag(const std::string& path, const std::vector<std::string>& topics) {
  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = path;
  // NOTE: In contrast to the reader's default constructor, the factory also
  //       supports compressed bags.
  Bag bag{rosbag2_transport::ReaderWriterFactory::make_reader(storage_options),
          nullptr};
  bag.reader->open(storage_options);
  rosbag2_storage::StorageFilter filter;
  filter.topics = topics;
  bag.reader->set_filter(filter);
  bag.readNextMessage();
  return bag;
}

// Check that each input's topic is available with the right message type
bool checkTopics(const std::vector<Bag>& bags, const InputMap& inputs,
                 const rclcpp::Logger& logger) {
  bool all_valid = true;
  for (const auto& [topic_name, input] : inputs) {
    const std::string& expected_type = input.input->getMessageType();
    bool is_available = false;
    for (const Bag& bag : bags) {
      for (const auto& topic : bag.reader->get_all_topics_and_types()) {
        if (topic.name != topic_name) {
          continue;
        }
        is_available = true;
        if (topic.type != expected_type) {
          RCLCPP_ERROR_STREAM(logger, "Topic \""
                                          << topic_name << "\" has type \""
                                          << topic.type << "\" instead of \""
                                          << expected_type << "\".");
          all_valid = false;
        }
      }
    }
    if (!is_available) {
      RCLCPP_ERROR_STREAM(logger, "The bags do not contain topic \""
                                      << topic_name
                                      << "\", which is used by an input.");
      all_valid = false;
    }
  }
  return all_valid;
}

void addTransforms(const rclcpp::SerializedMessage& serialized_msg,
                   bool is_static, tf2_ros::Buffer& buffer) {
  tf2_msgs::msg::TFMessage msg;
  rclcpp::Serialization<tf2_msgs::msg::TFMessage>().deserialize_message(
      &serialized_msg, &msg);
  for (const auto& transform : msg.transforms) {
    buffer.setTransform(transform, "bag", is_static);
  }
}

// NOTE: Throws if a bag can't be read.
bool processBagsImpl(const std::vector<std::string>& bag_paths,
                     rclcpp::Node& node, RosServer& server) {
  const auto resolve_topic_name = [&node](const std::string& name) {
    return node.get_node_topics_interface()->resolve_topic_name(name);
  };
  const std::string tf_topic = resolve_topic_name("/tf");
  const std::string tf_static_topic = resolve_topic_name("/tf_static");
  tf2_ros::Buffer& tf_buffer = server.getTransformer().getBuffer();

  InputMap inputs;
  std::vector<std::string> topics{tf_topic};
  for (const auto& input : server.getInputs()) {
    topics.emplace_back(resolve_topic_name(input->getTopicName()));
    inputs.emplace(topics.back(), Input{input.get()});
  }

  // Load all static transforms first
  // NOTE: They apply to all measurements, regardless of when they were
  // recorded.
  for (const std::string& path : bag_paths) {
    Bag bag = openBag(path, {tf_static_topic});
    for (; bag.next_message; bag.readNextMessage()) {
      addTransforms(
          rclcpp::SerializedMessage{*bag.next_message->serialized_data},
          /*is_static=*/true, tf_buffer);
    }
  }

  std::vector<Bag> bags;
  for (const std::string& path : bag_paths) {
    bags.emplace_back(openBag(path, topics));
  }
  if (!checkTopics(bags, inputs, node.get_logger())) {
    return false;
  }

  // Process the messages in the order in which they were recorded
  while (true) {
    bags.erase(std::remove_if(bags.begin(), bags.end(),
                              [](const Bag& bag) { return !bag.next_message; }),
               bags.end());
    if (bags.empty()) {
      break;
    }
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(node.get_logger(), "Interrupted while processing bags.");
      return false;
    }
    Bag& bag = *std::min_element(bags.begin(), bags.end(),
                                 [](const Bag& lhs, const Bag& rhs) {
                                   return lhs.next_message->recv_timestamp <
                                          rhs.next_message->recv_timestamp;
                                 });
    const BagMessagePtr bag_message = bag.next_message;
    bag.readNextMessage();

    ProfilerZoneScopedN("processBagMessage");
    setMapTime(
        Timestamp{std::chrono::nanoseconds{bag_message->recv_timestamp}});
    const rclcpp::SerializedMessage msg{*bag_message->serialized_data};
    if (bag_message->topic_name == tf_topic) {
      addTransforms(msg, /*is_static=*/false, tf_buffer);
      for (const auto& input : server.getInputs()) {
        input->processQueue(/*wait_for_poses=*/true);
      }
      continue;
    }
    const auto [begin, end] = inputs.equal_range(bag_message->topic_name);
    for (auto it = begin; it != end; ++it) {
      it->second.input->processMessage(msg);
      ++it->second.num_messages;
    }
  }

  // Integrate the measurements that were still waiting for their pose
  for (const auto& [topic_name, input] : inputs) {
    input.input->processQueue(/*wait_for_poses=*/false);
  }
  server.getPipeline().runOperations(/*force_run_all=*/true);
  server.getMap()->prune();

  // Report how many measurements were used
  bool has_integrated_measurements = false;
  for (const auto& [topic_name, input] : inputs) {
    const size_t num_integrated = input.input->getNumIntegratedMeasurements();
    has_integrated_measurements |= 0 < num_integrated;
    RCLCPP_INFO_STREAM(
        node.get_logger(),
        "Integrated " << num_integrated << " of " << input.num_messages
                      << " measurements from topic \"" << topic_name << "\".");
  }
  if (!has_integrated_measurements) {
    RCLCPP_ERROR(node.get_logger(), "No measurements could be integrated.");
  }
  return has_integrated_measurements;
}
}  // namespace

bool processBags(const std::vector<std::string>& bag_paths, rclcpp::Node& node,
                 RosServer& server) {
  ProfilerZoneScoped;
  try {
    return processBagsImpl(bag_paths, node, server);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(node.get_logger(),
                        "Could not process bags: " << e.what());
    return false;
  }
}
}  // namespace wavemap
