#include <algorithm>
#include <fstream>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("field_tf_source_recorder");
  std::ofstream output("/out/tf-sources.csv");
  output << "tf_ns,parent,child,publisher\n";
  auto listener = node->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", rclcpp::QoS(100).best_effort(),
    [&](tf2_msgs::msg::TFMessage::ConstSharedPtr msg, const rclcpp::MessageInfo &info) {
      for (const auto &tf : msg->transforms) {
        if (tf.header.frame_id != "map") continue;
        const auto &gid = info.get_rmw_message_info().publisher_gid;
        std::string origin = "unresolved";
        for (const auto &endpoint : node->get_publishers_info_by_topic("/tf")) {
          const auto &id = endpoint.endpoint_gid();
          if (std::equal(id.begin(), id.end(), gid.data)) {
            origin = endpoint.node_namespace() + "/" + endpoint.node_name();
            break;
          }
        }
        output << rclcpp::Time(tf.header.stamp).nanoseconds() << ",map,"
               << tf.child_frame_id << "," << origin << std::endl;
      }
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
