#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <octomap_msgs/msg/octomap.hpp>
#include <octomap_msgs/conversions.h>
#include <octomap/AbstractOcTree.h>
#include <octomap/OcTree.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/point.hpp>

class OctomapMarkerNode : public rclcpp::Node
{
public:
  OctomapMarkerNode()
  : Node("octomap_to_marker")
  {
    declare_parameter<std::string>("octomap_topic", "/octomap");
    declare_parameter<std::string>("marker_topic", "/octomap_markers");
    declare_parameter<int>("max_markers", 50000);

    auto octomap_topic = get_parameter("octomap_topic").as_string();
    auto marker_topic = get_parameter("marker_topic").as_string();
    max_markers_ = get_parameter("max_markers").as_int();

    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic, 1);
    octomap_sub_ = create_subscription<octomap_msgs::msg::Octomap>(
      octomap_topic, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&OctomapMarkerNode::onOctomap, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "octomap_to_marker started. subscribing to %s, publishing to %s",
      octomap_topic.c_str(), marker_topic.c_str());
  }

private:
  void onOctomap(const octomap_msgs::msg::Octomap::SharedPtr msg)
  {
    std::unique_ptr<octomap::AbstractOcTree> tree_ptr(octomap_msgs::msgToMap(*msg));
    if (!tree_ptr) {
      RCLCPP_ERROR(get_logger(), "Failed to decode octomap");
      return;
    }
    auto* oc_tree = dynamic_cast<octomap::OcTree*>(tree_ptr.get());
    if (!oc_tree) {
      RCLCPP_ERROR(get_logger(), "Not an OcTree");
      return;
    }

    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = now();
    marker.header.frame_id = msg->header.frame_id;
    marker.ns = "octomap";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = oc_tree->getResolution();
    marker.scale.y = oc_tree->getResolution();
    marker.scale.z = oc_tree->getResolution();
    marker.color.r = 0.95;
    marker.color.g = 0.45;
    marker.color.b = 0.15;
    marker.color.a = 0.85;

    int count = 0;
    for (auto it = oc_tree->begin_leafs(); it != oc_tree->end_leafs() && count < max_markers_; ++it) {
      if (!oc_tree->isNodeOccupied(*it)) continue;
      geometry_msgs::msg::Point p;
      p.x = it.getX();
      p.y = it.getY();
      p.z = it.getZ();
      marker.points.push_back(p);
      ++count;
    }

    RCLCPP_INFO(get_logger(), "Octomap has %zu occupied voxels, publishing %d markers",
      oc_tree->size(), count);
    array.markers.push_back(marker);
    marker_pub_->publish(array);
  }

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
  int max_markers_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OctomapMarkerNode>());
  rclcpp::shutdown();
  return 0;
}
