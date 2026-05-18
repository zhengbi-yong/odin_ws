#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>

class CloudToOctomapNode : public rclcpp::Node
{
public:
  CloudToOctomapNode()
  : Node("cloud_to_octomap")
  {
    declare_parameter<double>("resolution", 0.05);
    declare_parameter<double>("max_range", 10.0);
    declare_parameter<std::string>("cloud_topic", "/odin1/cloud_slam");
    declare_parameter<std::string>("frame_id", "odom");
    declare_parameter<std::string>("octomap_topic", "/octomap");
    declare_parameter<int>("max_points_per_batch", 100000);

    resolution_ = get_parameter("resolution").as_double();
    max_range_ = get_parameter("max_range").as_double();
    cloud_topic_ = get_parameter("cloud_topic").as_string();
    frame_id_ = get_parameter("frame_id").as_string();
    octomap_topic_ = get_parameter("octomap_topic").as_string();
    max_points_per_batch_ = get_parameter("max_points_per_batch").as_int();

    tree_ = std::make_shared<octomap::OcTree>(resolution_);
    tree_->setProbHit(0.85);
    tree_->setProbMiss(0.35);
    tree_->setClampingThresMax(0.95);
    tree_->setClampingThresMin(0.12);

    octomap_pub_ = create_publisher<octomap_msgs::msg::Octomap>(
      octomap_topic_,
      rclcpp::QoS(1).transient_local().reliable());
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&CloudToOctomapNode::onCloud, this, std::placeholders::_1));

    timer_ = create_wall_timer(std::chrono::milliseconds(500),
      std::bind(&CloudToOctomapNode::publishOctomap, this));

    RCLCPP_INFO(get_logger(), "cloud_to_octomap started. cloud_topic=%s resolution=%.3f",
      cloud_topic_.c_str(), resolution_);
  }

private:
  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (msg->width * msg->height == 0) return;

    const size_t n = msg->width * msg->height;
    const auto * data_ptr = msg->data.data();

    size_t count = 0;
    for (size_t i = 0; i < n && count < (size_t)max_points_per_batch_; ++i) {
      const float x = *reinterpret_cast<const float*>(data_ptr + i * msg->point_step + msg->fields[0].offset);
      const float y = *reinterpret_cast<const float*>(data_ptr + i * msg->point_step + msg->fields[1].offset);
      const float z = *reinterpret_cast<const float*>(data_ptr + i * msg->point_step + msg->fields[2].offset);

      if (std::isnan(x) || std::isnan(y) || std::isnan(z)) continue;

      const float dist = std::sqrt(x*x + y*y + z*z);
      if (dist > max_range_) continue;

      tree_->updateNode(x, y, z, true);
      ++count;
    }

    tree_->updateInnerOccupancy();
    ++cloud_count_;
    if (cloud_count_ % 20 == 0) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
        "Inserted %zu points from cloud #%d. Tree size: %zu",
        count, cloud_count_, tree_->size());
    }
  }

  void publishOctomap()
  {
    if (tree_->size() == 0) return;

    octomap_msgs::msg::Octomap msg;
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_;
    msg.resolution = resolution_;
    msg.binary = false;
    msg.id = "OcTree";

    if (!octomap_msgs::fullMapToMsg(*tree_, msg)) {
      RCLCPP_ERROR(get_logger(), "Failed to serialize OctoMap");
      return;
    }
    octomap_pub_->publish(msg);
  }

  std::shared_ptr<octomap::OcTree> tree_;
  rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr octomap_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  double resolution_;
  double max_range_;
  int max_points_per_batch_;
  int cloud_count_{0};
  std::string cloud_topic_;
  std::string octomap_topic_;
  std::string frame_id_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudToOctomapNode>());
  rclcpp::shutdown();
  return 0;
}
