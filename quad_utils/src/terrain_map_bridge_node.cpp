// Glue between an external elevation mapper (elevation_mapping_cupy) and the
// quad-sdk terrain pipeline. Runs on the robot, next to the mapper.
//
// 1. Broadcasts map -> body on /tf from the robot's own state estimate, so the
//    mapper can place sensor data in the map frame without depending on
//    rviz_interface (which normally runs on the remote machine).
// 2. Republishes the mapper's GridMap on the topic, layer name and QoS the
//    grid_map filter chain (config/filter_chain.yaml) expects: the mapper
//    publishes layer "elevation" with volatile QoS, the filter chain subscribes
//    to layer "z" with transient-local QoS.

#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <quad_msgs/msg/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

class TerrainMapBridge : public rclcpp::Node {
 public:
  TerrainMapBridge() : rclcpp::Node("terrain_map_bridge") {
    const std::string state_topic =
        declare_parameter<std::string>("state_topic", "state/estimate");
    const std::string input_map_topic = declare_parameter<std::string>(
        "input_map_topic", "/elevation_mapping_node/elevation_map_raw");
    const std::string output_map_topic = declare_parameter<std::string>(
        "output_map_topic", "/mapping/terrain_map_raw");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    body_frame_ = declare_parameter<std::string>("body_frame", "body");
    input_layer_ = declare_parameter<std::string>("input_layer", "elevation");
    output_layer_ = declare_parameter<std::string>("output_layer", "z");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    const double tf_rate = declare_parameter<double>("tf_rate", 50.0);
    tf_period_ = rclcpp::Duration::from_seconds(1.0 / std::max(tf_rate, 1.0));
    // Optional: treat never-observed cells as flat ground at a known height.
    // Useful when the sensor cannot see the ground next to the robot.
    unknown_fill_enabled_ =
        declare_parameter<bool>("unknown_fill_enabled", false);
    unknown_fill_height_ =
        declare_parameter<double>("unknown_fill_height", 0.0);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    state_sub_ = create_subscription<quad_msgs::msg::RobotState>(
        state_topic, rclcpp::SensorDataQoS().keep_last(1),
        std::bind(&TerrainMapBridge::stateCallback, this,
                  std::placeholders::_1));

    // Matches the subscription QoS in config/filter_chain.yaml.
    const auto latched =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(output_map_topic,
                                                             latched);
    map_sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
        input_map_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
        std::bind(&TerrainMapBridge::mapCallback, this,
                  std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
                "TF %s -> %s from '%s'; map '%s' [%s] -> '%s' [%s]",
                map_frame_.c_str(), body_frame_.c_str(), state_topic.c_str(),
                input_map_topic.c_str(), input_layer_.c_str(),
                output_map_topic.c_str(), output_layer_.c_str());
  }

 private:
  void stateCallback(const quad_msgs::msg::RobotState::SharedPtr msg) {
    if (!publish_tf_) {
      return;
    }
    const rclcpp::Time now = this->now();
    if (have_last_tf_ && (now - last_tf_time_) < tf_period_) {
      return;
    }
    const auto& q = msg->body.pose.orientation;
    const double norm =
        std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (!std::isfinite(norm) || norm < 0.5) {
      // Estimator not initialized yet (all-zero quaternion).
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now;
    tf.header.frame_id = map_frame_;
    tf.child_frame_id = body_frame_;
    tf.transform.translation.x = msg->body.pose.position.x;
    tf.transform.translation.y = msg->body.pose.position.y;
    tf.transform.translation.z = msg->body.pose.position.z;
    tf.transform.rotation.x = q.x / norm;
    tf.transform.rotation.y = q.y / norm;
    tf.transform.rotation.z = q.z / norm;
    tf.transform.rotation.w = q.w / norm;
    tf_broadcaster_->sendTransform(tf);
    last_tf_time_ = now;
    have_last_tf_ = true;
  }

  void mapCallback(const grid_map_msgs::msg::GridMap::SharedPtr msg) {
    grid_map_msgs::msg::GridMap out = *msg;
    // The mapper stamps maps with the sensor's clock; the planners compare
    // against this machine's clock.
    out.header.stamp = this->now();
    out.header.frame_id = map_frame_;

    bool found = false;
    for (size_t i = 0; i < out.layers.size(); ++i) {
      if (out.layers[i] != input_layer_) {
        continue;
      }
      out.layers[i] = output_layer_;
      found = true;
      if (unknown_fill_enabled_ && i < out.data.size()) {
        const float fill = static_cast<float>(unknown_fill_height_);
        for (auto& v : out.data[i].data) {
          if (!std::isfinite(v)) {
            v = fill;
          }
        }
      }
    }
    for (auto& name : out.basic_layers) {
      if (name == input_layer_) {
        name = output_layer_;
      }
    }
    if (!found) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Incoming map has no layer '%s'; not republishing",
                           input_layer_.c_str());
      return;
    }
    map_pub_->publish(out);
  }

  std::string map_frame_;
  std::string body_frame_;
  std::string input_layer_;
  std::string output_layer_;
  bool publish_tf_ = true;
  bool unknown_fill_enabled_ = false;
  double unknown_fill_height_ = 0.0;
  rclcpp::Duration tf_period_ = rclcpp::Duration::from_seconds(0.02);
  rclcpp::Time last_tf_time_;
  bool have_last_tf_ = false;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<quad_msgs::msg::RobotState>::SharedPtr state_sub_;
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr map_sub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TerrainMapBridge>());
  rclcpp::shutdown();
  return 0;
}
