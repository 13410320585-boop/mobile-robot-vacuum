#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

class TFTrajectoryRecorder : public rclcpp::Node
{
public:
  TFTrajectoryRecorder() : Node("tf_trajectory_recorder"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
  {
    // 声明参数
    this->declare_parameter<std::string>("target_frame", "odom");
    this->declare_parameter<std::string>("source_frame", "base_footprint");
    this->declare_parameter<double>("publish_rate", 10.0);

    // 获取参数
    target_frame_ = this->get_parameter("target_frame").as_string();
    source_frame_ = this->get_parameter("source_frame").as_string();
    double publish_rate = this->get_parameter("publish_rate").as_double();

    // 初始化发布器
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/trajectory", 10);

    // 创建定时器定期发布轨迹
    timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate),
      std::bind(&TFTrajectoryRecorder::timerCallback, this));
  }

private:
  void timerCallback()
  {
    try {
      // 获取最新的TF变换
      geometry_msgs::msg::TransformStamped transform = 
        tf_buffer_.lookupTransform(
          target_frame_, 
          source_frame_,
          tf2::TimePointZero);  // 获取最新可用变换

      // 转换为PoseStamped
      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = this->now();
      pose.header.frame_id = target_frame_;
      pose.pose.position.x = transform.transform.translation.x;
      pose.pose.position.y = transform.transform.translation.y;
      pose.pose.position.z = transform.transform.translation.z;
      pose.pose.orientation = transform.transform.rotation;

      // 添加到路径
      path_.poses.push_back(pose);
      path_.header.stamp = this->now();
      path_.header.frame_id = target_frame_;

      // 限制轨迹长度（保留最近1000个点）
      if (path_.poses.size() > 1000) {
        path_.poses.erase(path_.poses.begin());
      }

      // 发布路径
      path_pub_->publish(path_);

    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN(
        this->get_logger(),
        "Could not transform %s to %s: %s",
        target_frame_.c_str(), source_frame_.c_str(), ex.what());
    }
  }

  // 成员变量
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  nav_msgs::msg::Path path_;
  std::string target_frame_;
  std::string source_frame_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TFTrajectoryRecorder>());
  rclcpp::shutdown();
  return 0;
}
