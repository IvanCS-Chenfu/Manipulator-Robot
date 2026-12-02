#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include <gz/msgs/wrench.pb.h>
#include <gz/transport/Node.hh>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

class ForceTorqueBridge final : public rclcpp::Node
{
public:
  ForceTorqueBridge()
  : Node("force_torque_bridge")
  {
    const auto gzTopic = declare_parameter<std::string>(
      "gz_topic", "/manipulator/force/ur5e/wrench");
    gzTopic_ = gzTopic;
    const auto rosTopic = declare_parameter<std::string>(
      "ros_topic", "/manipulator/force/ur5e/wrench");
    frameId_ = declare_parameter<std::string>("frame_id", "tool_pusher_link");
    if (frameId_.empty()) {
      throw std::runtime_error("frame_id no puede estar vacío");
    }
    publisher_ = create_publisher<geometry_msgs::msg::WrenchStamped>(rosTopic, 10);
    if (!gzNode_.Subscribe(gzTopic, &ForceTorqueBridge::OnWrench, this)) {
      throw std::runtime_error("No se pudo suscribir al tópico Gazebo " + gzTopic);
    }
    RCLCPP_INFO(get_logger(), "Leyendo %s y publicando en %s con marco %s",
      gzTopic.c_str(), rosTopic.c_str(), frameId_.c_str());
  }

  ~ForceTorqueBridge() override
  {
    if (!gzTopic_.empty()) {
      gzNode_.Unsubscribe(gzTopic_);
    }
  }

private:
  void OnWrench(const gz::msgs::Wrench & input)
  {
    const auto & force = input.force();
    const auto & torque = input.torque();
    if (!std::isfinite(force.x()) || !std::isfinite(force.y()) ||
        !std::isfinite(force.z()) || !std::isfinite(torque.x()) ||
        !std::isfinite(torque.y()) || !std::isfinite(torque.z())) {
      return;
    }
    geometry_msgs::msg::WrenchStamped output;
    output.header.stamp = now();
    output.header.frame_id = frameId_;
    output.wrench.force.x = force.x();
    output.wrench.force.y = force.y();
    output.wrench.force.z = force.z();
    output.wrench.torque.x = torque.x();
    output.wrench.torque.y = torque.y();
    output.wrench.torque.z = torque.z();
    publisher_->publish(output);
  }

  gz::transport::Node gzNode_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr publisher_;
  std::string frameId_;
  std::string gzTopic_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ForceTorqueBridge>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("force_torque_bridge"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
