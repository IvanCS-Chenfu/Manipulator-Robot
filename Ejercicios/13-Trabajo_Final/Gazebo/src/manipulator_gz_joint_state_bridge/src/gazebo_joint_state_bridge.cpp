#include <memory>
#include <stdexcept>
#include <string>

#include <gz/msgs/model.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

class GazeboJointStateBridge final : public rclcpp::Node
{
public:
  GazeboJointStateBridge()
  : Node("gazebo_joint_state_bridge")
  {
    const auto gz_topic = declare_parameter<std::string>(
      "gz_topic", "/world/empty/model/ur5e/joint_state");
    const auto ros_topic = declare_parameter<std::string>(
      "joint_state_topic", "/joint_states");

    publisher_ = create_publisher<sensor_msgs::msg::JointState>(ros_topic, 10);
    if (!gz_node_.Subscribe(gz_topic, &GazeboJointStateBridge::on_joint_states, this)) {
      throw std::runtime_error("No se pudo suscribir al tópico de Gazebo: " + gz_topic);
    }

    RCLCPP_INFO(get_logger(), "Convirtiendo %s a %s", gz_topic.c_str(), ros_topic.c_str());
  }

private:
  void on_joint_states(const gz::msgs::Model & model)
  {
    sensor_msgs::msg::JointState message;
    message.header.stamp = get_clock()->now();
    if (!received_first_message_) {
      RCLCPP_INFO(
        get_logger(), "Primer Model recibido de Gazebo: modelo=%s, articulaciones=%d",
        model.name().c_str(), model.joint_size());
      received_first_message_ = true;
    }
    for (const auto & joint : model.joint()) {
      if (!joint.has_axis1()) {
        continue;
      }
      message.name.push_back(joint.name());
      message.position.push_back(joint.axis1().position());
      message.velocity.push_back(joint.axis1().velocity());
    }

    if (!message.name.empty()) {
      publisher_->publish(message);
    }
  }

  gz::transport::Node gz_node_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  bool received_first_message_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<GazeboJointStateBridge>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("gazebo_joint_state_bridge"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
