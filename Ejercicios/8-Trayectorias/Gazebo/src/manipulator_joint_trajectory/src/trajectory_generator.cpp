#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "lib_tray/gen_tray_pol3.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

class TrajectoryGenerator final : public rclcpp::Node
{
public:
  TrajectoryGenerator()
  : Node("trajectory_generator")
  {
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names", std::vector<std::string>{});
    if (joint_names_.empty()) {
      throw std::runtime_error("joint_names no puede estar vacío");
    }
    joint_state_topic_ = declare_parameter<std::string>("joint_state_topic", "/joint_states");
    target_topic_ = declare_parameter<std::string>(
      "target_topic", "/manipulator/trajectory/joint_target");
    reference_topic_ = declare_parameter<std::string>(
      "reference_topic", "/manipulator/trajectory/reference");
    stop_topic_ = declare_parameter<std::string>(
      "stop_topic", "/manipulator/trajectory/stop");
    status_topic_ = declare_parameter<std::string>(
      "status_topic", "/manipulator/trajectory/status");

    reference_publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      reference_topic_, rclcpp::QoS(10));
    status_publisher_ = create_publisher<std_msgs::msg::String>(status_topic_, rclcpp::QoS(10));
    state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, rclcpp::QoS(10),
      std::bind(&TrajectoryGenerator::on_state, this, std::placeholders::_1));
    target_subscription_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      target_topic_, rclcpp::QoS(10),
      std::bind(&TrajectoryGenerator::on_target, this, std::placeholders::_1));
    stop_subscription_ = create_subscription<std_msgs::msg::Empty>(
      stop_topic_, rclcpp::QoS(10),
      [this](std_msgs::msg::Empty::ConstSharedPtr) {
        running_ = false;
        publish_status("Parada solicitada; el controlador mantendrá la postura medida.");
      });
    timer_ = create_wall_timer(
      std::chrono::milliseconds(5), std::bind(&TrajectoryGenerator::publish_sample, this));
    RCLCPP_INFO(get_logger(), "Generador cúbico listo para %zu joints", joint_names_.size());
  }

private:
  void publish_status(const std::string & text)
  {
    std_msgs::msg::String message;
    message.data = text;
    status_publisher_->publish(message);
  }

  void on_state(const sensor_msgs::msg::JointState::ConstSharedPtr message)
  {
    if (message->name.size() != message->position.size() ||
      message->name.size() != message->velocity.size())
    {
      return;
    }
    for (std::size_t i = 0; i < message->name.size(); ++i) {
      if (!std::isfinite(message->position[i]) || !std::isfinite(message->velocity[i])) {
        return;
      }
      measured_position_[message->name[i]] = message->position[i];
      measured_velocity_[message->name[i]] = message->velocity[i];
    }
    has_state_ = std::all_of(
      joint_names_.begin(), joint_names_.end(), [this](const std::string & name) {
        return measured_position_.count(name) != 0 && measured_velocity_.count(name) != 0;
      });
  }

  void on_target(const std_msgs::msg::Float64MultiArray::ConstSharedPtr message)
  {
    const auto dof = joint_names_.size();
    if (message->data.size() != dof + 1 || !has_state_) {
      publish_status("Objetivo rechazado: se necesita estado articular completo y un valor por joint más duración.");
      return;
    }
    const double duration = message->data[0];
    if (!std::isfinite(duration) || duration <= 0.0) {
      publish_status("Objetivo rechazado: la duración debe ser positiva y finita.");
      return;
    }
    for (const auto value : message->data) {
      if (!std::isfinite(value)) {
        publish_status("Objetivo rechazado: contiene valores no finitos.");
        return;
      }
    }

    std::vector<double> q0, qf, dq0, dqf(dof, 0.0), tf(dof, duration);
    std::vector<bool> absolute(dof, true);
    q0.reserve(dof);
    qf.reserve(dof);
    dq0.reserve(dof);
    for (std::size_t i = 0; i < dof; ++i) {
      q0.push_back(measured_position_.at(joint_names_[i]));
      dq0.push_back(measured_velocity_.at(joint_names_[i]));
      qf.push_back(message->data[i + 1]);
    }

    try {
      generator_ = std::make_unique<lib_tray::GenTrayPol3>(dof);
      generator_->calcular_trayectoria(q0, qf, dq0, dqf, tf, absolute);
    } catch (const std::exception & error) {
      publish_status(std::string("No se pudo generar la trayectoria: ") + error.what());
      return;
    }
    start_time_ = get_clock()->now();
    duration_ = duration;
    running_ = true;
    reported_complete_ = false;
    publish_status("Trayectoria en ejecución.");
  }

  void publish_sample()
  {
    if (!running_ || !generator_) {
      return;
    }
    const double elapsed = std::max(0.0, (get_clock()->now() - start_time_).seconds());
    const auto sample = generator_->evaluar(elapsed);
    trajectory_msgs::msg::JointTrajectory reference;
    reference.header.stamp = get_clock()->now();
    reference.joint_names = joint_names_;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    const auto sample_time = std::min(elapsed, duration_);
    const auto sample_nanoseconds = static_cast<int64_t>(std::llround(sample_time * 1e9));
    point.time_from_start.sec = static_cast<int32_t>(sample_nanoseconds / 1000000000LL);
    point.time_from_start.nanosec = static_cast<uint32_t>(sample_nanoseconds % 1000000000LL);
    point.positions.reserve(sample.size());
    point.velocities.reserve(sample.size());
    point.accelerations.reserve(sample.size());
    for (const auto & axis : sample) {
      point.positions.push_back(axis[0]);
      point.velocities.push_back(axis[1]);
      point.accelerations.push_back(axis[2]);
    }
    reference.points.push_back(std::move(point));
    reference_publisher_->publish(reference);
    if (elapsed >= duration_ && !reported_complete_) {
      reported_complete_ = true;
      running_ = false;
      publish_status("Trayectoria completada; el controlador mantiene el destino.");
    }
  }

  std::vector<std::string> joint_names_;
  std::string joint_state_topic_, target_topic_, reference_topic_, stop_topic_, status_topic_;
  std::unordered_map<std::string, double> measured_position_, measured_velocity_;
  bool has_state_{false}, running_{false}, reported_complete_{false};
  double duration_{0.0};
  rclcpp::Time start_time_{0, 0, RCL_SYSTEM_TIME};
  std::unique_ptr<lib_tray::GenTrayPol3> generator_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_subscription_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_subscription_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr reference_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<TrajectoryGenerator>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("trajectory_generator"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
