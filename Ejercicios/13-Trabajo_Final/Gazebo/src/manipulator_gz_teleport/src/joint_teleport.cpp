#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <gz/msgs/model.pb.h>
#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/Joint.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace manipulator_mci
{
class JointTeleport final : public gz::sim::System,
                            public gz::sim::ISystemConfigure,
                            public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &,
                 gz::sim::EventManager &) override
  {
    modelEntity_ = _entity;
    if (_sdf && _sdf->HasElement("topic")) {
      topic_ = _sdf->Get<std::string>("topic");
    }
    if (topic_.empty()) {
      gzerr << "JointTeleport necesita un <topic>" << std::endl;
      return;
    }
    if (!node_.Subscribe(topic_, &JointTeleport::OnTarget, this)) {
      gzerr << "No se pudo suscribir al topic de salto articular " << topic_ << std::endl;
      return;
    }
    gzmsg << "JointTeleport escucha " << topic_ << std::endl;
  }

  void PreUpdate(const gz::sim::UpdateInfo &,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    gz::msgs::Model target;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!hasTarget_) {
        return;
      }
      // Reaplica el objetivo en cada iteración para que la gravedad o las
      // colisiones no desplacen la pose final de la captura estática.
      target = target_;
    }

    const gz::sim::Model model(modelEntity_);
    std::map<std::string, gz::sim::Entity> jointsByName;
    for (const auto entity : model.Joints(_ecm)) {
      const gz::sim::Joint joint(entity);
      const auto name = joint.Name(_ecm);
      if (name) {
        jointsByName[*name] = entity;
      }
    }

    std::vector<std::string> missing;
    for (const auto &requested : target.joint()) {
      if (!requested.has_axis1()) {
        continue;
      }
      const auto found = jointsByName.find(requested.name());
      if (found == jointsByName.end()) {
        missing.push_back(requested.name());
        continue;
      }
      gz::sim::Joint joint(found->second);
      joint.ResetPosition(_ecm, {requested.axis1().position()});
      joint.ResetVelocity(_ecm, {0.0});
    }
    if (!missing.empty()) {
      gzerr << "Se ignoraron joints no presentes en el modelo: ";
      for (const auto &name : missing) {
        gzerr << name << " ";
      }
      gzerr << std::endl;
    }
    gzmsg << "Configuración articular aplicada instantáneamente a "
          << target.joint_size() << " joints; se mantiene fija para evitar deriva física." << std::endl;
  }

private:
  void OnTarget(const gz::msgs::Model &_message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target_ = _message;
    hasTarget_ = true;
  }

  gz::sim::Entity modelEntity_{gz::sim::kNullEntity};
  gz::transport::Node node_;
  std::string topic_;
  std::mutex mutex_;
  gz::msgs::Model target_;
  bool hasTarget_{false};
};
}

GZ_ADD_PLUGIN(manipulator_mci::JointTeleport,
              gz::sim::System,
              manipulator_mci::JointTeleport::ISystemConfigure,
              manipulator_mci::JointTeleport::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(manipulator_mci::JointTeleport,
                    "manipulator_mci::JointTeleport")
