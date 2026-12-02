#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Vector3.hh>

#include <functional>
#include <string>
#include <vector>

namespace gazebo {

// One sphere per wheel. Each step, keep mu1 along the roller axis in the
// chassis frame so the free direction stays perpendicular to that axis.
// Sixteen spinning roller bodies eat the wheel torque and do not push the hull.
class MecanumContact : public ModelPlugin {
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    if (!sdf->HasElement("wheel")) {
      gzerr << "mecanum_contact: no <wheel> entries\n";
      return;
    }
    sdf::ElementPtr el = sdf->GetElement("wheel");
    while (el) {
      Wheel wheel;
      wheel.link_name = el->Get<std::string>("link");
      wheel.fdir = el->Get<ignition::math::Vector3d>("fdir");
      const double n = wheel.fdir.Length();
      if (n < 1e-6) {
        gzerr << "mecanum_contact: zero fdir on " << wheel.link_name << "\n";
        el = el->GetNextElement("wheel");
        continue;
      }
      wheel.fdir /= n;
      wheel.link = model_->GetLink(wheel.link_name);
      if (!wheel.link || wheel.link->GetCollisions().empty()) {
        gzerr << "mecanum_contact: link has no collision: " << wheel.link_name << "\n";
        el = el->GetNextElement("wheel");
        continue;
      }
      wheel.collision = wheel.link->GetCollisions()[0];
      wheels_.push_back(wheel);
      el = el->GetNextElement("wheel");
    }
    if (wheels_.empty()) {
      gzerr << "mecanum_contact: no usable wheels\n";
      return;
    }
    base_ = model_->GetLink("base_link");
    if (!base_) {
      gzerr << "mecanum_contact: base_link missing\n";
      return;
    }
    conn_ = event::Events::ConnectWorldUpdateBegin(std::bind(&MecanumContact::OnUpdate, this));
    gzmsg << "mecanum_contact: " << wheels_.size() << " wheels\n";
  }

  void OnUpdate() {
    const auto base_rot = base_->WorldPose().Rot();
    for (const auto &wheel : wheels_) {
      auto pyramid = wheel.collision->GetSurface()->FrictionPyramid();
      if (!pyramid) {
        continue;
      }
      pyramid->SetMuPrimary(2.0);
      pyramid->SetMuSecondary(0.05);
      const ignition::math::Vector3d dir_world = base_rot.RotateVector(wheel.fdir);
      pyramid->direction1 = wheel.collision->WorldPose().Rot().Inverse().RotateVector(dir_world);
    }
  }

 private:
  struct Wheel {
    std::string link_name;
    ignition::math::Vector3d fdir;
    physics::LinkPtr link;
    physics::CollisionPtr collision;
  };

  physics::ModelPtr model_;
  physics::LinkPtr base_;
  std::vector<Wheel> wheels_;
  event::ConnectionPtr conn_;
};

GZ_REGISTER_MODEL_PLUGIN(MecanumContact)
}  // namespace gazebo
