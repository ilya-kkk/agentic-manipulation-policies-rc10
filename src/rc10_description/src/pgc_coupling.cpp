// Mechanical coupling for the PGC-140-50. Gazebo Harmonic's physics engine
// does not build an SDF mimic constraint. Apply the bounded spring reaction to
// both moving links so the linkage is internal and blocked pads remain physical.
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include "pgc_force.hpp"

namespace rc10
{
class PgcCoupling : public gz::sim::System,
                    public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPreUpdate
{
 public:
  void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override
  {
    gz::sim::Model model(entity);
    leader = gz::sim::Joint(model.JointByName(ecm, "pgc_finger"));
    follower = gz::sim::Joint(model.JointByName(ecm, "pgc_finger_mimic"));
    leaderLink = gz::sim::Link(model.LinkByName(ecm, "left_finger"));
    followerLink = gz::sim::Link(model.LinkByName(ecm, "right_finger"));
    if (!leader.Valid(ecm) || !follower.Valid(ecm) ||
        !leaderLink.Valid(ecm) || !followerLink.Valid(ecm))
    {
      std::cerr << "pgc coupling: joints or moving links were not found on the model\n";
      return;
    }
    leader.EnablePositionCheck(ecm);
    follower.EnablePositionCheck(ecm);
    ready = true;
    std::cerr << "pgc coupling: equal-and-opposite force-limited jaw linkage\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
  {
    if (!ready || info.paused)
      return;
    const auto leader_q = leader.Position(ecm);
    const auto follower_q = follower.Position(ecm);
    if (!leader_q || !follower_q || leader_q->empty() || follower_q->empty())
      return;
    const auto forces = PgcSpringForces(leader_q->front(), follower_q->front());
    const auto leaderPose = leaderLink.WorldPose(ecm);
    const auto followerPose = followerLink.WorldPose(ecm);
    if (!leaderPose || !followerPose)
      return;
    const gz::math::Vector3d localAxis(-1.0, 0.0, 0.0);
    leaderLink.AddWorldForce(
        ecm, leaderPose->Rot().RotateVector(localAxis) * forces.leader);
    followerLink.AddWorldForce(
        ecm, followerPose->Rot().RotateVector(localAxis) * forces.follower);
  }

 private:
  gz::sim::Joint leader{gz::sim::kNullEntity};
  gz::sim::Joint follower{gz::sim::kNullEntity};
  gz::sim::Link leaderLink{gz::sim::kNullEntity};
  gz::sim::Link followerLink{gz::sim::kNullEntity};
  bool ready{false};
};
}  // namespace rc10

GZ_ADD_PLUGIN(rc10::PgcCoupling, gz::sim::System, rc10::PgcCoupling::ISystemConfigure,
              rc10::PgcCoupling::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(rc10::PgcCoupling, "rc10::PgcCoupling")
