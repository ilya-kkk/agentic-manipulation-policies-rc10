// Force coupling for the PGC-140-50. Gazebo Harmonic's physics engine does not
// build an SDF mimic constraint, and a velocity command on that joint then
// does not move it. This system applies a bounded force on the follower so
// the measured joint position stays the physical one.
#include <algorithm>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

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
    if (!leader.Valid(ecm) || !follower.Valid(ecm))
    {
      std::cerr << "pgc coupling: joints were not found on the model\n";
      return;
    }
    leader.EnablePositionCheck(ecm);
    follower.EnablePositionCheck(ecm);
    follower.EnableVelocityCheck(ecm);
    ready = true;
    std::cerr << "pgc coupling: force-limited mimic on pgc_finger_mimic\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
  {
    if (!ready || info.paused)
      return;
    const auto leader_q = leader.Position(ecm);
    const auto follower_q = follower.Position(ecm);
    const auto follower_v = follower.Velocity(ecm);
    if (!leader_q || !follower_q || leader_q->empty() || follower_q->empty())
      return;
    const double velocity = follower_v && !follower_v->empty() ? follower_v->front() : 0.0;
    const double error = follower_q->front() - leader_q->front();
    // 1 mm of error is 12 N. The catalog grip limit caps the force at 140 N.
    // 40 N/mm until the 140 N catalog limit. Free-space lag at 36 mm/s is under 0.1 mm.
    const double force = std::clamp(-40000.0 * error - 80.0 * velocity, -140.0, 140.0);
    follower.SetForce(ecm, {force});
  }

 private:
  gz::sim::Joint leader{gz::sim::kNullEntity};
  gz::sim::Joint follower{gz::sim::kNullEntity};
  bool ready{false};
};
}  // namespace rc10

GZ_ADD_PLUGIN(rc10::PgcCoupling, gz::sim::System, rc10::PgcCoupling::ISystemConfigure,
              rc10::PgcCoupling::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(rc10::PgcCoupling, "rc10::PgcCoupling")
