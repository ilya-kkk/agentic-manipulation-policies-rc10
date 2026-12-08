// Offline two-jaw DART reproduction. No Gazebo server, transport or ROS.
#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include <dart/dynamics/BodyNode.hpp>
#include <dart/dynamics/PrismaticJoint.hpp>
#include <dart/dynamics/Skeleton.hpp>
#include <dart/simulation/World.hpp>

#include "pgc_force.hpp"

int main(int argc, char **argv)
{
  // Extracted from the production description by run.py.
  if (argc != 8) throw std::invalid_argument("dt mass damping friction travel speed effort");
  const double dt = std::stod(argv[1]), mass = std::stod(argv[2]), damping = std::stod(argv[3]);
  const double friction = std::stod(argv[4]), travel = std::stod(argv[5]);
  const double speed = std::stod(argv[6]), effort = std::stod(argv[7]);

  struct Rig
  {
    dart::simulation::WorldPtr world;
    dart::dynamics::PrismaticJoint *leader;
    dart::dynamics::PrismaticJoint *follower;
  };
  auto makeRig = [&]() {
    Rig rig{dart::simulation::World::create(), nullptr, nullptr};
    rig.world->setTimeStep(dt);
    rig.world->setGravity(Eigen::Vector3d::Zero());
    auto mechanism = dart::dynamics::Skeleton::create("parallel_jaws");
    auto [leader, left] =
        mechanism->createJointAndBodyNodePair<dart::dynamics::PrismaticJoint>(nullptr);
    auto [follower, right] =
        mechanism->createJointAndBodyNodePair<dart::dynamics::PrismaticJoint>(nullptr);
    for (auto *joint : {leader, follower}) {
      joint->setDampingCoefficient(0, damping);
      joint->setCoulombFriction(0, friction);
      joint->setPositionLowerLimit(0, 0);
      joint->setPositionUpperLimit(0, travel);
      joint->setVelocityLowerLimit(0, -speed);
      joint->setVelocityUpperLimit(0, speed);
      joint->setLimitEnforcement(true);
    }
    left->setMass(mass);
    right->setMass(mass);
    const double open = travel - 0.0001;
    leader->setPosition(0, open);
    follower->setPosition(0, open);
    rig.world->addSkeleton(mechanism);
    rig.leader = leader;
    rig.follower = follower;
    return rig;
  };
  auto step = [&](Rig &rig, double target) {
    const double ql = rig.leader->getPosition(0);
    const double qr = rig.follower->getPosition(0);
    const double motor = std::clamp(40000.0 * (target - ql), -effort, effort);
    const auto spring = rc10::PgcSpringForces(ql, qr);
    if (std::abs(spring.leader + spring.follower) > 1e-12 ||
        std::abs(spring.leader) > effort || std::abs(spring.follower) > effort)
      throw std::runtime_error("coupling is not an internal bounded force");
    rig.leader->setForce(0, motor + spring.leader);
    rig.follower->setForce(0, spring.follower);
    rig.world->step();
  };

  // Free motion: the linkage must synchronize both jaws through close/open.
  auto free = makeRig();
  double maxSymmetry = 0;
  for (const double target : {0.0, travel}) {
    for (double t = 0; t < 2; t += dt) {
      step(free, target);
      maxSymmetry = std::max(maxSymmetry, std::abs(
          free.leader->getPosition(0) - free.follower->getPosition(0)));
    }
  }

  // A centered rigid object blocks both inner pad faces at the same travel.
  auto centered = makeRig();
  const double centeredFace = 0.012;
  centered.leader->setPositionLowerLimit(0, centeredFace);
  centered.follower->setPositionLowerLimit(0, centeredFace);
  for (double t = 0; t < 2; t += dt) step(centered, 0);
  const double centeredError = std::abs(
      centered.leader->getPosition(0) - centered.follower->getPosition(0));

  // An immovable off-center object blocks the follower first. The spring
  // reaction must stop the actuator within effort/stiffness; it must not pull
  // the follower through the object or teleport the leader to its close target.
  auto offCenter = makeRig();
  const double firstFace = 0.022;
  offCenter.follower->setPositionLowerLimit(0, firstFace);
  offCenter.leader->setPositionLowerLimit(0, centeredFace);
  for (double t = 0; t < 2; t += dt) step(offCenter, 0);
  const double ql = offCenter.leader->getPosition(0);
  const double qr = offCenter.follower->getPosition(0);
  const double mismatch = qr - ql;
  const auto loaded = rc10::PgcSpringForces(ql, qr);
  const double maxElasticDeflection = effort / 40000.0;
  for (double t = 0; t < 2; t += dt) step(offCenter, travel);
  const bool released = offCenter.leader->getPosition(0) > travel - 0.001 &&
                        offCenter.follower->getPosition(0) > travel - 0.001;

  std::cout << "free_max_symmetry_error_m=" << maxSymmetry
            << " centered_error_m=" << centeredError
            << " off_center_positions_m=" << ql << "," << qr
            << " off_center_deflection_m=" << mismatch
            << " off_center_reaction_n=" << loaded.leader
            << " released=" << released << '\n';
  return maxSymmetry < .001 && centeredError < .001 &&
      std::abs(centered.leader->getPosition(0) - centeredFace) < .001 &&
      std::abs(centered.follower->getPosition(0) - centeredFace) < .001 &&
      ql > centeredFace + .003 && std::abs(qr - firstFace) < .001 &&
      mismatch <= maxElasticDeflection + .0002 &&
      loaded.leader > 0.9 * effort && released ? 0 : 1;
}
