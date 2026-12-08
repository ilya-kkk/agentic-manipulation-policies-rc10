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
    const double leftMotor = std::clamp(40000.0 * (target - ql), -effort, effort);
    const double rightMotor = std::clamp(40000.0 * (target - qr), -effort, effort);
    if (std::abs(leftMotor) > effort || std::abs(rightMotor) > effort)
      throw std::runtime_error("jaw drive exceeds catalog effort");
    rig.leader->setForce(0, leftMotor);
    rig.follower->setForce(0, rightMotor);
    rig.world->step();
  };

  // Empty close: both controller joints receive the same target and must reach
  // their physical closed stops instead of spending effort on each other.
  auto free = makeRig();
  double maxSymmetry = 0;
  for (double t = 0; t < 2; t += dt) {
    step(free, 0);
    maxSymmetry = std::max(maxSymmetry, std::abs(
        free.leader->getPosition(0) - free.follower->getPosition(0)));
  }
  const double emptyLeft = free.leader->getPosition(0);
  const double emptyRight = free.follower->getPosition(0);

  // A centered rigid object blocks both inner pad faces at the same travel.
  auto centered = makeRig();
  const double centeredFace = 0.012;
  centered.leader->setPositionLowerLimit(0, centeredFace);
  centered.follower->setPositionLowerLimit(0, centeredFace);
  for (double t = 0; t < 2; t += dt) step(centered, 0);
  const double centeredError = std::abs(
      centered.leader->getPosition(0) - centered.follower->getPosition(0));

  // An immovable off-center object blocks the pads at different positions.
  // Each measured jaw must stop at its own contact; no controller-side mimic,
  // attachment, or position overwrite may erase that physical asymmetry.
  auto offCenter = makeRig();
  const double firstFace = 0.022;
  offCenter.follower->setPositionLowerLimit(0, firstFace);
  offCenter.leader->setPositionLowerLimit(0, centeredFace);
  for (double t = 0; t < 2; t += dt) step(offCenter, 0);
  const double ql = offCenter.leader->getPosition(0);
  const double qr = offCenter.follower->getPosition(0);
  for (double t = 0; t < 2; t += dt) step(offCenter, travel);
  const bool released = offCenter.leader->getPosition(0) > travel - 0.001 &&
                        offCenter.follower->getPosition(0) > travel - 0.001;

  std::cout << "empty_positions_m=" << emptyLeft << "," << emptyRight
            << " free_max_symmetry_error_m=" << maxSymmetry
            << " centered_error_m=" << centeredError
            << " off_center_positions_m=" << ql << "," << qr
            << " released=" << released << '\n';
  return std::abs(emptyLeft) < .001 && std::abs(emptyRight) < .001 && maxSymmetry < .001 &&
      centeredError < .001 &&
      std::abs(centered.leader->getPosition(0) - centeredFace) < .001 &&
      std::abs(centered.follower->getPosition(0) - centeredFace) < .001 &&
      std::abs(ql - centeredFace) < .001 &&
      std::abs(qr - firstFace) < .001 && released ? 0 : 1;
}
