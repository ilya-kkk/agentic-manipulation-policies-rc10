// Offline one-DOF DART reproduction. No Gazebo server, transport or ROS.
#include <algorithm>
#include <cmath>
#include <iostream>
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
  if (argc != 9) throw std::invalid_argument("dt mass damping friction travel speed effort legacy");
  const double dt = std::stod(argv[1]), mass = std::stod(argv[2]), damping = std::stod(argv[3]);
  const double friction = std::stod(argv[4]), travel = std::stod(argv[5]);
  const double speed = std::stod(argv[6]), effort = std::stod(argv[7]);
  const bool legacy = std::stoi(argv[8]) != 0;
  auto world = dart::simulation::World::create();
  world->setTimeStep(dt);
  world->setGravity(Eigen::Vector3d::Zero());
  auto body = dart::dynamics::Skeleton::create("isolated_follower");
  auto [joint, link] = body->createJointAndBodyNodePair<dart::dynamics::PrismaticJoint>(nullptr);
  link->setMass(mass);
  joint->setDampingCoefficient(0, damping);
  joint->setCoulombFriction(0, friction);
  joint->setPositionLowerLimit(0, 0);
  joint->setPositionUpperLimit(0, travel);
  joint->setVelocityLowerLimit(0, -speed);
  joint->setVelocityUpperLimit(0, speed);
  joint->setLimitEnforcement(true);
  world->addSkeleton(body);

  // Start inside the open stop, so the stop itself cannot pin the follower.
  const double open = travel - 0.0001, closed = travel - open;
  joint->setPosition(0, open - speed * dt);
  auto step = [&](double target) {
    const double q = joint->getPosition(0), v = joint->getVelocity(0);
    const double force = legacy ? std::clamp(40000.0 * (target - q) - 80.0 * v, -effort, effort)
                                : rc10::PgcDriveForce(target, q);
    if (std::abs(force) > effort) throw std::runtime_error("drive exceeds joint effort limit");
    joint->setForce(0, force);
    world->step();
  };
  double worstV = 0, worstSpan = 0, worstLag = 0, movingLag = 0;
  double from = open;
  for (const double target : {open, closed, open}) {
    double lo = travel, hi = 0;
    for (double t = 0; t < 2; t += dt) {
      // Move the master no faster than the catalog speed.
      const double reference = from + std::clamp(target-from, -speed*t, speed*t);
      step(reference);
      movingLag = std::max(movingLag, std::abs(reference - joint->getPosition(0)));
      if (t >= 1.5) {
        worstV = std::max(worstV, std::abs(joint->getVelocity(0)));
        lo = std::min(lo, joint->getPosition(0));
        hi = std::max(hi, joint->getPosition(0));
        worstLag = std::max(worstLag, std::abs(target - joint->getPosition(0)));
      }
    }
    worstSpan = std::max(worstSpan, hi - lo);
    from = target;
  }
  std::cout << "max_stationary_speed_m_s=" << worstV << " position_span_m=" << worstSpan
            << " stationary_error_m=" << worstLag << " max_tracking_error_m=" << movingLag << '\n';
  if (legacy)
    return std::abs(worstV - speed) < 1e-6 && std::abs(worstSpan - speed*dt) < 1e-6 ? 0 : 1;
  // Block the follower midway through the stroke; the force-limited drive
  // must load the constraint rather than overwriting the measured position.
  joint->setPositionLowerLimit(0, travel / 2);
  for (double t = 0; t < 2; t += dt) step(0);
  const double blocked = joint->getPosition(0);
  std::cout << "blocked_position_m=" << blocked
            << " blocked_drive_force_n=" << rc10::PgcDriveForce(0, blocked) << '\n';
  // Require numerical rest here (stricter than the real stop gate), and the
  // same 1 mm symmetry criterion as the existing PGC cycle/carry trial.
  return worstV < 1e-8 && movingLag < .001 && std::abs(blocked - travel/2) < .001
      && rc10::PgcDriveForce(0, blocked) == -effort && rc10::PgcDriveForce(travel, 0) == effort ? 0 : 1;
}
