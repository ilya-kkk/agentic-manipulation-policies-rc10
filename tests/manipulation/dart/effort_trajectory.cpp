// Candidate effort-only JTC tracking law in a standalone DART rig.
// This is an actuator regression, not a contact or full-stack grasp test.
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <dart/dynamics/BodyNode.hpp>
#include <dart/dynamics/PrismaticJoint.hpp>
#include <dart/dynamics/Skeleton.hpp>
#include <dart/simulation/World.hpp>

int main(int argc, char **argv)
{
  if (argc != 12)
    throw std::invalid_argument("dt mass damping friction travel speed effort rate p d clamp");
  const double dt = std::stod(argv[1]), mass = std::stod(argv[2]);
  const double damping = std::stod(argv[3]), friction = std::stod(argv[4]);
  const double travel = std::stod(argv[5]), speed = std::stod(argv[6]);
  const double effort = std::stod(argv[7]), rate = std::stod(argv[8]);
  const double kp = std::stod(argv[9]), kd = std::stod(argv[10]), cap = std::stod(argv[11]);
  if (!(dt > 0 && mass > 0 && travel > 0 && speed > 0 && rate > 0 &&
        kp > 0 && kd >= 0 && cap > 0 && cap <= effort))
    throw std::invalid_argument("invalid actuator parameters");
  const int stride = static_cast<int>(std::llround(1.0 / (rate * dt)));
  if (stride < 1 || std::abs(stride * dt - 1.0 / rate) > 1e-8)
    throw std::invalid_argument("controller period not an integer multiple of physics timestep");
  bool all = true;
  std::cout << std::setprecision(17);
  for (bool close : {false, true}) {
    for (double load : {0.0, 0.13712, 1.0}) {
      auto world = dart::simulation::World::create();
      world->setTimeStep(dt);
      world->setGravity(Eigen::Vector3d::Zero());
      auto rig = dart::dynamics::Skeleton::create("effort_jaw");
      auto [joint, body] = rig->createJointAndBodyNodePair<dart::dynamics::PrismaticJoint>(nullptr);
      body->setMass(mass);
      joint->setAxis(Eigen::Vector3d::UnitX());
      joint->setDampingCoefficient(0, damping);
      joint->setCoulombFriction(0, friction);
      joint->setPositionLowerLimit(0, 0.0);
      joint->setPositionUpperLimit(0, travel);
      joint->setVelocityLowerLimit(0, -speed);
      joint->setVelocityUpperLimit(0, speed);
      joint->setForceLowerLimit(0, -effort);
      joint->setForceUpperLimit(0, effort);
      joint->setLimitEnforcement(true);
      joint->setActuatorType(dart::dynamics::Joint::FORCE);
      const double start = close ? travel : 0.0;
      const double goal = close ? 0.0 : travel;
      const double direction = close ? -1.0 : 1.0;
      joint->setPosition(0, start);
      joint->setVelocity(0, 0.0);
      world->addSkeleton(rig);
      // Same zero-end-velocity cubic form as the bridge single-knot expansion.
      // Test duration deliberately includes the existing physical velocity cap.
      const double duration = 1.5 * travel / speed;
      double command = 0.0, peakForce = 0.0, peakSpeed = 0.0;
      double minQ = start, maxQ = start, peakError = 0.0;
      for (int step = 0; step * dt < duration + 2.0; ++step) {
        const double t = step * dt;
        if (step % stride == 0) {
          const double u = std::clamp(t / duration, 0.0, 1.0);
          const double ref = start + (goal - start) * u * u * (3.0 - 2.0*u);
          const double refVel = (goal - start) * 6.0*u*(1.0-u) / duration;
          const double error = ref - joint->getPosition(0);
          peakError = std::max(peakError, std::abs(error));
          command = std::clamp(kp*error + kd*(refVel - joint->getVelocity(0)), -cap, cap);
        }
        rig->clearExternalForces();
        body->addExtForce(Eigen::Vector3d(-direction * load, 0, 0));
        joint->setForce(0, command);
        world->step();
        peakForce = std::max(peakForce, std::abs(command));
        peakSpeed = std::max(peakSpeed, std::abs(joint->getVelocity(0)));
        minQ = std::min(minQ, joint->getPosition(0));
        maxQ = std::max(maxQ, joint->getPosition(0));
      }
      const double final = joint->getPosition(0);
      const bool ok = std::isfinite(final) && std::abs(final-goal) <= .001 &&
          std::abs(joint->getVelocity(0)) <= .01 &&
          minQ >= -1e-5 && maxQ <= travel+1e-5 &&
          peakSpeed <= speed+1e-5 && peakForce <= cap+1e-9;
      std::cout << "{\"direction\":\"" << (close ? "close" : "open")
                << "\",\"outward_load_n\":" << load
                << ",\"final_m\":" << final << ",\"goal_m\":" << goal
                << ",\"peak_tracking_error_m\":" << peakError
                << ",\"peak_effort_n\":" << peakForce
                << ",\"peak_speed_m_s\":" << peakSpeed
                << ",\"min_m\":" << minQ << ",\"max_m\":" << maxQ
                << ",\"pass\":" << (ok ? "true" : "false") << "}\n";
      all = all && ok;
    }
  }
  return all ? 0 : 1;
}
