// Minimal servo-stop reproduction using the PGC joint's physical constants.
// No Gazebo, ROS, robot or object motion. The outward load is a test parameter,
// not a claim that the logged JointState.effort is a contact force.
#include <algorithm>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <dart/constraint/JointConstraint.hpp>
#include <stdexcept>
#include <string>

#include <dart/dynamics/BodyNode.hpp>
#include <dart/dynamics/PrismaticJoint.hpp>
#include <dart/dynamics/Skeleton.hpp>
#include <dart/simulation/World.hpp>

int main(int argc, char **argv)
{
  if (argc != 8 && argc != 9)
    throw std::invalid_argument("dt mass damping friction travel speed effort [--diagnostic-roundoff]");
  const bool diagnostic = argc == 9;
  if (diagnostic && std::string(argv[8]) != "--diagnostic-roundoff")
    throw std::invalid_argument("unknown diagnostic option");
  // Diagnostic ONLY: process-local static setting in this isolated test.
  // Never apply it in the simulator, controller or agent runtime.
  if (diagnostic)
    dart::constraint::JointConstraint::setErrorAllowance(1e-10);
  const double allowance = dart::constraint::JointConstraint::getErrorAllowance();
  std::cout << std::setprecision(17);
  const double dt = std::stod(argv[1]), mass = std::stod(argv[2]);
  const double damping = std::stod(argv[3]), friction = std::stod(argv[4]);
  const double travel = std::stod(argv[5]), speed = std::stod(argv[6]);
  const double effort = std::stod(argv[7]);
  if (!(dt > 0 && mass > 0 && travel > 0 && speed > 0 && effort > 0))
    throw std::invalid_argument("invalid physical parameters");

  bool all = true;
  for (const bool upper : {false, true}) {
    for (const double load : {0.0, 0.13712, 1.0}) {
      for (const int mode : {0, 1, 2}) {
        const bool positionControl = mode == 1;
        const bool outwardOnly = mode == 2;
        auto world = dart::simulation::World::create();
        world->setTimeStep(dt);
        world->setGravity(Eigen::Vector3d::Zero());
        auto skeleton = dart::dynamics::Skeleton::create("single_pgc_jaw");
        auto [joint, body] =
            skeleton->createJointAndBodyNodePair<dart::dynamics::PrismaticJoint>(nullptr);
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
        joint->setActuatorType(dart::dynamics::Joint::SERVO);
        const double stop = upper ? travel : 0.0;
        const double direction = upper ? -1.0 : 1.0;
        // Exact endpoint initialization is confined to this standalone fixture.
        joint->setPosition(0, stop);
        joint->setVelocity(0, 0.0);
        world->addSkeleton(skeleton);

        auto step = [&](double cmd) {
          joint->setCommand(0, cmd);
          skeleton->clearExternalForces();
          body->addExtForce(Eigen::Vector3d(-direction * load, 0, 0));
          world->step();
        };
        // Establish a steady, outward-loaded hard-stop state.
        for (double t = 0; t < 0.2; t += dt)
          step(0.0);
        const double initial = joint->getPosition(0);
        double maxSpeed = 0.0, minQ = initial, maxQ = initial;
        int first = -1;
        const double target = travel * 0.5;
        int n = 0;
        for (double t = 0; t < 0.5; t += dt, ++n) {
          // gz_ros2_control default position gain 0.1 * update_rate 100.
          // Constant velocity case is separately inside the speed limit.
          const double cmd = outwardOnly ? -direction * 2.0 * speed
              : positionControl ? 10.0 * (target - joint->getPosition(0))
              : direction * std::min(0.020, 0.8 * speed);
          step(cmd);
          const double q = joint->getPosition(0);
          if (first < 0 && direction * (q - initial) > 1e-6) first = n;
          minQ = std::min(minQ, q);
          maxQ = std::max(maxQ, q);
          maxSpeed = std::max(maxSpeed, std::abs(joint->getVelocity(0)));
        }
        const double final = joint->getPosition(0);
        // Preserve the original 12 inward recovery verdicts. The additional
        // six outward-command cases must remain at their stops.
        const bool motionOk = outwardOnly
            ? (std::abs(final - stop) <= 1e-8 &&
               minQ >= stop - 1e-8 && maxQ <= stop + 1e-8)
            : (first >= 0 && direction * (final - initial) >= 0.001);
        const bool ok = std::abs(initial - stop) < 1e-5 && motionOk &&
            minQ >= -1e-5 && maxQ <= travel + 1e-5 &&
            maxSpeed <= speed + 1e-5;
        std::cout << "{\"bound\":\"" << (upper ? "upper" : "lower")
                  << "\",\"outward_load_n\":" << load
                  << ",\"mode\":\"" << (outwardOnly ? "outward_limit" :
                        positionControl ? "position_gain" : "bounded_velocity")
                  << "\",\"diagnostic_allowance\":" << (diagnostic ? "true" : "false")
                  << ",\"error_allowance\":" << allowance
                  << ",\"initial_minus_stop_m\":" << initial - stop
                  << ",\"initial_m\":" << initial
                  << ",\"final_m\":" << final
                  << ",\"first_movement_step\":" << first
                  << ",\"max_speed_m_s\":" << maxSpeed
                  << ",\"min_m\":" << minQ << ",\"max_m\":" << maxQ
                  << ",\"pass\":" << (ok ? "true" : "false") << "}\n";
        all = all && ok;
      }
    }
  }
  return all ? 0 : 1;
}
