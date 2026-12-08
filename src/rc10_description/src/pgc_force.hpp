#pragma once

#include <algorithm>

namespace rc10
{
// The follower's damper is part of the joint dynamics, integrated by DART.
// The actuator remains a finite-stiffness coupling (40 N/mm), not a pose setter.
inline double PgcDriveForce(double leaderPosition, double followerPosition)
{
  return std::clamp(40000.0 * (leaderPosition - followerPosition), -140.0, 140.0);
}
}
