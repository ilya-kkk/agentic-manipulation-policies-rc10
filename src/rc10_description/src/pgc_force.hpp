#pragma once

#include <algorithm>

namespace rc10
{
struct PgcCouplingForces
{
  double leader;
  double follower;
};

// A mechanical linkage stores energy from the relative jaw displacement. Its
// force is internal: each jaw receives the opposite generalized force. The
// 40 N/mm stiffness and 140 N cap model compliance and the catalog grip limit;
// neither position is overwritten when a pad is blocked.
inline PgcCouplingForces PgcSpringForces(double leaderPosition, double followerPosition)
{
  const double follower = std::clamp(
      40000.0 * (leaderPosition - followerPosition), -140.0, 140.0);
  return {-follower, follower};
}
}
