#include <gtest/gtest.h>

#include "forrest_core/observation.hpp"

using namespace forrest_core;

TEST(Observation, ProjectedGravityIdentity) {
  // TODO: identity quaternion -> (0, 0, -1)
  GTEST_SKIP() << "TODO";
}

TEST(Observation, BlocksLandAtTheRightOffsets) {
  // TODO: fill RobotState with distinctive values (e.g. ang_vel = {1,2,3}), build,
  //       and check obs[ObsLayout::ang_vel + k]. Do this for every block.
  GTEST_SKIP() << "TODO";
}

TEST(Observation, MatchesGoldenObservation) {
  // TODO: from recorded sim state -> obs, compare to the sim's obs vector.
  GTEST_SKIP() << "TODO";
}

TEST(GaitClock, WrapsIntoUnitInterval) {
  // TODO: step many times, check 0 <= phase() < 1 always; reset(-0.25) -> 0.75.
  GTEST_SKIP() << "TODO";
}
