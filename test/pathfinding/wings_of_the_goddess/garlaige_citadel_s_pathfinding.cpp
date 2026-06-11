#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: garlaige_citadel_s",
          "[pathfinding][wings_of_the_goddess][zone:garlaige_citadel_s]")
{
    RunZonePathfindingRegression("garlaige_citadel_s");
}
