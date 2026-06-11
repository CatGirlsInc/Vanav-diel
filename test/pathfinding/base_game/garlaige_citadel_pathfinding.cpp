#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: garlaige_citadel",
          "[pathfinding][base_game][zone:garlaige_citadel]")
{
    RunZonePathfindingRegression("garlaige_citadel");
}
