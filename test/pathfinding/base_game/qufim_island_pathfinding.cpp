#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: qufim_island",
          "[pathfinding][base_game][zone:qufim_island]")
{
    RunZonePathfindingRegression("qufim_island");
}
