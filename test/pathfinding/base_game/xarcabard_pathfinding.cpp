#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: xarcabard",
          "[pathfinding][base_game][zone:xarcabard]")
{
    RunZonePathfindingRegression("xarcabard");
}
