#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: outer_horutoto_ruins",
          "[pathfinding][base_game][zone:outer_horutoto_ruins]")
{
    RunZonePathfindingRegression("outer_horutoto_ruins");
}
