#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: inner_horutoto_ruins",
          "[pathfinding][base_game][zone:inner_horutoto_ruins]")
{
    RunZonePathfindingRegression("inner_horutoto_ruins");
}
