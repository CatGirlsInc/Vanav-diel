#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: batallia_downs_s",
          "[pathfinding][wings_of_the_goddess][zone:batallia_downs_s]")
{
    RunZonePathfindingRegression("batallia_downs_s");
}
