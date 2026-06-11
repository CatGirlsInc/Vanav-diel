#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: meriphataud_mountains",
          "[pathfinding][base_game][zone:meriphataud_mountains]")
{
    RunZonePathfindingRegression("meriphataud_mountains");
}
