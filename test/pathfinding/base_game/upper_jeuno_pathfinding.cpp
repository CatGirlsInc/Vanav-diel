#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: upper_jeuno",
          "[pathfinding][base_game][zone:upper_jeuno]")
{
    RunZonePathfindingRegression("upper_jeuno");
}
