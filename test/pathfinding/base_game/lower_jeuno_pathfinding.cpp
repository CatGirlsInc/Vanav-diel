#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: lower_jeuno",
          "[pathfinding][base_game][zone:lower_jeuno]")
{
    RunZonePathfindingRegression("lower_jeuno");
}
