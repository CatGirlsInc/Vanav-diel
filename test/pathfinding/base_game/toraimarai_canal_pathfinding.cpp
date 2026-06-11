#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: toraimarai_canal",
          "[pathfinding][base_game][zone:toraimarai_canal]")
{
    RunZonePathfindingRegression("toraimarai_canal");
}
