#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: maze_of_shakhrami",
          "[pathfinding][base_game][zone:maze_of_shakhrami]")
{
    RunZonePathfindingRegression("maze_of_shakhrami");
}
