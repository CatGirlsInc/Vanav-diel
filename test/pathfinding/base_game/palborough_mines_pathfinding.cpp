#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: palborough_mines",
          "[pathfinding][base_game][zone:palborough_mines]")
{
    RunZonePathfindingRegression("palborough_mines");
}
