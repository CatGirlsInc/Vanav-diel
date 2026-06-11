#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: king_ranperre_s_tomb",
          "[pathfinding][base_game][zone:king_ranperre_s_tomb]")
{
    RunZonePathfindingRegression("king_ranperre_s_tomb");
}
