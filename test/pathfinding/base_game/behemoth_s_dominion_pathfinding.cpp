#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: behemoth_s_dominion",
          "[pathfinding][base_game][zone:behemoth_s_dominion]")
{
    RunZonePathfindingRegression("behemoth_s_dominion");
}
