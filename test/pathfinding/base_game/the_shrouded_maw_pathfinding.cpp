#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: the_shrouded_maw",
          "[pathfinding][base_game][zone:the_shrouded_maw]")
{
    RunZonePathfindingRegression("the_shrouded_maw");
}
