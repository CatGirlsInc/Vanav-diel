#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: the_eldieme_necropolis",
          "[pathfinding][base_game][zone:the_eldieme_necropolis]")
{
    RunZonePathfindingRegression("the_eldieme_necropolis");
}
