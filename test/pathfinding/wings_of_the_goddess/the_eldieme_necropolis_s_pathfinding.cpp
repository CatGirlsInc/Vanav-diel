#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: the_eldieme_necropolis_s",
          "[pathfinding][wings_of_the_goddess][zone:the_eldieme_necropolis_s]")
{
    RunZonePathfindingRegression("the_eldieme_necropolis_s");
}
