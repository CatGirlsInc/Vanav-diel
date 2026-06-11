#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: walk_of_echoes",
          "[pathfinding][wings_of_the_goddess][zone:walk_of_echoes]")
{
    RunZonePathfindingRegression("walk_of_echoes");
}
