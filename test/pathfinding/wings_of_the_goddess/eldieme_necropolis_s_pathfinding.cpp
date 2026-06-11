#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: eldieme_necropolis_s",
          "[pathfinding][wings_of_the_goddess][zone:eldieme_necropolis_s]")
{
    RunZonePathfindingRegression("eldieme_necropolis_s");
}
