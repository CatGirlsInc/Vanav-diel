#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: everbloom_hollow",
          "[pathfinding][wings_of_the_goddess][zone:everbloom_hollow]")
{
    RunZonePathfindingRegression("everbloom_hollow");
}
