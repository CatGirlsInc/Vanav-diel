#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: meriphataud_mountains_s",
          "[pathfinding][wings_of_the_goddess][zone:meriphataud_mountains_s]")
{
    RunZonePathfindingRegression("meriphataud_mountains_s");
}
