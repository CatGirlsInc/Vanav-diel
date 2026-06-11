#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ruhotz_silvermines",
          "[pathfinding][wings_of_the_goddess][zone:ruhotz_silvermines]")
{
    RunZonePathfindingRegression("ruhotz_silvermines");
}
