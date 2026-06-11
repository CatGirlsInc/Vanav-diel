#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: xarcabard_s",
          "[pathfinding][wings_of_the_goddess][zone:xarcabard_s]")
{
    RunZonePathfindingRegression("xarcabard_s");
}
