#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: grauberg_s",
          "[pathfinding][wings_of_the_goddess][zone:grauberg_s]")
{
    RunZonePathfindingRegression("grauberg_s");
}
