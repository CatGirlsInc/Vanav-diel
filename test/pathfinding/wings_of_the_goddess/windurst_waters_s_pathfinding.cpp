#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: windurst_waters_s",
          "[pathfinding][wings_of_the_goddess][zone:windurst_waters_s]")
{
    RunZonePathfindingRegression("windurst_waters_s");
}
