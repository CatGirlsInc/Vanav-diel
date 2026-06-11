#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: beadeaux_s",
          "[pathfinding][wings_of_the_goddess][zone:beadeaux_s]")
{
    RunZonePathfindingRegression("beadeaux_s");
}
