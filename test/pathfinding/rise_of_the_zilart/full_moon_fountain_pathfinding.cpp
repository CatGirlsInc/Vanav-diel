#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: full_moon_fountain",
          "[pathfinding][rise_of_the_zilart][zone:full_moon_fountain]")
{
    RunZonePathfindingRegression("full_moon_fountain");
}
