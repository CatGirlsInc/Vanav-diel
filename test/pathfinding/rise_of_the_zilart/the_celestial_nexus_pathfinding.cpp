#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: the_celestial_nexus",
          "[pathfinding][rise_of_the_zilart][zone:the_celestial_nexus]")
{
    RunZonePathfindingRegression("the_celestial_nexus");
}
