#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: sacrificial_chamber",
          "[pathfinding][rise_of_the_zilart][zone:sacrificial_chamber]")
{
    RunZonePathfindingRegression("sacrificial_chamber");
}
