#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: den_of_rancor",
          "[pathfinding][rise_of_the_zilart][zone:den_of_rancor]")
{
    RunZonePathfindingRegression("den_of_rancor");
}
