#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: cape_teriggan",
          "[pathfinding][rise_of_the_zilart][zone:cape_teriggan]")
{
    RunZonePathfindingRegression("cape_teriggan");
}
