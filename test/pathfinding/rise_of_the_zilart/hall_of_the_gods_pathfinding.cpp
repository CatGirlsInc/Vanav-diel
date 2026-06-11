#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: hall_of_the_gods",
          "[pathfinding][rise_of_the_zilart][zone:hall_of_the_gods]")
{
    RunZonePathfindingRegression("hall_of_the_gods");
}
