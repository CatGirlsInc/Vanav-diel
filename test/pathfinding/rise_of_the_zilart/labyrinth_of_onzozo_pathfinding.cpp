#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: labyrinth_of_onzozo",
          "[pathfinding][rise_of_the_zilart][zone:labyrinth_of_onzozo]")
{
    RunZonePathfindingRegression("labyrinth_of_onzozo");
}
