#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: north_gustaberg_s",
          "[pathfinding][wings_of_the_goddess][zone:north_gustaberg_s]")
{
    RunZonePathfindingRegression("north_gustaberg_s");
}
