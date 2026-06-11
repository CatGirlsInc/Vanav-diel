#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: south_gustaberg",
          "[pathfinding][base_game][zone:south_gustaberg]")
{
    RunZonePathfindingRegression("south_gustaberg");
}
