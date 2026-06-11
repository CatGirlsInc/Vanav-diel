#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: eldieme_necropolis",
          "[pathfinding][base_game][zone:eldieme_necropolis]")
{
    RunZonePathfindingRegression("eldieme_necropolis");
}
