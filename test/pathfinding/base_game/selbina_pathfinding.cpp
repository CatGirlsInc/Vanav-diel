#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: selbina",
          "[pathfinding][base_game][zone:selbina]")
{
    RunZonePathfindingRegression("selbina");
}
