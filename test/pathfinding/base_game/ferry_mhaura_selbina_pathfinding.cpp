#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: ferry_mhaura_selbina",
          "[pathfinding][base_game][zone:ferry_mhaura_selbina]")
{
    RunZonePathfindingRegression("ferry_mhaura_selbina");
}
