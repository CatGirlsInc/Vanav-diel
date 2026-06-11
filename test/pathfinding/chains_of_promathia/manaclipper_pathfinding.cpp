#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: manaclipper",
          "[pathfinding][chains_of_promathia][zone:manaclipper]")
{
    RunZonePathfindingRegression("manaclipper");
}
