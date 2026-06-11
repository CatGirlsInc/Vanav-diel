#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: promyvion_dem",
          "[pathfinding][chains_of_promathia][zone:promyvion_dem]")
{
    RunZonePathfindingRegression("promyvion_dem");
}
