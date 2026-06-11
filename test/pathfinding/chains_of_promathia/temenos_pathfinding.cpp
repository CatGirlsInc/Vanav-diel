#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: temenos",
          "[pathfinding][chains_of_promathia][zone:temenos]")
{
    RunZonePathfindingRegression("temenos");
}
