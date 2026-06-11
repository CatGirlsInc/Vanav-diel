#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: apollyon",
          "[pathfinding][chains_of_promathia][zone:apollyon]")
{
    RunZonePathfindingRegression("apollyon");
}
