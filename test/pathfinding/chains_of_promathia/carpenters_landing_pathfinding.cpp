#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: carpenters_landing",
          "[pathfinding][chains_of_promathia][zone:carpenters_landing]")
{
    RunZonePathfindingRegression("carpenters_landing");
}
