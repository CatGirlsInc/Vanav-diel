#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: uleguerand_range",
          "[pathfinding][chains_of_promathia][zone:uleguerand_range]")
{
    RunZonePathfindingRegression("uleguerand_range");
}
