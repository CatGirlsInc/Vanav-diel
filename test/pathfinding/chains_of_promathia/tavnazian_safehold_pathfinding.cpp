#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: tavnazian_safehold",
          "[pathfinding][chains_of_promathia][zone:tavnazian_safehold]")
{
    RunZonePathfindingRegression("tavnazian_safehold");
}
