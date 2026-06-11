#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: riverne_site_a01",
          "[pathfinding][chains_of_promathia][zone:riverne_site_a01]")
{
    RunZonePathfindingRegression("riverne_site_a01");
}
