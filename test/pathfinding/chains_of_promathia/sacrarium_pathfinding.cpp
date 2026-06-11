#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: sacrarium",
          "[pathfinding][chains_of_promathia][zone:sacrarium]")
{
    RunZonePathfindingRegression("sacrarium");
}
