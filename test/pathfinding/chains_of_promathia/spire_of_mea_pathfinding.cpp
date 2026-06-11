#include "../zone_regression_common.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Zone pathfinding regression: spire_of_mea",
          "[pathfinding][chains_of_promathia][zone:spire_of_mea]")
{
    RunZonePathfindingRegression("spire_of_mea");
}
